"""radar_feed - the interface through which a consumer receives the radar data.

Implements the written requirements list "positions, calibration, GNSS and
hardware synchronisation" (update of 2026-08-17), requirement 1 (the radar
pipeline) + requirement 3 (rates, drop policy, health). The other requirements
(GNSS, IMU, thermal camera) live elsewhere (sensors/api).

The functions a consumer calls (names and fields exactly as in the document):

    feed = RadarFeed()                       # default: simulation
    feed.radar_detections_all()   -> [ {range_m, azimuth_deg, elevation_deg,
                                        velocity_mps, snr_db, timestamp_ms,
                                        is_static}, ... ]      (req. 1.1)
    feed.shared_clock_ms()        -> int  (milliseconds, monotonic)  (req. 1.2)
    feed.radar_ego_velocity()     -> {speed_mps, yaw_rate_dps,
                                      speed_sigma_mps, static_count}
                                     (req. 1.3 - computed in software)
    feed.sensor_health_flags()    -> {radar_ok, frame_gap, no_points,
                                      parser_desync, stale_ms}  (req. 3.2)
    RadarFeed.RATE_HZ, RadarFeed.DROP_POLICY                    (req. 3.1)

Important contract (the consumer's critical request): radar_detections_all
returns *every* return of the frame, static ones (walls) included. Nothing is
filtered. The is_static field is a helper flag: "stationary in the world" -
i.e. the measured velocity is fully explained by the motion of the rig itself
(residual < STATIC_V = 0.25, the value validated in task 11). While the rig is
standing still this coincides with |velocity_mps| < 0.25. The consumer decides
what to do with it.

Conventions (the consumer asked "is + right or left?"):
    azimuth_deg   > 0  = to the right of the radar axis. Derived from TI's axes:
                  x = right, y = forward, z = up  =>  az = atan2(x, y)
    elevation_deg > 0  = up.
    velocity_mps  > 0  = moving away from the radar (TI's Doppler convention).
    range_m       = sqrt(x^2+y^2+z^2), metres.
    snr_db        = TI's side-info (0.1 dB units) divided by 10.
    timestamp_ms  = arrival time of the frame on the shared clock (milliseconds).

Drop policy (req. 3.1): a lost frame => radar_detections_all returns an empty
list, the clock keeps going (no skip, no NaN), and the frame_gap flag is raised
on the next frame based on the jump in frame_number.

Data sources (interchangeable without changing consumer code):
    SimulatedSource   - synthetic data (a driving car + walls + a pedestrian)
    ParsedFrameSource - accepts the output of mmwave_parser.parse_frame (UART/replay)
"""

import math
import time

STATIC_V = 0.25            # m/s - below this a return counts as "stationary"
RADAR_HZ = 10.0
FRAME_MS = int(1000 / RADAR_HZ)


# ---------------------------------------------------------------------------
# Pure conversions (stateless) - easy to test, and they also run on the N6
# ---------------------------------------------------------------------------

def detection_from_point(x, y, z, v, snr_0p1db, timestamp_ms):
    """One TI point (Cartesian, metres) -> a record in the consumer's (spherical) format."""
    rng = math.sqrt(x * x + y * y + z * z)
    az = math.degrees(math.atan2(x, y))
    horiz = math.sqrt(x * x + y * y)
    el = math.degrees(math.atan2(z, horiz)) if horiz > 0 else 0.0
    snr_db = None if snr_0p1db is None else snr_0p1db / 10.0
    return {
        'range_m': rng,
        'azimuth_deg': az,
        'elevation_deg': el,
        'velocity_mps': v,
        'snr_db': snr_db,
        'timestamp_ms': timestamp_ms,
        'is_static': abs(v) < STATIC_V,
    }


def point_from_detection(d):
    """Inverse: a detection record -> (x, y, z). For tests and plotting."""
    r = d['range_m']
    az = math.radians(d['azimuth_deg'])
    el = math.radians(d['elevation_deg'])
    return (r * math.cos(el) * math.sin(az),
            r * math.cos(el) * math.cos(az),
            r * math.sin(el))


def estimate_ego_velocity(dets, lever_arm_m=None, static_gate_mps=0.35,
                          rounds=3):
    """Requirement 1.3 - rig velocity from the static returns (in software).

    The idea: a wall does not move. If the radar sees a wall "approaching" at v,
    it is because the radar is moving. For a static point at angle az/el, the
    radial velocity the radar measures is
        v_r = -(vx*sin(az) + vy*cos(az)) * cos(el)
    where (vx, vy) = the radar's velocity (right, forward). With many points we
    solve least squares for (vx, vy). Moving points (people) do not satisfy the
    formula => they are identified as outliers and discarded over repeated rounds.

    yaw_rate_dps: a yaw rate cannot be obtained from a single radar without
    knowing where it sits relative to the rotation axis. If lever_arm_m is given
    (the distance of the radar forward of the rotation axis), then
    vx = omega * lever_arm and the rate follows. Otherwise None - we do not
    invent a number.

    Returns a dict with the documented names. If there are not enough points:
    speed None, count 0.
    """
    rows = []
    for d in dets:
        if d.get('velocity_mps') is None:
            continue
        az = math.radians(d['azimuth_deg'])
        el = math.radians(d['elevation_deg'])
        c = math.cos(el)
        rows.append((-math.sin(az) * c, -math.cos(az) * c, d['velocity_mps']))

    used = rows
    vx = vy = 0.0
    for _ in range(rounds):
        if len(used) < 3:
            return {'speed_mps': None, 'yaw_rate_dps': None,
                    'speed_sigma_mps': None, 'static_count': 0}
        vx, vy, sigma_vy = _lstsq_2(used)
        resid = [(a * vx + b * vy - v) for a, b, v in used]
        keep = [r for r, e in zip(used, resid) if abs(e) < static_gate_mps]
        if len(keep) == len(used):
            break
        used = keep
    vx, vy, sigma_vy = _lstsq_2(used)
    yaw = None
    if lever_arm_m:
        yaw = math.degrees(vx / lever_arm_m)
    return {
        'speed_mps': vy,
        'yaw_rate_dps': yaw,
        'speed_sigma_mps': sigma_vy,
        'static_count': len(used),
        '_vx': vx,                 # internal: sideways velocity, used to classify is_static
    }


def expected_static_velocity(d, vx, vy):
    """The radial velocity we would expect to measure on a world-stationary
    point at the angle of d, when the rig moves at (vx right, vy forward)."""
    az = math.radians(d['azimuth_deg'])
    el = math.radians(d['elevation_deg'])
    return -(vx * math.sin(az) + vy * math.cos(az)) * math.cos(el)


def mark_static(dets, ego):
    """Updates is_static in place by compensating for the rig's motion. If there
    is no estimate (too few points) the plain |v| < STATIC_V rule stays."""
    if not ego or ego.get('speed_mps') is None:
        return dets
    vx = ego.get('_vx', 0.0)
    vy = ego['speed_mps']
    for d in dets:
        if d.get('velocity_mps') is None:
            continue
        resid = d['velocity_mps'] - expected_static_velocity(d, vx, vy)
        d['is_static'] = abs(resid) < STATIC_V
    return dets


def _lstsq_2(rows):
    """Least-squares solution for 2 unknowns without numpy (also runs on MicroPython).
    rows: (a, b, v) with a*vx + b*vy ~= v. Returns (vx, vy, sigma_vy)."""
    saa = sab = sbb = sav = sbv = 0.0
    for a, b, v in rows:
        saa += a * a; sab += a * b; sbb += b * b
        sav += a * v; sbv += b * v
    det = saa * sbb - sab * sab
    if abs(det) < 1e-9:                     # all points at the same angle
        vy = sbv / sbb if sbb > 0 else 0.0
        return 0.0, vy, None
    vx = (sbb * sav - sab * sbv) / det
    vy = (saa * sbv - sab * sav) / det
    n = len(rows)
    rss = sum((a * vx + b * vy - v) ** 2 for a, b, v in rows)
    sigma2 = rss / (n - 2) if n > 2 else 0.0
    sigma_vy = math.sqrt(sigma2 * saa / det)
    return vx, vy, sigma_vy


# ---------------------------------------------------------------------------
# Data sources
# ---------------------------------------------------------------------------

class SimulatedSource:
    """Synthetic, fully deterministic data (same time -> same frame).

    The scenario (matched to the requirements document - a rig on a vehicle):
      * the vehicle drives forward at ego_speed_mps (default 5 = 18 km/h)
      * two walls along the road: many static returns (in the world), which the
        radar sees with a negative radial velocity = "approaching"
      * one pedestrian crossing - a genuine moving return
    """

    def __init__(self, ego_speed_mps=5.0, walls=True, pedestrian=True,
                 lever_arm_m=1.5, yaw_rate_dps=0.0):
        self.ego_speed = ego_speed_mps
        self.walls = walls
        self.pedestrian = pedestrian
        self.lever_arm = lever_arm_m
        self.yaw_rate = yaw_rate_dps
        self.frame_number = 0

    def frame(self, t_ms):
        """Returns (frame_number, [ (x, y, z, v, snr_0p1db), ... ]),
        or None if no frame has arrived yet."""
        self.frame_number += 1
        t = t_ms / 1000.0
        pts = []
        vx = math.radians(self.yaw_rate) * self.lever_arm   # sideways motion
        vy = self.ego_speed
        if self.walls:
            for side in (-3.0, +3.0):                    # a wall on the left and on the right
                for i in range(8):
                    y = 2.0 + 2.5 * i + (0.7 * ((i * 7 + int(t * 3)) % 5) / 5)
                    x = side + 0.15 * (((i * 13) % 7) / 7 - 0.5)
                    z = -0.4 + 0.1 * (i % 3)
                    pts.append(self._static(x, y, z, vx, vy, snr=180 + 20 * (i % 3)))
        if self.pedestrian:
            ped_v = 1.5                                  # m/s, right to left
            px = 2.5 - ped_v * (t % 4.0)
            py = 5.0                                     # fixed distance for the demo
            if -2.5 < px < 2.5:
                # radial velocity = vehicle-motion part + pedestrian-motion part
                x, y, z = px, py, -0.2
                r = math.sqrt(x * x + y * y)
                v_static = -(vx * x + vy * y) / r
                v_ped = (-ped_v * x) / r                  # the pedestrian moves only in x
                pts.append((x, y, z, v_static + v_ped, 120))
        return self.frame_number, pts

    @staticmethod
    def _static(x, y, z, vx, vy, snr):
        r = math.sqrt(x * x + y * y + z * z)
        v = -(vx * x + vy * y) / r
        return (x, y, z, v, snr)


class ParsedFrameSource:
    """The real source: it is fed frames that already went through
    mmwave_parser.parse_frame (from a live UART or from a replay). Whoever reads
    the radar does:
        src.push(parsed, timestamp_ms)
    and RadarFeed pulls the latest one from it."""

    def __init__(self):
        self._latest = None      # (frame_number, points, timestamp_ms, desync)

    def push(self, parsed, timestamp_ms):
        pts = [(p['x'], p['y'], p['z'], p['v'], p['snr'])
               for p in parsed['points']]
        desync = parsed.get('length_mode') not in ('payload', 'includes_header')
        self._latest = (parsed['header']['frame_number'], pts,
                        timestamp_ms, desync)

    def frame(self, t_ms):
        if self._latest is None:
            return None                       # no frame has arrived yet
        return self._latest[0], self._latest[1]

    def latest_timestamp_ms(self):
        return None if self._latest is None else self._latest[2]

    def desync(self):
        return bool(self._latest and self._latest[3])


# ---------------------------------------------------------------------------
# The consumer-facing interface
# ---------------------------------------------------------------------------

class RadarFeed:
    RATE_HZ = RADAR_HZ
    DROP_POLICY = ('missing frame -> radar_detections_all() returns [] ; '
                   'shared_clock_ms keeps counting ; frame_gap flag set')

    def __init__(self, source=None, clock_ms=None, lever_arm_m=None):
        """
        source     - SimulatedSource (default) or ParsedFrameSource
        clock_ms   - a function returning the shared clock in milliseconds.
                     Default: the host's monotonic clock. When the N6 provides
                     a real shared clock, pass a function that reads it here.
        lever_arm_m - the distance of the radar forward of the vehicle's
                     rotation axis (for the yaw rate). None = yaw_rate is
                     not computed.
        """
        self._source = source or SimulatedSource()
        self._clock = clock_ms or (lambda: time.monotonic_ns() // 1_000_000)
        self._lever_arm = lever_arm_m
        self._last_frame_number = None
        self._last_frame_ms = None
        self._last_dets = []
        self._ego = None
        self._flags = {'radar_ok': False, 'frame_gap': False,
                       'no_points': True, 'parser_desync': False,
                       'stale_ms': None}

    # --- 1.2 -----------------------------------------------------------
    def shared_clock_ms(self):
        """A single monotonic counter, in milliseconds, that every sensor stamps with."""
        return int(self._clock())

    # --- 1.1 -----------------------------------------------------------
    def radar_detections_all(self):
        """Every return of the latest frame - static ones included. No filtering."""
        now = self.shared_clock_ms()
        got = self._source.frame(now)
        if got is None:                       # the source has not received anything yet
            self._flags['radar_ok'] = False
            return []
        frame_no, pts = got
        if frame_no == self._last_frame_number:
            # no new frame since last time: return the existing one and update stale
            self._flags['stale_ms'] = (None if self._last_frame_ms is None
                                       else now - self._last_frame_ms)
            self._flags['radar_ok'] = self._radar_ok()
            return list(self._last_dets)

        gap = (self._last_frame_number is not None
               and frame_no != self._last_frame_number + 1)
        ts = now
        if hasattr(self._source, 'latest_timestamp_ms'):
            ts = self._source.latest_timestamp_ms() or now
        dets = [detection_from_point(x, y, z, v, snr, ts)
                for (x, y, z, v, snr) in pts]
        self._ego = estimate_ego_velocity(dets, self._lever_arm)
        mark_static(dets, self._ego)

        self._last_frame_number = frame_no
        self._last_frame_ms = ts
        self._last_dets = dets
        self._flags.update({
            'frame_gap': bool(gap),
            'no_points': len(dets) == 0,
            'parser_desync': bool(getattr(self._source, 'desync', lambda: False)()),
            'stale_ms': now - ts,
        })
        self._flags['radar_ok'] = self._radar_ok()
        return list(dets)

    # --- 1.3 -----------------------------------------------------------
    def radar_ego_velocity(self):
        """Rig velocity from the static returns of the latest frame."""
        if self._ego is None:
            self.radar_detections_all()
        return dict(self._ego)

    # --- 3.2 -----------------------------------------------------------
    def sensor_health_flags(self):
        """Radar health flags for the latest frame."""
        if self._last_frame_ms is not None:
            self._flags['stale_ms'] = self.shared_clock_ms() - self._last_frame_ms
            self._flags['radar_ok'] = self._radar_ok()
        return dict(self._flags)

    def _radar_ok(self):
        f = self._flags
        stale = f['stale_ms']
        return (not f['parser_desync']
                and stale is not None and stale <= 3 * FRAME_MS)


# ---------------------------------------------------------------------------
# Demo: python3 radar_feed.py
# ---------------------------------------------------------------------------

if __name__ == '__main__':
    t = [0]
    feed = RadarFeed(clock_ms=lambda: t[0], lever_arm_m=1.5)
    for _ in range(3):
        dets = feed.radar_detections_all()
        ego = feed.radar_ego_velocity()
        print(f"t={feed.shared_clock_ms()} ms  {len(dets)} returns  "
              f"(static: {sum(d['is_static'] for d in dets)})  "
              f"ego speed={ego['speed_mps']:.2f} m/s ±{ego['speed_sigma_mps']:.2f} "
              f"from {ego['static_count']} pts  health={feed.sensor_health_flags()}")
        for d in dets[:3]:
            print("   ", {k: (round(v, 2) if isinstance(v, float) else v)
                          for k, v in d.items()})
        t[0] += FRAME_MS
