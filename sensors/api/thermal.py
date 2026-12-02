"""Requirement 5 - from the thermal camera: camera_geometry() and thermal_frame().

Source: the frames bridge_rx writes (<seq>_thermal.bin) + frames.csv (seq, N6
timestamp, host_ms). A frame arrives from the N6 as 160x120 GRAY8 after a
linear temperature mapping: the Lepton runs in measurement (radiometric) mode,
IOCTL_LEPTON_SET_RANGE(15, 45), i.e. 0..255 = 15..45 deg C, 0.118 deg C per
step. thermal_frame() returns both the raw bytes and a deg-C array.

FFC (the Lepton's flat-field correction): the shutter closes for ~1-1.5 s and
the image becomes uniform. **The flag comes from the sensor itself**: the
sender on the N6 reads LEP_CID_SYS_FFC_STATUS (I2C, 3.9 ms) for every frame and
puts it in the flags byte of the image header (bit0 = FFC running, bit1 = read
successfully). bridge_rx writes it in the flags column of frames.csv. If the
flag is unknown (old sender / failed read) we fall back to detecting it from
the image (very low standard deviation, or a frozen frame). **Image-based
detection is weak**: during a natural FFC measured on 2026-08-18 (19 frames,
2.3 s) the Lepton held the last frame with a little noise - the standard
deviation did not move and the bytes were not identical - so the heuristic
missed it completely. After the FFC the mean jumped by ~20 levels (~2.4 deg C):
a real re-calibration, not motion. The sensor's flag is the only reliable way.

Also: this Lepton carries 14 dead rows (no scene information). The frame here
is raw; correcting for them is the consumer's job.
"""
import glob
import json
import math
import os
import struct

_HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_PATH = os.path.join(_HERE, "cfg", "calib_thermal_rgb.json")
MIN_C, MAX_C = 15.0, 45.0            # == n6_bridge_tx.main MIN_C/MAX_C
W, H = 160, 120
FFC_STD_MAX = 2.5                    # gray levels (~0.3 °C): below this the frame is "flat"
_IMG = "<HHBB"                       # == bridge_protocol._IMG


def camera_geometry(calib_path=CALIB_PATH):
    """5.1 - hfov/vfov and pixel dimensions, taken from a measured calibration
    file (K_th) when one is present - not from the datasheet. No calibration
    file ships with this repository, so the Lepton 3.5 datasheet values are
    used by default."""
    K = None
    if os.path.exists(calib_path):
        d = json.load(open(calib_path))
        K = d.get("K_th")
    if K:
        fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
        src = "calib.json K_th (measured)"
    else:
        # Lepton 3.5 datasheet: 57° H, 71° diagonal
        fx = fy = (W / 2) / math.tan(math.radians(57 / 2))
        cx, cy = W / 2 - 0.5, H / 2 - 0.5
        src = "Lepton 3.5 datasheet (no calib file)"
    return {"width_px": W, "height_px": H,
            "hfov_deg": round(math.degrees(2 * math.atan((W / 2) / fx)), 2),
            "vfov_deg": round(math.degrees(2 * math.atan((H / 2) / fy)), 2),
            "fx": fx, "fy": fy, "cx": cx, "cy": cy,
            "dist": (d.get("dist_th") if K else None),
            "source": src}


def decode_thermal(payload):
    """Payload of a THERMAL record -> (w, h, pixel bytes). ValueError if not GRAY8."""
    if len(payload) < 6:
        raise ValueError("short thermal payload")
    w, h, fmt, _ = struct.unpack_from(_IMG, payload, 0)
    if fmt != 0 or len(payload) != 6 + w * h:
        raise ValueError("thermal payload is not GRAY8 %dx%d" % (w, h))
    return w, h, payload[6:]


def gray_to_celsius(gray_bytes):
    scale = (MAX_C - MIN_C) / 255.0
    return [MIN_C + b * scale for b in gray_bytes]


def frame_stats(gray_bytes):
    n = len(gray_bytes)
    if n == 0:
        return 0.0, 0.0
    mean = sum(gray_bytes) / n
    var = sum((b - mean) ** 2 for b in gray_bytes) / n
    return mean, math.sqrt(var)


IMG_FLAG_FFC, IMG_FLAG_FFC_KNOWN = 1, 2       # == bridge_protocol.IMG_FLAG_*


def ffc_in_progress(gray_bytes, prev_gray_bytes=None, flags=0):
    """The sensor's flag if known; otherwise a "flat" frame (shutter closed) or one frozen identical to the previous."""
    if flags & IMG_FLAG_FFC_KNOWN:
        return bool(flags & IMG_FLAG_FFC)
    if prev_gray_bytes is not None and gray_bytes == prev_gray_bytes:
        return True
    _, sd = frame_stats(gray_bytes)
    return sd < FFC_STD_MAX


class ThermalTail:
    """Follows bridge_rx's frames.csv and returns the latest thermal frame."""

    def __init__(self, out_dir, clock_map):
        self.out_dir = out_dir
        self.path = os.path.join(out_dir, "frames.csv")
        self.clock_map = clock_map
        self._pos = 0
        self._partial = b""
        self.last = None            # dict(seq, ts_ticks, ts_src, host_ms, len)
        self.frames = 0
        self._prev_gray = None
        self._last_gray = None
        self._last_seq_decoded = None

    def poll(self):
        if not os.path.exists(self.path):
            return 0
        n = 0
        with open(self.path, "rb") as fh:
            fh.seek(self._pos)
            data = self._partial + fh.read()
            self._pos = fh.tell()
        lines = data.split(b"\n")
        self._partial = lines.pop()
        for ln in lines:
            f = ln.decode(errors="replace").split(",")
            if len(f) < 6 or not f[0].isdigit() or f[1] != "thermal":
                continue
            try:
                rec = {"seq": int(f[0]), "ts_ticks": int(f[2]), "ts_src": int(f[3]),
                       "host_ms": int(f[4]), "len": int(f[5]),
                       "flags": int(f[6]) if len(f) > 6 and f[6].strip().isdigit() else 0}
            except ValueError:
                continue
            self.clock_map.observe(rec["ts_ticks"], rec["ts_src"], rec["host_ms"])
            self.last = rec
            self.frames += 1
            n += 1
        return n

    def _read_latest(self):
        if self.last is None:
            return None
        if self._last_seq_decoded == self.last["seq"]:
            return self._last_gray
        p = os.path.join(self.out_dir, "%010d_thermal.bin" % self.last["seq"])
        try:
            payload = open(p, "rb").read()
            _, _, gray = decode_thermal(payload)
        except (OSError, ValueError):
            return None
        self._prev_gray, self._last_gray = self._last_gray, gray
        self._last_seq_decoded = self.last["seq"]
        return gray

    # --- 5.2 ------------------------------------------------------------
    def thermal_frame(self, celsius=True):
        """The latest thermal frame: pixels (160x120 bytes), temps_c (flat list,
        optional), timestamp_ms on the shared clock, ffc_in_progress, seq."""
        self.poll()
        gray = self._read_latest()
        if gray is None:
            return None
        ts = self.clock_map.to_shared_ms(self.last["ts_ticks"], self.last["ts_src"])
        mean, sd = frame_stats(gray)
        return {"width": W, "height": H, "pixels_gray8": gray,
                "temps_c": gray_to_celsius(gray) if celsius else None,
                "range_c": (MIN_C, MAX_C),
                "timestamp_ms": ts, "seq": self.last["seq"],
                "ffc_in_progress": ffc_in_progress(gray, self._prev_gray, self.last["flags"]),
                "ffc_source": "sensor" if self.last["flags"] & IMG_FLAG_FFC_KNOWN else "image",
                "mean_c": round(MIN_C + mean * (MAX_C - MIN_C) / 255.0, 2),
                "std_gray": round(sd, 2)}
