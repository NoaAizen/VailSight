# radar_feed - the radar interface

An implementation of requirements 1 and 3 of the "full requirements list" (2026-08-17).
File: `sensors/mmwave/radar_feed.py` - tests: `tests/mmwave/test_radar_feed.py`

## Usage

```python
from radar_feed import RadarFeed
feed = RadarFeed()                       # simulation (default)

dets = feed.radar_detections_all()       # 1.1 - every return, walls included
now  = feed.shared_clock_ms()            # 1.2 - shared clock, milliseconds
ego  = feed.radar_ego_velocity()         # 1.3 - rig velocity from the walls
ok   = feed.sensor_health_flags()        # 3.2 - health flags
```

## What `radar_detections_all()` returns

A list; for every return: `range_m, azimuth_deg, elevation_deg, velocity_mps, snr_db, timestamp_ms`
plus `is_static` (a helper).

| Field | Convention |
|---|---|
| `azimuth_deg` | **+ = right** (TI: x right, y forward => `atan2(x, y)`) |
| `elevation_deg` | + = up |
| `velocity_mps` | + = moving away from the radar (Doppler, TI) |
| `snr_db` | decibels (TI's side-info / 10); `None` if it did not arrive |
| `timestamp_ms` | arrival time of the frame on the shared clock |
| `is_static` | "stationary **in the world**": the residual after compensating for the rig's motion < 0.25 m/s. While the rig is standing still it is simply \|v\| < 0.25 |

**Nothing is filtered.** Walls always come back. If `is_static` does not suit you - ignore it.

## radar_ego_velocity()

`{speed_mps, yaw_rate_dps, speed_sigma_mps, static_count}` - least squares over the static
returns, with outlier rejection (people). `yaw_rate_dps` is `None` unless
`RadarFeed(lever_arm_m=...)` was given (the radar's distance forward of the rotation axis) -
without it a yaw rate cannot be derived from a single radar, and none is invented.

## 3.1 Rate and drop policy

- `RadarFeed.RATE_HZ = 10`
- A lost frame => `radar_detections_all()` returns `[]` (or the previous frame if it is still "fresh"),
  no NaN and no exception. The clock keeps going. `frame_gap=True` on the next frame. After 3 frames
  without data `radar_ok=False`.

## 3.2 sensor_health_flags()

`radar_ok, frame_gap, no_points, parser_desync, stale_ms`

## What is not real yet

- **The default data source** is a simulation. The real pipeline (`ParsedFrameSource` + `mmwave_parser`)
  exists and is covered by tests; `sensors/api/radar.py` (`LiveRadar`) connects it to a live UART.
- **The shared clock** here is the Jetson's clock by default. Pass
  `RadarFeed(clock_ms=<function>)` to use another one - consumer code does not change.
