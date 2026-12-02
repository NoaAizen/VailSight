# sensors.api - the whole sensor requirements list in one place (on the Jetson)

An implementation of the written requirements list "positions, calibration, GNSS and hardware synchronisation" (2026-08-17).
**Verified live on 2026-08-18** with a real N6 + Lepton + IWR1843: radar, IMU and thermal on one shared clock.

```python
from sensors.api import Rig
rig = Rig(stats_path="sync/bridge/stats.txt")   # default out_dir: sync/bridge/out
```
Precondition: the bridge is running (`cd sync/bridge && python3 n6_bridge_start.py && ./bridge_rx /dev/serial/by-id/usb-MicroPython* -o out/ > stats.txt &`).
Demo: `python3 -m sensors.api.demo --seconds 10 --stats sync/bridge/stats.txt`.
Tests (no hardware): `python3 -m pytest tests -q`.

## Requirement -> call map

| Req. | Call | Real source | Status |
|---|---|---|---|
| 1.1 | `rig.radar_detections_all()` | IWR1843 UART 921600, `mmwave_parser` -> `RadarFeed` | Live. **Every** return, walls included (`clutterRemoval 0` in the cfg). Fields: `range_m, azimuth_deg (+ = right), elevation_deg (+ = up), velocity_mps (+ = receding), snr_db, timestamp_ms, is_static` |
| 1.2 | `rig.shared_clock_ms()` | the Jetson's `CLOCK_MONOTONIC` (ms) | The radar is stamped with it directly; the N6 (IMU/thermal) is mapped onto it by `sync.clock.N6ClockMap` (a minimum filter over host_ms - n6_ticks; designed for ~2-5 ms accuracy, not independently measured) |
| 1.3 | `rig.radar_ego_velocity()` | least squares over the static returns | `speed_mps, speed_sigma_mps, static_count`; `yaw_rate_dps=None` without `lever_arm_m` (nothing is invented) |
| 2.1/2.2 | `rig.gnss_pvt()`, `rig.gnss_status_and_security()` | none - no receiver | Honestly returns `None` / `fix_type="No Fix"`. The interface is ready for a receiver |
| 3.1 | `Rig.RATES`, `Rig.DROP_POLICY` | measured live | See the table below |
| 3.2 | `rig.sensor_health_flags()` | all sensors | `imu_ok/imu_stale_ms, thermal_ok/thermal_stale_ms/thermal_ffc, radar_ok + radar{frame_gap, frames_lost_total, stale_ms, parser_desync, link}, bridge{gaps,lost,bad_crc,...}, clock_map_ready` |
| 4.1 | `rig.imu_attitude()` | the bridge's imu.csv, 200 Hz | `roll_deg, pitch_deg` from gravity; relative `yaw_deg` (gyro, bias learned while static); `yaw_sigma_deg` grows with moving time since `rig.reset_yaw()`; `is_static` (60 mg / 3 deg/s / 0.5 s); `timestamp_ms` |
| 4.2 | `rig.imu_raw()` | same source | `accel_mg, gyro_dps, timestamp_ms, seq` |
| 5.1 | `rig.camera_geometry()` | Lepton 3.5 datasheet values by default; a measured `K_th` is used if a calibration file is supplied (`sensors/api/cfg/calib_thermal_rgb.json`, not included in this repository) | 160x120, fx/fy/cx/cy/dist, hfov/vfov |
| 5.2 | `rig.thermal_frame()` | the bridge's frames | `pixels_gray8` (160x120), `temps_c` (0..255 = 15..45 deg C, 0.12 deg C step), `timestamp_ms`, **`ffc_in_progress` from the sensor itself** (`ffc_source="sensor"`; the N6 reads SYS_FFC_STATUS for every frame), `seq` |

## 3.1 Rates and drop policy (measured 2026-08-18)

| Sensor | Rate | Timestamp | When a frame is lost |
|---|---|---|---|
| IMU | **200 Hz** (0 loss over 190 s) | N6 ticks_us -> shared clock | The sample is simply missing from `imu.csv` (the timestamp jumps). A ring overflow on the N6 is counted (`imu_overflow`), not hidden |
| Thermal | **8.6 Hz** (the Lepton's maximum) | N6 -> shared | A missing frame = a `seq` jump, counted in `gaps/lost`; during FFC/re-init `thermal_ok=False` |
| RGB | 8.6 Hz | N6 -> shared | as above |
| Radar | **10 Hz** | arrival on the UART, shared clock | `radar_detections_all()` returns `[]` (or the last frame if it is fresh), `frame_gap=True` on the next frame, `frames_lost_total` accumulates; after 3 frames without data `radar_ok=False` |
| GNSS | - | - | no receiver |

Nothing returns NaN or invents a value; every loss is counted.

## Conventions worth knowing

- **IMU axes** (measured from the holds): the accelerometer measures the reaction force - the axis pointing *up* reads +1000 mg. Flat: +X up; on its side: +Y up; on its face: -Z up. How this sits relative to the camera is what an extrinsic solver recovers from `recording/samples/holds.json`. Until then `imu.DEFAULT_R_RIG_IMU` (up=+X, forward=+Z) applies - declared and replaceable: `Rig(R_rig_imu=...)`.
- **roll/pitch signs**: rig frame = x forward, y left, z up. A positive `pitch` = nose up; `roll = atan2(f_y, f_z)` (positive = the left side rises). If the opposite is wanted it is a single sign.
- **The radar's `is_static`** = "stationary in the world" after compensating for the rig's motion (residual < 0.25 m/s); when the rig is standing still it is |v| < 0.25.
- **FFC**: the flag comes from the Lepton (bit0 of the flags byte in the bridge's image header; the N6 reads `LEP_CID_SYS_FFC_STATUS`, 3.9 ms per frame, the rate is unaffected: 8.8 Hz). **Verified on a natural FFC on 2026-08-18:** 19 frames / 2.3 s flagged; during FFC the Lepton freezes the last frame (with noise) - image-based detection misses it - and after FFC the temperatures jump ~2.4 deg C. During FFC `thermal_ok=False`. If the flag is unknown (an old sender) there is a fallback to image-based detection, which is the weaker one.
- **Shared-clock accuracy** between the N6 and the radar: designed for ~2-5 ms (minimal USB latency), not independently measured.
- The thermal frame is raw - this Lepton's 14 dead rows are not corrected here (that is the consumer's job).

## Files
`../../sync/clock.py` shared clock and the N6 mapping - `radar.py` live radar + cfg push - `imu.py` attitude - `thermal.py` frame + FFC + geometry - `gnss.py` - `rig.py` the facade - `demo.py` - tests in `../../tests/api/`
