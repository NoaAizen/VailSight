# IMU static-holds recording - 2026-08-18

Recorded live from the N6 through the bridge (`bridge_rx`), 110 s, IMU at 200 Hz, 0 loss.

- `imu.csv` - all samples (`ts_src=0` -> tick = 1 us; columns as written by `bridge_rx`).
- `holds.json` - the output of `recording/imu_holds.py`: 8 static holds in `RigOrientation`
  form (`camera_gravity` = null, by agreement). 20/28 pairs >= 15 deg - enough for a solver.

The thermal and RGB frames captured inside each hold window were deliberately
**not** published with this repository (they are camera images of the lab
environment).

## Poses (by the direction of gravity in the IMU frame)
| Hold | a (mg) | What it is |
|---|---|---|
| 01-03 | (+1002, 4, 15) | flat on the table - **IMU +X = up** (the accelerometer measures the reaction force: the axis pointing up reads +1 g) |
| 04, 05 | (-160, +980, -20/-180) | on its side - **+Y = up** (05 tilted a further ~10 deg) |
| 06, 07 | (+75, -19, -988) | on its face - **-Z = up** (+Z down) |
| 08 | (+1002, 3, 2) | flat again |

## Good to know
- Holds 04-07 are short (2-6 s each, ~400-1100 samples) - stable (gyro < 3 deg/s,
  standard deviation 3-10 mg) but shorter than recommended (10-20 s). For the next round: put it down and count to 20.
- **The calibration board was not in frame** - so `camera_gravity` cannot be computed from this recording;
  it is good for checking the axes and for an IMU solver, not for a final camera<->IMU calibration.
- Lesson: the fixture must rest on something - held in the hand the gyro shows 9-11 deg/s and no hold qualifies.
