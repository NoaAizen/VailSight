# ValiSight - sensor integration, clock sync and radar-camera calibration

> 🏆 ValiSight was one of **3 winning projects out of 64 teams** in the **MAFAT B.U.I.L.D** competition (September 2026).

ValiSight is a multi-sensor perception and navigation system. It fuses a **mmWave radar, an IMU, a thermal camera and an RGB camera**, running on an **NVIDIA Jetson** and an **OpenMV N6** board.

This repository is my part of the project. The full ValiSight system, including fusion, tracking and navigation, is described in a separate README for the whole team project.

**This repository contains the part I built (Noa Aizen):** the layer that gets every sensor onto the Jetson on **one shared clock**, the API and recording tools the rest of the team consumed, the mmWave parser/replay and its test suite, and the hands-on **radar-to-RGB calibration** data collection. The team's fusion, tracking, navigation and AI-detection code is **not** part of this repository.

## Contents

- [System overview](#system-overview)
- [My contributions](#my-contributions-noa-aizen)
- [Radar-to-RGB calibration](#radar-to-rgb-calibration)
- [Repository layout](#repository-layout)
- [Install](#install) / [Run](#run) / [Running the tests](#running-the-tests)
- [Tech stack](#tech-stack) / [Limitations](#limitations)

## System overview

```mermaid
flowchart LR
    subgraph N6["OpenMV N6 board"]
        TH["Thermal camera<br/>(Lepton, 160x120)"]
        RGB["RGB camera"]
        IMU["IMU<br/>(200 Hz)"]
        TX["n6_bridge_tx.py<br/>binary records:<br/>seq + timestamp + CRC"]
        TH --> TX
        RGB --> TX
        IMU --> TX
    end
    subgraph JET["NVIDIA Jetson"]
        RX["bridge_rx.c<br/>(C receiver)<br/>CRC check, resync, loss counters"]
        CLK["N6ClockMap<br/>N6 ticks to CLOCK_MONOTONIC"]
        RADAR["LiveRadar + mmwave_parser"]
        API["Sensor API (Rig)<br/>one shared clock"]
        RX --> CLK --> API
        RADAR --> API
    end
    RAD["TI IWR1843<br/>mmWave radar"] -- "USB" --> RADAR
    TX -- "USB" --> RX
    API --> FUS["Team fusion / tracking /<br/>navigation code<br/>(not in this repo)"]
```

### Hardware

| Component | Part | Connected to |
|---|---|---|
| mmWave radar | TI IWR1843 (IWR1843BOOST) | Jetson, over USB (XDS110 virtual serial ports) |
| Thermal camera | FLIR Lepton, 160x120 radiometric | OpenMV N6 |
| RGB camera | RGB sensor on the N6 (JPEG frames) | OpenMV N6 |
| IMU | IMU on the N6 board, sampled at 200 Hz | OpenMV N6 |
| Edge compute | OpenMV N6 | Jetson, over USB |
| Main compute | NVIDIA Jetson | - |

## My contributions (Noa Aizen)

Everything below is code in this repository.

**1. N6 -> Jetson USB bridge** (`sync/bridge/`)
- A **binary protocol** with a running **sequence number, timestamp and CRC on every record**, so a loss is counted instead of silently disappearing. The contract is written once in C (`bridge_protocol.h`) and once in Python (`bridge_protocol.py`, which runs on the N6 and on a PC).
- A **C receiver** (`bridge_rx.c`) for the Jetson: it opens the port read-only, verifies CRCs, resynchronises after errors, counts gaps and bad records, and writes `imu.csv` / `frames.csv` and the frame files.
- A zero-copy MicroPython sender (`n6_bridge_tx.py`) and a launcher (`n6_bridge_start.py`) that pushes it to the board, plus a browser live view (`bridge_view.py`).
- Live-verified on the real N6 + Jetson on 2026-08-18: **190 s continuous with 0 lost records, 0 bad CRCs and 0 resyncs** - thermal 8.6 Hz, RGB 8.6 Hz, IMU 200.0 Hz, ~228 KB/s. Debugging that run found and fixed the root cause of a ~4 s stall (`gc.collect()` on the N6, triggered by per-frame garbage in the sender); see [sync/bridge/README.md](sync/bridge/README.md).
- The Lepton's flat-field-correction (FFC) state is read from the sensor and carried in the image header, because detecting FFC from the image alone proved unreliable.

**2. Clock synchronisation** (`sync/clock.py`)
- `shared_clock_ms()` is the Jetson's `CLOCK_MONOTONIC`; the radar is stamped with it on arrival.
- `N6ClockMap` maps the N6's own timestamps onto it with a **minimum filter over `host_ms - n6_ticks`** (the classic one-way clock-offset estimator: latency is always >= 0, so the minimum is the offset). It is designed for **~2-5 ms accuracy (not independently measured)**.

**3. Sensor API** (`sensors/api/`)
- `Rig` is one entry point for radar detections, ego-velocity, IMU raw/attitude, thermal frames (with the FFC flag), health flags, rates and drop policy - all timestamped on the shared clock. It implements a written requirements list from the consuming team. GNSS is a stub that reports No Fix (there was no receiver).
- `recording/imu_holds.py` turns a bridge recording into static IMU holds for an IMU-camera solver; `recording/samples/` holds a real 110 s, 200 Hz sample.

**4. mmWave parser, replay and tests** (`sensors/mmwave/`, `tests/mmwave/`)
- `mmwave_parser.py` (frame sync + TLV parsing for the IWR1843), `radar_feed.py` (detections, ego-velocity from static returns by least squares, health flags) and `replay.py` (feeds a recorded raw stream back through the parser).
- A recorded walking experiment (`data/recordings/aliasing_walk_20260810/`) is used as a deterministic replay fixture. It documents a real Doppler-velocity **aliasing** event and why a naive unfold fails - see its [ANALYSIS.md](data/recordings/aliasing_walk_20260810/ANALYSIS.md).
- A test suite for the parser, feed and replay: frame sync, TLV parsing, physics invariants and replay determinism (see [Running the tests](#running-the-tests)).
- The radar connects to the Jetson over USB (the board's XDS110 exposes it as virtual serial ports; 921600-baud data port). Routing the radar's UART to the OpenMV N6 was planned and bring-up tools were written, but that path was deferred because the N6's UART has no DMA and could drop bytes while the cameras run.

The radar-to-RGB calibration day, which I ran, is described in the next section.

## Radar-to-RGB calibration

**My part:** I ran the calibration day and collected and picked the 22+6 correspondence points (22 fit points and 6 held-out validation points, at 2-8.6 m). The solver and the fit were team work and are not in this repo; the data and results are in [calibration/results/](calibration/results/).

**Goal:** project radar detections onto the RGB image (640x400, f = 525 px, so 1 deg is about 9.2 px).

**Method.** The radar-to-camera extrinsics are found from hand-made correspondences: a corner reflector at known stations, its radar detection (x forward, y left, z up) and the pixel of the reflector vertex clicked in the RGB frame. The team's solver (not in this repository) is built on OpenCV `solvePnP` (RANSAC plus LM refinement, with image axes whitened by the radar's angular error). The **final 2026-08-18 solution is a reduced formulation**, because the radar's elevation reads about 3x too high on this rig and cannot be trusted:

| Parameter | How it was determined | Value |
|---|---|---|
| yaw | solved from horizontal (u) evidence only | -0.06 deg (bootstrap std 0.24 deg) |
| pitch | solved from stations whose reflector was at antenna height | -4.31 deg |
| roll | set to mechanical | 0 |
| translation t | caliper measurements (camera above radar) | [0, 74.9, 8.8] mm |

**Results** (all from [`radar_rgb_2026-08-18.json`](calibration/results/radar_rgb_2026-08-18.json) and the files beside it; stations at 1.98-8.6 m, azimuth -14.6 to +20.2 deg):

| Check | n | Median | 95th pct | Max |
|---|---|---|---|---|
| Fit, horizontal (u) | 22 | 7.1 px (0.77 deg) | 18.3 px (2.0 deg) | 23.5 px |
| **Held-out validation, horizontal (u)** | **6** | **15.4 px (1.68 deg)** | 25.0 px (2.7 deg) | 25.6 px |
| Fit, vertical (v), after pitch | 14 | 2.6 px | 7.6 px | 8.3 px |
| Held-out, vertical (v) | 5 | 10.6 px | 18.2 px | 18.2 px |
| Dynamic check: walking person vs. projected radar centroid | 67 frames | 9.5 px (1.03 deg) | p90 25 px | - |
| Repeatability after a radar USB power cycle | 4 stations | 6.8 px (0.75 deg) | - | 13.6 px |

**The acceptance gate was not met.** The project's own target for the held-out median was **<= 0.72 deg**; the result is **1.68 deg** (`"met": false` in the result file). The notes attribute the limit to **the radar's azimuth quantisation of about 1.8 deg (FFT bins)**, which gives a floor of roughly +/-8 px per station; the scatter is sensor resolution, not a misalignment of the mount. Further caveats recorded on the day:
- Vertical (v) is only valid for targets near antenna height or far away; radar elevation is not used.
- Lateral walking validation shows 16-21 px of error that is mostly walking speed x 0.1 s timing, not calibration.
- A standing person is not seen by the radar with the configuration used; it appears as soon as it moves.
- The large 50 cm reflector proved unreliable after the power cycle and was not used again.
- The 15 m walking validation was planned but deferred. Nothing beyond 8.6 m was measured.

Full day notes: [calibration/results/README.md](calibration/results/README.md).

## Repository layout

```
sensors/
  mmwave/     IWR1843 parser, radar feed, replay, radar .cfg files, radar bring-up tools
  api/        Rig: radar, IMU, thermal and GNSS-stub API on one shared clock
sync/
  clock.py    shared_clock_ms() and N6ClockMap
  bridge/     N6 -> Jetson protocol (C + Python), C receiver, sender, launcher, live view
recording/    imu_holds.py and a real IMU sample recording
calibration/results/   2026-08-18 radar-RGB calibration data and results
data/recordings/       recorded radar walk used as a replay fixture
tests/                 pytest tests
```

## Install

Python 3.11 was used. The tests need only the standard library and pytest.

```bash
python -m venv .venv && source .venv/bin/activate     # Windows: .venv\Scripts\activate
pip install -r requirements-dev.txt                   # pytest + pyserial + pillow
```
The C receiver needs `gcc` and the zlib headers (`apt install build-essential zlib1g-dev`).

## Run

Needs the real hardware (IWR1843 on the Jetson, N6 over USB):

```bash
cd sync/bridge && make                                       # build bridge_rx
python3 n6_bridge_start.py && ./bridge_rx /dev/serial/by-id/usb-MicroPython* -o out/ > stats.txt &
cd ../.. && python3 -m sensors.api.demo --seconds 10 --stats sync/bridge/stats.txt
```
Replay without hardware: `sync/bridge/bridge_rx <recording.bin> -o out/` replays a bridge recording through the C receiver, and
`python sensors/mmwave/replay.py data/recordings/aliasing_walk_20260810/radar_raw.bin --chunk 4096` replays the radar recording through the parser.

## Running the tests

```bash
pytest
```

None of the tests need hardware. They use synthetic frames and the recorded replay data in `data/`.

## Team

Developed as a team project in the MAFAT B.U.I.L.D competition (2026).

## Tech stack

Python - C - MicroPython - Linux - NVIDIA Jetson - OpenMV N6 (STM32N6) - TI IWR1843 mmWave radar - FLIR Lepton - OpenCV `solvePnP` (team calibration solver) - pytest - sensor fusion - clock synchronisation - USB serial protocols

## Limitations

- This is one contributor's slice of a team project; the fusion, tracking, navigation, mapping and AI-detection parts are not here.
- Hardware, and the full raw recordings and camera images, are not included. No images or video are published.
- The calibration solver and fit are team work and are not in this repository. The numbers above are the recorded results, and the 0.72 deg gate was not met.
- GNSS is a stub; the IMU-camera extrinsics are a declared default until a solver provides them.
