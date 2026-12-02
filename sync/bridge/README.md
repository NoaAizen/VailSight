# N6 -> Jetson bridge

Carries the camera frames (thermal + RGB) and the IMU samples from the N6 board to the
Jetson over USB, in a binary format with a running sequence number, a timestamp and a CRC on
every message - so that the fusion code on the Jetson (and the IMU layer) receives data that
can be trusted, and every loss is counted instead of silently disappearing.

| File | Role |
|---|---|
| `bridge_protocol.h` | **The contract** - the message layout, C side |
| `bridge_protocol.py` | The same contract in Python (runs on the N6 and on a PC) + a `Decoder` |
| `n6_bridge_tx.py` | The sender - runs **on the N6**. `Bridge` = the hardware-free core, `main()` = the sensor wiring |
| `n6_bridge_start.py` | Launcher - pushes the sender to the N6 (raw REPL). With `--record` it also records and prints statistics |
| `bridge_rx.c` | The receiver - runs **on the Jetson**, in C. Opens read-only, never transmits |
| `../../tests/bridge/` | Tests: contract, sender, receiver (pty + file, also in an ASan build) |

## Running
```
make test                                   # build + all tests, no hardware (pty tests need Linux/macOS)
python3 n6_bridge_start.py --record s.bin --seconds 10   # live check + recording
./bridge_rx s.bin -o out/                   # replay the recording through the C receiver
python3 n6_bridge_start.py && ./bridge_rx /dev/serial/by-id/usb-MicroPython_Pyboard* -o out/   # live
```
`out/` will contain `<seq>_thermal.bin` / `<seq>_rgb.bin` (the data as sent), `imu.csv`
with **unwrapped** timestamps (no rollover) + a `host_ms` column (the host clock at reception = the shared clock),
and `frames.csv` (seq, type, ts_ticks, ts_src, host_ms, len) for every frame. `imu.csv` is written line by line (live readers see every sample within ms).

## Live view in a browser
```
python3 n6_bridge_start.py                                   # 1. start the sender on the N6
./bridge_rx /dev/serial/by-id/usb-MicroPython* -o out/ > stats.txt &   # 2. receiver
python3 bridge_view.py out/ --port 8090 --stats stats.txt    # 3. view: http://<jetson>:8090
```
(`bridge_view.py` reads only what `bridge_rx` wrote - there is no second reader on the USB port. `out/` grows ~10 MB/minute - clean it up.)

## Measured live (2026-08-18, after the gc + IMU-ring fixes)
- 190 s continuous: **0 lost frames, 0 bad CRC, 0 resyncs**, thermal 8.6 Hz, RGB 8.6 Hz, **IMU exactly 200.0 Hz**, ~228 KB/s.
- The ~4 s stall every ~45 s seen on 2026-08-17 **is gone** - the root cause was `gc.collect()` on the N6 (~1 s, which kills the Lepton), triggered by ~60 KB of garbage per frame in the sender. The fix: a zero-copy send (`_send` writes the header and then the payload in place; the IMU is packed into a fixed buffer).
- The IMU was 148 Hz after the first fix: `pack_records` held `busy` for the whole packing loop (~30 ms per frame = 6 lost samples). Now the timer keeps sampling during packing, and the only critical section is `_compact` (moving the new samples to the start of the ring).
- After Ctrl-C of an old sender its timer keeps running and starves the REPL (characters get swallowed, the `OK` arrives as `K`) - the launcher now does a soft reset (Ctrl-B, Ctrl-D) before pushing.
- Remaining: a single read gap of ~1.8 s on the host side (`max_read_gap`) - **with no** data loss and no hole in the IMU (the board waits, the ring absorbs ~5 s).
- **Lepton FFC flag** (2026-08-18): the sender reads `IOCTL_LEPTON_GET_ATTRIBUTE(0x0244)` for every frame (3.9 ms) and sets bit0/bit1 in the flags byte of the image header; the `flags` column of `frames.csv`. A natural FFC = ~2.3 s of a frozen frame, followed by a ~2.4 deg C jump.
- IMU holds: `recording/imu_holds.py` on that recording found only holds with the same orientation (the board was not moved) and correctly reported "NOT enough" - and correctly identified real touches of the fixture as motion.

## Measured live (2026-08-17, Jetson <-> real N6)
- **Thermal 8.6 Hz - RGB 8.7 Hz - IMU ~190 Hz - ~190 KB/s**, zero loss on the sender side, zero bad CRC - in steady state.
- IMU verified: |a| = 1002 mg at rest, the **X** axis points along gravity when the board lies in its usual orientation.
- The firmware (MicroPython 1.28) has no `pyb.USB_VCP` - write through `sys.stdout.buffer`; the receiver **must raise DTR/RTS** (without it: 2.8 Hz + garbage).
- **A host USB stall of ~3.9 s every ~30-60 s** (`max_read_gap`) - the board blocks, and on exiting the stall one 1,024 B block is lost (= one thermal frame, reported as bad_crc+gap). Not the code, not the disk, not the load - suspected: USB/CPU power management on the Jetson (needs sudo: `journalctl -k`, hub power/control, nvpmodel).
- During such a stall the IMU's software timer does not run (the board is blocked in a write) - the samples are simply not taken; the hole is visible in the timestamps. Hardware: this is a limitation of the soft `machine.Timer`.

## Not done yet
- The timestamp is `ticks_us` (it wraps every 17.9 min; the receiver unwraps it). Moving to TIM2 = a change of `ts_src` only.
- The sensor itself updates at ~50-60 Hz; sampling at 200 Hz yields duplicates (harmless, could be reduced to 100).
- Live hand-off to fusion (socket / shared memory) - for now the receiver writes to disk.
- The N6 may be held by another viewer (`fuser /dev/ttyACM0`) - only one process reads from the port.
