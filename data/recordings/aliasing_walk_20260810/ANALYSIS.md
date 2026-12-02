# Velocity-aliasing experiment - 2026-08-10 (task 7, tests 10-12)

449 frames / 44.8 seconds / 9.99 fps / zero resyncs mid-stream. A person walked back and forth in front of the radar at a normal pace.
The recording: `radar_frames.jsonl` (decoded) + `radar_raw.bin` (raw bytes - the replay infrastructure for task 8).

> **Updated after an independent reproduction review** (a radar-research verifier
> agent, recomputing from the raw data): the physics and the qualitative
> conclusion were confirmed; the timestamps and the success rate of the naive
> unfold were corrected. The previous version quoted 67% - that number did not reproduce.

## Main finding - the aliasing (velocity fold-over) was observed in practice (confirmed on reproduction)

**t ~ 10.9 seconds** (not "second 15" as written earlier): the person is walking away;
the smoothed position-delta gives ~ +1.06 m/s, **the radar reported -0.4869**
(opposite sign!), and the unfold recovered -0.4869 + 2 x 0.97372 = **+1.4605**. This is
exactly the trap described in the manual, on real data. (v_max = +/-0.97372 m/s with
bins of 0.121715 - computed from `odom_b_nogroup.cfg` and verified empirically: the
jsonl contains exactly 16 discrete velocities in the range -0.9737..+0.852.)

## The two decoding tools - status

1. **Velocity spread (micro-Doppler):** the median spread while walking is 0.487 m/s (peaks
   1.83 during arm waving) versus 0.243 while standing - a ratio of 2, a usable signal.
   Exactly 4/2/15 Doppler bins. Confirmed on reproduction.
2. **Position-vs-Doppler + unfold (candidates v +/- 2 x 0.97372):** in the review's reproduction:
   **98 frames** where a fold-over must have occurred (by the smoothed range-rate), with a
   single-frame success rate of **22-42%** depending on the tolerance (0.3-0.5 m/s). The original
   figure "45/67 = 67%" did not reproduce and must not be cited - the original analysis
   script was not saved.

## Why the naive unfold failed - and the real lesson of the experiment

The naive tracker (choosing "the large moving cluster") was captured by a **static
reflector at r ~ 1.8-2 m** that held it continuously at t ~ 34-37.6 (38 of the 75 failures
are around r ~ 2 m). The wall at 5-6 m is present in the point histogram but is not the
dominant trap, contrary to what was written earlier. The target jump previously reported as
"t = 36, true velocity 3.68" is in fact **t ~ 37.7-37.9**: the tracker jumps from r = 1.83 to
3.65 m (a spurious rdot of +3.6..+5.4).
The qualitative conclusion not only survives - it is strengthened: **unfolding depends on
stable tracking** (gating + track consistency) - exactly the reason the association task (10) exists.

## Data notes (important for replay and for task 8)

- **Coordinate frame:** the jsonl points are rotated into the project frame (x forward, y left)
  by `iwr1843_uart.py` - `(x,y,z) = (y_raw, -x_raw, z_raw)`. The parser
  `sensors/mmwave/mmwave_parser.py` emits raw TI axes. Do not mix the two.
- **Timestamps:** the jsonl has 25 pairs of near-duplicate timestamps (UART reads that
  arrived in a batch and were not split) - this disturbs single-frame delta estimates.
- **Frame padding:** the firmware pads frames to a multiple of 32 bytes from uninitialised memory (not
  zeros) - 385/451 frames in raw.bin have non-zero padding. `mmwave_parser.py`
  was fixed to accept this (all 451 frames decode). In replay the data must be fed in chunks
  (<= a few KB) - feeding the whole file at once exceeds FrameSync's 64 KB limit.
- raw.bin has 127 bytes of a partial frame at the start of the file (before frame 71813) -
  expected, this is the start of listening in mid-frame.

## Next steps

- Implement the unfold inside a real pipeline with a tracker (not single-frame).
- Tests 10-12: run the scenario on this recording as a fixture (in chunks!).
- Repeat the experiment outdoors / in a long corridor - here the walking range is short (1-5 m) and the turns are frequent.
- Resolve the config contradiction: `sensors/mmwave/configs/radar_10hz.cfg` gives v_max 0.649 -
  all the constants here assume 0.974 from `odom_b_nogroup.cfg`.
