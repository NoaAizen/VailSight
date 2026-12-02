# task1_timer_probe.py - task 1: map the N6's timers.
#
# What the script answers:
#   A. For every timer - does it exist, what is its frequency, and is the
#      counter 16 or 32 bits wide.
#   B. For every pin (P4-P9) - which (timer, channel) combinations accept
#      input capture.
#   C. Whether *two* IC channels can be held on the same timer at the same
#      time (VSYNC + SYNC_OUT).
#   D. Whether the combination we chose also survives while the camera runs
#      (a collision check).
#
# How to run: connect the N6 over USB, open the OpenMV IDE, paste this file
# and press the green arrow. No wiring is needed - the script asks the chip
# "what do you have"; it does not measure real signals yet.
#
# What to record at the end: the output of the four parts, in your session notes.

import pyb

# The pins that an earlier check (28/07) found to be the only ones with a timer
# alt-function. The other pins on the header are simply not connected to any
# timer - there is no point testing them.
PINS = ['P4', 'P5', 'P6', 'P7', 'P8', 'P9']

# Plausible timer numbers on the STM32N6. Whatever does not exist in the firmware
# simply raises an error - and that is fine; "does not exist" is also an answer
# that we record.
TIMERS = [1, 2, 3, 4, 5, 8, 12, 13, 14, 15, 16, 17]

print("=" * 60)
print("part A: timer inventory - width and clock")
print("=" * 60)
# The trick for the counter width: ask for a 32-bit period (0xFFFFFFFF).
# A 16-bit timer has nowhere to store such a number - it is truncated to 0xFFFF.
# Reading back what was actually stored lets the hardware itself reveal the width.
for t in TIMERS:
    try:
        tim = pyb.Timer(t, prescaler=0, period=0xFFFFFFFF)
        real = tim.period()
        width = 32 if real > 0xFFFF else 16
        print("TIM%-2d  width=%2d-bit  period_readback=0x%X  source=%d Hz"
              % (t, width, real, tim.source_freq()))
        tim.deinit()
    except Exception as e:
        print("TIM%-2d  -- %s" % (t, e))

print()
print("=" * 60)
print("part B: which (timer, channel) gives IC on each pin")
print("=" * 60)
# Just try everything: for every pin, every timer, every channel 1-4 - is an IC
# channel obtained? An illegal combination fails immediately with ValueError,
# so the experiment is safe.
for pin_name in PINS:
    found = []
    for t in TIMERS:
        for ch in (1, 2, 3, 4):
            tim = None
            try:
                tim = pyb.Timer(t, prescaler=399, period=0xFFFF)
                tim.channel(ch, pyb.Timer.IC, pin=pyb.Pin(pin_name),
                            polarity=pyb.Timer.RISING)
                found.append("TIM%d_CH%d" % (t, ch))
            except Exception:
                pass
            if tim:
                try:
                    tim.deinit()
                except Exception:
                    pass
    print("%s: %s" % (pin_name, ", ".join(found) if found else "no IC route"))

print()
print("=" * 60)
print("part C: two IC channels on ONE timer, simultaneously")
print("=" * 60)
# Why does it matter that both signals are on the same timer? Because then both
# timestamps are read from exactly the same counter - zero skew between clocks.
# Two separate timers = two clocks that have to be aligned, a problem that is
# better never created.
#
# Based on the 28/07 check: P4 and P5 are both on TIM2 (the exact channels are
# revealed in part B; if part B showed other channels, update CH_P4/CH_P5 here
# from the output).
CH_P4 = 3   # <-- update from the part B output
CH_P5 = 4   # <-- update from the part B output
try:
    # prescaler=199 on a 400 MHz clock: every tick = 200/400 MHz = 500 ns.
    tim2 = pyb.Timer(2, prescaler=199, period=0x3FFFFFFF)
    ch_a = tim2.channel(CH_P4, pyb.Timer.IC, pin=pyb.Pin('P4'),
                        polarity=pyb.Timer.RISING)
    ch_b = tim2.channel(CH_P5, pyb.Timer.IC, pin=pyb.Pin('P5'),
                        polarity=pyb.Timer.RISING)
    print("SUCCESS: TIM2 holds both IC channels at once")
    print("  P4 -> %s" % ch_a)
    print("  P5 -> %s" % ch_b)
    print("  counter now = %d (free-running)" % tim2.counter())
    # Optional experiment: touch a wire from 3V3 to P4 - capture() jumps to the
    # counter value at the moment of the touch. That is how input capture looks:
    # >>> ch_a.capture()
    tim2.deinit()
except Exception as e:
    print("FAILED: %s" % e)
    print("  -> if this fails, update CH_P4/CH_P5 from part B output")

print()
print("=" * 60)
print("part D: does the camera steal our timer?")
print("=" * 60)
# The camera firmware itself uses certain timers. If TIM2 is taken by the
# camera, it is better to find out now and not in the middle of integration.
# We initialise the sensor, then try again to grab both channels.
try:
    import csi
    cam = csi.CSI()          # the module's default; if the LEPTON is connected,
    cam.reset()              # this initialises it (remember the trap: csi.LEPTON
                             # is the sensor type, not a parameter to be guessed).
    print("camera initialized")
except Exception as e:
    print("camera init failed (%s) - running part D without it" % e)

try:
    tim2 = pyb.Timer(2, prescaler=199, period=0x3FFFFFFF)
    tim2.channel(CH_P4, pyb.Timer.IC, pin=pyb.Pin('P4'),
                 polarity=pyb.Timer.RISING)
    tim2.channel(CH_P5, pyb.Timer.IC, pin=pyb.Pin('P5'),
                 polarity=pyb.Timer.RISING)
    print("SUCCESS: TIM2 dual-IC still works with the camera up")
    tim2.deinit()
except Exception as e:
    print("CONFLICT: %s" % e)
    print("  -> TIM2 is taken by the camera pipeline; fall back to the")
    print("     other pins/timers found in part B and re-run part C there")

print()
print("done. paste the full output into your session notes")
