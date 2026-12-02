"""Requirement 1.2 - shared_clock_ms(): one shared clock for every sensor.

The shared clock is the Jetson's CLOCK_MONOTONIC, in milliseconds. It never
jumps (even if someone adjusts the wall clock) and starts from zero at boot.
The radar is stamped with it directly (the arrival time of the frame on the
UART). The N6 stamps records with its own clock (ticks_us); N6ClockMap maps
that clock onto the shared one.

How the mapping works: every record from the N6 carries (n6_ticks, host_ms) -
the time it was created on the N6 and the time it arrived on the host
(bridge_rx writes both). The difference
host_ms - n6_ticks/1000 = offset + latency. The latency is always >= 0 and
varies; the offset is constant (up to slow clock drift). So the offset is
estimated as the minimum of that difference over the most recent window (the
classic minimum filter for clock synchronisation). Designed accuracy: ~2-5 ms
(minimal USB latency; not independently measured) - far below the 200 ms that the consuming (fusion) side
had named as the problem threshold.
"""
import time
from collections import deque


def shared_clock_ms():
    """A single monotonic counter, in milliseconds (int)."""
    return time.monotonic_ns() // 1_000_000


class N6ClockMap:
    """Maps N6 ticks (1 us or 0.5 us depending on ts_src) to the shared clock (ms)."""

    def __init__(self, window=2000, drift_ppm_max=200.0):
        self._pairs = deque(maxlen=window)     # (n6_ms, host_ms)
        self._offset_ms = None                 # host_ms - n6_ms (min-filtered)
        self._n = 0
        self._drift_ppm_max = drift_ppm_max

    @staticmethod
    def ticks_to_ms(ticks, ts_src):
        return ticks / 1000.0 if ts_src == 0 else ticks / 2000.0

    def observe(self, n6_ticks, ts_src, host_ms):
        n6_ms = self.ticks_to_ms(n6_ticks, ts_src)
        self._pairs.append((n6_ms, host_ms))
        self._n += 1
        d = host_ms - n6_ms
        if self._offset_ms is None or d < self._offset_ms:
            self._offset_ms = d
        elif self._n % 500 == 0:
            # re-derive from the window so a slow drift is followed (the min of
            # a window, not the min of all time)
            self._offset_ms = min(h - n for n, h in self._pairs)

    @property
    def ready(self):
        return self._offset_ms is not None

    @property
    def offset_ms(self):
        return self._offset_ms

    def to_shared_ms(self, n6_ticks, ts_src):
        """N6 timestamp -> shared clock. None until the first record has been observed."""
        if self._offset_ms is None:
            return None
        return int(round(self.ticks_to_ms(n6_ticks, ts_src) + self._offset_ms))
