"""sensors.api - the interface through which a consumer (e.g. the fusion code)
receives every sensor on the Jetson: radar, IMU, thermal camera, GNSS stub,
all on one shared clock.

Implements the written requirements list "positions, calibration, GNSS and
hardware synchronisation" (2026-08-17). Entry point: Rig (rig.py). Names and
fields follow that requirements document.
"""
from .rig import Rig                      # noqa: F401
from sync.clock import shared_clock_ms    # noqa: F401
