"""Requirement 2 - GNSS. There is no receiver on the rig yet (2026-08-18). The
interface exists so that consuming code runs unchanged; it honestly reports
"no fix" and never invents a position.

When a receiver arrives (NMEA/UBX over USB, or gpsd), implement
GnssSource.poll() to fill self.pvt / self.status - the calls made by consumers
do not change. The jamming/spoofing flags need a receiver that reports them
(u-blox M8/M9 with UBX-MON-RF / UBX-SEC-SIG).
"""


class Gnss:
    available = False

    def gnss_pvt(self):
        """2.1 - None when there is no navigation solution (no receiver / No Fix)."""
        return None

    def gnss_status_and_security(self):
        """2.2 - status and security."""
        return {"fix_type": "No Fix", "jamming_indicator": False,
                "spoofing_indicator": False, "receiver_present": False}
