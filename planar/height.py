"""Landing and levitating a shuttle for a coordinator (``Coordinator``, ``WindowedTable``): the xbot set down
on the table where it stands, so that what it carries rests on what stands under it there (a scale's pedestal
under the filling needle), and lifted again, to a height (at most 4 mm on the lab's S3 xbots).

Only a shuttle standing still with no goal is landed or levitated, and a landed one is given no goal: it moves
in X and Y again once levitated (``ErrorID.XBOT_LANDED``). The coordinator's planners count it as standing
still (a wall). Each call gives back at once (an ErrorID) and ``finished(ok, error, None)`` once the driver
reads the xbot landed, or levitated at its height, as a move's does.
"""

import logging

from .driver import HOVER_Z_M, Z_TOLERANCE_M, DriverError
from .statemachines import ErrorID

log = logging.getLogger(__name__)

GRACE_S = 2.0          # longer than the driver says it takes, and it has failed (MOTION_TIMEOUT)


class HeightMoves:
    """The landings and levitations under way: xid -> (land, z, finished, deadline)."""

    def __init__(self, driver):
        self.driver = driver
        self.going = {}

    def start(self, xid, land, z, finished, now, reading) -> ErrorID:
        """Land (``land``) or levitate to ``z`` (m; None: the hover height) the xbot read as ``reading``."""
        if xid in self.going:
            return ErrorID.BUSY
        if z is None and not land:
            z = HOVER_Z_M
        if reading is None or reading.state == "off":
            return ErrorID.XBOT_NOT_DETECTED
        if reading.state != "idle":
            return ErrorID.BUSY if reading.state == "moving" else ErrorID.XBOT_FAULT
        try:
            took = self.driver.land(xid) if land else self.driver.levitate(xid, z)
        except DriverError as e:
            log.error("xbot %d: %s: %s", xid, "land" if land else "levitate", e)
            return e.code
        self.going[xid] = (land, z, finished, now + took + GRACE_S)
        return ErrorID.NONE

    def tick(self, now):
        """Each landing or levitation the driver reads done is finished; one that takes too long fails."""
        if not self.going:
            return
        try:
            readings = self.driver.read()
        except DriverError:
            return                                  # the coordinator handles a lost PMC
        for xid, (land, z, finished, deadline) in list(self.going.items()):
            r = readings.get(xid)
            if r is not None and r.state == "idle" and (
                    r.landed if land else not r.landed and abs(r.z - z) <= Z_TOLERANCE_M):
                del self.going[xid]
                finished(True, None, None)
            elif r is None or r.state in ("fault", "off") or now > deadline:
                del self.going[xid]
                finished(False, ErrorID.MOTION_TIMEOUT if r is not None and r.state == "idle" else ErrorID.XBOT_FAULT,
                         None)

    def cancel(self, xid):
        self.going.pop(xid, None)

    def fail(self, xid, error):
        """The xbot failed otherwise (the coordinator saw its fault first): what was under way has failed with it."""
        if xid in self.going:
            self.going.pop(xid)[2](False, error, None)
