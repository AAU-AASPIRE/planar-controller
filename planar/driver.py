"""Define the serialized driver interface and feedback types; units are metres, radians and seconds."""

from dataclasses import dataclass

from .statemachines import ErrorID

# Height (Z, m): a levitated xbot flies at HOVER_Z_M unless told otherwise, between Z_RANGE_M. The lab's xbots are
# the smallest, S3 (120 x 120 mm): at most 4 mm up (the user, 22 Dec 2026). The hover height is the user's (1 Jan 2027):
# an empty shuttle shakes at 1 mm and not at 3 mm (measured 28 Dec 2026), and the modules' and robots' places were
# taken at 3 mm. The PMC itself lifts an xbot to PMC_Z_M only. The lowest flying height is an assumption.
HOVER_Z_M = 0.003
PMC_Z_M = 0.001
Z_TOLERANCE_M = 0.0002  # at its height
Z_RANGE_M = (0.0005, 0.004)
LAND_S = 0.4          # landing or levitating, as the PMC's LEVITATIONSPEED APPROX_400MS
WEIGH_S = 0.2         # how long the PMC weighs, as Planar Motor recommends
Z_SPEED_M_S = 0.01    # a height change once levitated


@dataclass
class Reading:
    """One xbot as the driver reads it. state: idle, moving, fault or off; detail: the PMC's word for it.
    z: its height (m); landed: it rests on the table (state idle, detail XBOT_LANDED): it moves in X and Y only
    once levitated again."""
    x: float
    y: float
    rz: float
    state: str
    detail: str = ""
    z: float = HOVER_Z_M
    landed: bool = False


class DriverError(Exception):
    """A driver failure with the controller ErrorID used by tasks and modules."""
    def __init__(self, message, code=ErrorID.PMC_ERROR):
        """Store the failure message and normalize its controller error code."""
        super().__init__(message)
        self.code = ErrorID(code)


class Driver:
    """Interface for PMC connection, motion, feedback and optional equipment features. Implementations
    serialize calls across threads.
    """
    supports_blended_moves = False

    def move_blended(self, xid, path, speed, accel) -> float:
        """A RoundedPath, fixed orientation, ending at rest; estimated duration in seconds."""
        raise DriverError("this driver has no blended XY motion")

    def connect(self):
        """Connect, take mastership, recover and levitate xbots (to HOVER_Z_M), and return the Layout. Raise
        MASTERSHIP_LOST if control is unavailable.
        """
        raise NotImplementedError

    def read(self) -> dict:
        """{xid: Reading}; a DriverError MASTERSHIP_LOST once another program has taken mastership."""
        raise NotImplementedError

    def move(self, xid, x, y, speed, accel) -> float:
        """A straight move to (x, y), at most speed m/s and accel m/s^2; the seconds it should take."""
        raise NotImplementedError

    def rotate(self, xid, rz) -> float:
        """Turn to rz the shortest way (by at most half a turn); the seconds it should take."""
        raise NotImplementedError

    def stop(self, xid=0):
        """Stop the xbot at once (0: every xbot)."""
        raise NotImplementedError

    def land(self, xid) -> float:
        """Set the xbot down on the table where it stands (what it carries comes to rest on whatever stands
        under it there: a scale's pedestal, say); the seconds it should take. It reads as moving meanwhile, then
        idle and landed. An xbot moving, in fault or off is refused."""
        raise DriverError("this PMC cannot land an xbot")

    def levitate(self, xid, z=None) -> float:
        """Lift the xbot off the table (landed) and bring it to height z (m, within Z_RANGE_M; None: HOVER_Z_M), or
        change its height (levitated); the seconds it should take. It reads as moving meanwhile. A height out of
        range is OUT_OF_RANGE."""
        raise DriverError("this PMC cannot levitate an xbot to a height")

    def auto_drive(self, xids, targets, speed, accel):
        """Route these xbots with the PMC's own auto routing, each to one of the targets ((x, y), any to
        any), at most speed and accel; the xbots read as moving until they are there.
        """
        raise DriverError("this PMC has no auto routing")

    def close(self):
        """Disconnect from the PMC (the controller is stopping)."""

    def pause(self, xid):
        """Pause the xbot's motion where it is (it reads as idle meanwhile) until resume()."""
        raise DriverError("this PMC cannot pause a motion")

    def resume(self, xid):
        """Carry on with the motion paused."""
        raise DriverError("this PMC cannot pause a motion")

    def payload(self, xid):
        """(kg, centre of gravity height m, max acceleration m/s^2) as the PMC has them; None: unknown."""
        return None

    def set_payload(self, xid, kg, cg_height):
        """Set payload kg and centre-of-gravity height m; return max acceleration in m/s^2 or None. Raise
        OUT_OF_RANGE for unsupported payloads.
        """
        raise DriverError("this PMC does not take payloads")

    def weigh(self, xid, seconds=WEIGH_S):
        """The weight (kg) the xbot measures on itself, over the given seconds. It floats and stands still; no other
        call goes to the PMC meanwhile."""
        raise DriverError("this PMC does not weigh")

    def recover(self, xids):
        """Recover these xbots if the PMC switched them off after an accident; the ones it did."""
        return []

    def define_zone(self, zid, box, speed):
        """Define (or redefine) zone zid, the box (x0, y0, x1, y1), its xbots' speed scaled by speed."""
        raise DriverError("this PMC has no zones", ErrorID.ZONES_INVALID)

    def zone_status(self, zid):
        """(state, xids inside): the PMC's ZONESTATE name, e.g. ACTIVATED_UNFENCED, LOADING_FENCED."""
        raise DriverError("this PMC has no zones")

    def zone_control(self, zid, operation):
        """deactivate (fence it, the xbots inside off), activate (levitate them) or unfence."""
        raise DriverError("this PMC has no zones")

    def flyways(self):
        """{(column, row): (power W, CPU, amplifier, motor temperature deg C)}."""
        return {}
