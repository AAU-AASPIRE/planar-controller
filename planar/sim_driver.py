"""Provide a deterministic kinematic PMC substitute for controller tests."""

import math

from . import mapf
from .driver import HOVER_Z_M, LAND_S, PMC_Z_M, WEIGH_S, Z_RANGE_M, Z_SPEED_M_S, Driver, DriverError, Reading
from .layout import POSITION_TOLERANCE_M, hull, overlap, wrap_angle
from .statemachines import ErrorID

MAX_PAYLOAD_KG = 0.5  # an M3-06's, as the simulator takes it
TRAIL_S = 0.65  # a move into another's trail is stopped while that one has longer to go (the simulator's)

OVERLAP_TOLERANCE_M = 0.0005


def _travel_time(distance, speed, accel):
    """Estimate a rest-to-rest trapezoidal move duration in seconds."""
    return mapf.Motion(speed=speed, accel=accel).travel_time(distance)


def _fraction(t, total, distance, speed, accel):
    """How far along a trapezoidal move of this distance we are after t seconds (0..1)."""
    if t >= total or distance <= 0:
        return 1.0
    v_peak = min(speed, math.sqrt(distance * accel))
    t_acc = v_peak / accel
    d_acc = 0.5 * accel * t_acc * t_acc
    if t < t_acc:
        s = 0.5 * accel * t * t
    elif t < total - t_acc:
        s = d_acc + v_peak * (t - t_acc)
    else:
        r = total - t
        s = distance - 0.5 * accel * r * r
    return min(1.0, s / distance)


class SimXbot:
    """Mutable simulated pose, motion, fault, pause and payload state for one xbot."""
    def __init__(self, x, y, rz=0.0):
        """Initialize an idle xbot at an SI pose with no payload or fault."""
        self.x, self.y, self.rz = x, y, rz
        self.motion = None  # (kind, start, target, t0, total, distance, speed, accel)
        self.fault = None
        self.paused = False
        self.off = False    # switched off: in a zone switched off, or after an accident
        self.accident = False
        self.payload = (0.0, 0.0)
        self.carries = 0.0  # kg really on it, whatever the payload set
        self.z = HOVER_Z_M  # its height (m); landed: resting on the table
        self.landed = False


class SimDriver(Driver):
    """Simulate motion and equipment state with an explicit clock and overlap checks."""
    supports_blended_moves = True

    def move_blended(self, xid, path, speed, accel):
        """Simulate a rounded path with conservative speed limits; return its unscaled duration."""
        xb = self._ready(xid)
        if math.dist((xb.x, xb.y), path.start) > POSITION_TOLERANCE_M:
            raise DriverError('blended path does not start at the mover')
        boxes = path.boxes(self.layout, xb.rz)
        if any(not self.layout.footprint_of(b) <= self.layout.cells for b in boxes):
            raise DriverError('blended path leaves the table')
        # Kinematic approximation, not the PMC's exact profile. Limit the whole path's
        # speed for centripetal acceleration. The radius/leg constraints leave enough
        # straight distance to accelerate before and brake after the constant-speed arc.
        speed = min(speed, math.sqrt(accel*path.radius))
        expected = _travel_time(path.length, speed, accel)
        self.commands.append((self.now, xid, 'blend', path, speed, accel))
        if any(self._stops(other, box) for other in self.xbots.values() if other is not xb for box in boxes):
            xb.fault = 'XBOT_OBSTACLE_DETECTED'
            return expected
        f = min((z[1] for z in self.zones.values() if any(overlap(b, z[0]) for b in boxes)), default=1.0)
        total = _travel_time(path.length, speed*f, accel*f)
        xb.motion = ('blend', path.start, path, self.now, total, path.length, speed*f, accel*f)
        return expected

    def __init__(self, layout, xbots, turn_speed=3.0, turn_accel=10.0, junction_turns=False):
        """Build a simulated table with initial poses and empty command, collision and zone logs.
        ``junction_turns``: turns where four flyways meet allowed too (the PMC refuses them: off by default)."""
        self.layout = layout
        self.junction_turns = junction_turns
        self.xbots = {xid: SimXbot(*pose) for xid, pose in xbots.items()}
        self.turn_speed, self.turn_accel = turn_speed, turn_accel
        self.now = 0.0
        self.collisions = []
        self.commands = []
        self.turns = []  # (xid, how far it turned, rad, + counterclockwise)
        self.auto = None  # auto routing in progress: (xids, stages, poses, t0, speed)
        self.zones = {}   # zid: [box, speed, state]
        self.max_accel = lambda kg: 20.0  # m/s^2 with a payload of kg (the simulator's: always 20)
        self.flyway_status = {}
        self.master = True  # False: another program has taken mastership
        self.closed = False

    # --- Driver --------------------------------------------------------------------------

    def connect(self):
        """Check mastership, recover accident-disabled movers and return the layout."""
        if not self.master:
            raise DriverError("another program is the PMC's master", ErrorID.MASTERSHIP_LOST)
        self.recover(list(self.xbots))
        for xb in self.xbots.values():
            xb.paused = False
        self.closed = False
        return self.layout

    def read(self):
        """Return current readings without advancing time; reject lost mastership."""
        if not self.master:
            raise DriverError("another program has taken mastership of the PMC", ErrorID.MASTERSHIP_LOST)
        out = {}
        for xid, xb in self.xbots.items():
            if xb.off:
                state, detail = "off", "ACCIDENT (XBOT_DISABLED)" if xb.accident else "XBOT_DISABLED"
            elif xb.fault:
                state, detail = "fault", xb.fault
            elif xb.motion and not xb.paused:
                state, detail = "moving", ""
            else:
                state, detail = "idle", "XBOT_LANDED" if xb.landed else ""
            out[xid] = Reading(xb.x, xb.y, xb.rz, state, detail, xb.z, xb.landed)
        return out

    def move(self, xid, x, y, speed, accel):
        """Start a trapezoidal XY move, applying zone scaling and trail-obstacle checks."""
        xb = self._ready(xid)
        if not self.layout.on_table(x, y, xb.rz):
            raise DriverError(f"xbot {xid}: ({x}, {y}) is off the table")
        distance = math.hypot(x - xb.x, y - xb.y)
        self.commands.append((self.now, xid, "move", x, y, speed, accel))
        ahead = self.layout.ahead((xb.x, xb.y), (x, y))
        if any(self._stops(o, ahead) for o in self.xbots.values() if o is not xb):
            xb.fault = "XBOT_OBSTACLE_DETECTED"
            return _travel_time(distance, speed, accel)
        swept = hull(self.layout.square(xb.x, xb.y, xb.rz), self.layout.square(x, y, xb.rz))
        f = min((zone[1] for zone in self.zones.values() if overlap(swept, zone[0])), default=1.0)  # [box, speed, state]
        total = _travel_time(distance, speed * f, accel * f)
        xb.motion = ("move", (xb.x, xb.y), (x, y), self.now, total, distance, speed * f, accel * f)
        return _travel_time(distance, speed, accel)

    def _stops(self, other, ahead):
        """Whether a move into ahead is stopped for other's move in flight: it reaches into that one's
        trail, and that one has longer than TRAIL_S to go.
        """
        m = other.motion
        if m is None or m[0] not in ('move', 'blend') or m[4] - (self.now - m[3]) <= TRAIL_S:
            return False
        if m[0] == 'blend':
            return any(overlap(ahead, b) for b in m[2].boxes(self.layout, other.rz))
        return overlap(ahead, self.layout.trail(m[1], m[2]))

    def rotate(self, xid, rz):
        """Start a shortest-path rotation at a legal rotation spot; return its duration."""
        xb = self._ready(xid)
        at = self.layout.spot_at(xb.x, xb.y) if self.junction_turns else self.layout.flyway_at(xb.x, xb.y)
        if at is None:
            raise DriverError(f"xbot {xid}: WRONGXBOTPOSITION", ErrorID.ANGLE_NOT_ALLOWED)
        turn = wrap_angle(rz - xb.rz)  # the shortest way, as PmcDriver turns
        distance = abs(turn)
        total = _travel_time(distance, self.turn_speed, self.turn_accel)
        xb.motion = ("rotate", xb.rz, xb.rz + turn, self.now, total, distance, self.turn_speed, self.turn_accel)
        self.turns.append((xid, turn))
        self.commands.append((self.now, xid, "rotate", rz))
        return total

    def land(self, xid):
        """Set the xbot down where it stands: it reads as moving, then idle and landed (z 0)."""
        xb = self._ready(xid, flying=False)
        self.commands.append((self.now, xid, "land"))
        if xb.landed:
            return 0.0
        xb.motion = ("z", xb.z, 0.0, self.now, LAND_S, xb.z, None, None)
        return LAND_S

    def levitate(self, xid, z=None):
        """Lift the xbot off the table (LAND_S) and to height z, or change its height (at Z_SPEED_M_S)."""
        z = HOVER_Z_M if z is None else float(z)
        if not Z_RANGE_M[0] - 1e-9 <= z <= Z_RANGE_M[1] + 1e-9:
            raise DriverError(f"xbot {xid}: height {z * 1000:g} mm is out of its range "
                              f"({Z_RANGE_M[0] * 1000:g} to {Z_RANGE_M[1] * 1000:g} mm)", ErrorID.OUT_OF_RANGE)
        xb = self._ready(xid, flying=False)
        self.commands.append((self.now, xid, "levitate", z))
        total = (LAND_S if xb.landed else 0.0) + abs(z - (PMC_Z_M if xb.landed else xb.z)) / Z_SPEED_M_S
        xb.motion = ("z", xb.z, z, self.now, total, abs(z - xb.z), None, None)
        xb.landed = False  # off the table as soon as it lifts
        return total

    def stop(self, xid=0):
        """Clear motion for one xbot or all (xid=0), including shared auto routing."""
        for k, xb in self.xbots.items():
            if xid in (0, k):
                xb.motion = None
                if xb.fault == "XBOT_OBSTACLE_DETECTED":  # as the PMC: idle again
                    xb.fault = None
        if self.auto and (xid == 0 or xid in self.auto[0]):
            for k in self.auto[0]:
                self.xbots[k].motion = None
            self.auto = None

    def auto_drive(self, xids, targets, speed, accel):
        """Plan collision-ordered stages to assign xbots to target cells."""
        layout = self.layout
        starts = []
        for xid in xids:
            xb = self._ready(xid)
            cell = layout.cell_at(xb.x, xb.y, xb.rz)
            if cell is None:
                raise DriverError(f"xbot {xid} is not on a slot (this simulation routes slot to slot)")
            starts.append(cell)
        others = set()
        for k, xb in self.xbots.items():
            if k not in xids:
                others |= layout.footprint(xb.x, xb.y, xb.rz)
        cells = layout.cells - others
        goals = []
        free = set(starts)
        for x, y in targets:
            goal = layout.cell_at(x, y)
            if goal is None or goal not in cells:
                raise DriverError(f"target ({x}, {y}) is not a free slot")
            # any xbot to any target: the nearest one not given a target yet
            k = min((i for i, s in enumerate(starts) if s in free),
                    key=lambda i: abs(starts[i][0] - goal[0]) + abs(starts[i][1] - goal[1]))
            free.discard(starts[k])
            goals.append((k, goal))
        order = [k for k, _ in goals]
        inst = mapf.Instance(cells, layout.adjacency, [starts[k] for k in order], [g for _, g in goals])
        result = mapf.plan(inst, timeout=2.0)
        if not result.complete:
            raise DriverError("auto routing found no way")
        # Each step slot by slot, and in it an xbot moving into a slot another leaves only after
        # that one has left it (else their corners would meet when one turns off).
        stages, poses = [], [list(result.configs[0])]
        for a, b in zip(result.configs, result.configs[1:]):
            leaver = {a[i]: i for i in range(len(a)) if a[i] != b[i]}
            depth = {}

            def level(i):
                """Compute how many predecessor moves must finish before this xbot can move."""
                if i not in depth:
                    j = leaver.get(b[i])
                    depth[i] = 0 if j is None else level(j) + 1
                return depth[i]

            moving = [i for i in range(len(a)) if a[i] != b[i]]
            for lv in range(max(level(i) for i in moving) + 1):
                stage = [i for i in moving if depth[i] == lv]
                stages.append(stage)
                nxt = list(poses[-1])
                for i in stage:
                    nxt[i] = b[i]
                poses.append(nxt)
        self.auto = ([xids[k] for k in order], stages, poses, self.now, speed)
        for xid in xids:
            self.xbots[xid].motion = ("auto",)
        self.commands.append((self.now, 0, "auto", tuple(xids), tuple(targets), speed, accel))

    def close(self):
        """Mark the simulated connection as closed."""
        self.closed = True

    def pause(self, xid):
        """Freeze an xbot's motion and record the pause command."""
        self._xbot(xid).paused = True
        self.commands.append((self.now, xid, "pause"))

    def resume(self, xid):
        """Resume an xbot's motion and record the command."""
        self._xbot(xid).paused = False
        self.commands.append((self.now, xid, "resume"))

    def payload(self, xid):
        """Return simulated payload kg, centre-of-gravity height m and acceleration limit."""
        xb = self._xbot(xid)
        return (*xb.payload, self.max_accel(xb.payload[0]))

    def set_payload(self, xid, kg, cg_height):
        """Validate and store the payload, then return its simulated acceleration limit."""
        if kg > MAX_PAYLOAD_KG:
            raise DriverError("write_xbot_payload_settings command failed with code INVALIDPARAMS", ErrorID.OUT_OF_RANGE)
        xb = self._xbot(xid)
        xb.payload = (kg, cg_height)
        return self.max_accel(kg)

    def weigh(self, xid, seconds=WEIGH_S):
        """The weight (kg) really on the xbot, which floats at rest."""
        return self._ready(xid).carries

    def accident(self, xid):
        """The xbot hit something: it stops and the PMC switches it off."""
        xb = self.xbots[xid]
        xb.motion, xb.off, xb.accident = None, True, True

    def recover(self, xids):
        """Re-enable accident-disabled xbots and return their IDs."""
        out = []
        for xid in xids:
            xb = self.xbots.get(xid)
            if xb is not None and xb.accident:
                xb.off = xb.accident = False
                out.append(xid)
        return out

    def define_zone(self, zid, box, speed):
        """Store a zone rectangle, speed factor and initial activation state."""
        state = self.zones.get(zid, [None, None, "ACTIVATED_UNFENCED"])[2]
        self.zones[zid] = [tuple(box), speed, state]

    def _inside(self, box):
        """Return xbot IDs whose footprints overlap the zone box."""
        return [xid for xid, xb in self.xbots.items()
                if overlap(self.layout.square(xb.x, xb.y, xb.rz), box)]

    def zone_status(self, zid):
        """Return a zone's state and the IDs of its current occupants."""
        box, _, state = self.zones[zid]
        return state, self._inside(box)

    def zone_control(self, zid, operation):
        """Simulate zone fencing, deactivation and levitation."""
        zone = self.zones[zid]
        box = zone[0]
        if operation == "deactivate":
            zone[2] = "LOADING_FENCED"
            for xid in self._inside(box):
                self.xbots[xid].off = True
        elif operation == "activate":
            zone[2] = "ACTIVATED_FENCED"
            for xid in self._inside(box):
                if not self.xbots[xid].accident:
                    self.xbots[xid].off = False
        elif operation == "unfence":
            if zone[2] != "ACTIVATED_FENCED":
                raise DriverError(f"zone {zid} is {zone[2]}")
            zone[2] = "ACTIVATED_UNFENCED"

    def flyways(self):
        """Return configured simulated flyway telemetry."""
        return dict(self.flyway_status)

    # --- simulation ----------------------------------------------------------------------

    def put(self, xid, x, y, rz=0.0):
        """Put an xbot on the table (by hand, in a zone switched off); it is off until the zone is on."""
        xb = self.xbots[xid] = SimXbot(x, y, rz)
        xb.off = True

    def take(self, xid):
        """Take an xbot off the table."""
        del self.xbots[xid]

    def _xbot(self, xid):
        """Return the simulated xbot or raise DriverError if it is missing."""
        xb = self.xbots.get(xid)
        if xb is None:
            raise DriverError(f"xbot {xid} not detected")
        return xb

    def _ready(self, xid, flying=True):
        """Require a detected, enabled, fault-free xbot with no active motion (flying: and not landed, for a
        move in X, Y or Rz: the PMC's WRONGXBOTSTATE)."""
        xb = self._xbot(xid)
        if flying and xb.landed:
            raise DriverError(f"xbot {xid} is landed: levitate it first", ErrorID.XBOT_LANDED)
        if xb.off:
            raise DriverError(f"xbot {xid} is switched off")
        if xb.fault:
            raise DriverError(f"xbot {xid}: {xb.fault}")
        if xb.motion:
            raise DriverError(f"xbot {xid} is still moving")
        return xb

    def advance(self, now):
        """Advance poses to the supplied time, preserving pauses and checking overlaps."""
        dt, self.now = now - self.now, now
        if self.auto:
            self._advance_auto(now)
        for xb in self.xbots.values():
            if not xb.motion or xb.motion[0] == "auto":
                continue
            kind, start, target, t0, total, distance, speed, accel = xb.motion
            if xb.paused:  # the time paused does not count
                xb.motion = (kind, start, target, t0 + dt, total, distance, speed, accel)
                continue
            if kind == "z":  # landing, levitating or a height change: at an even pace
                f = 1.0 if total <= 0 else min(1.0, (now - t0) / total)
                xb.z = start + (target - start) * f
                if f >= 1.0:
                    xb.z, xb.landed, xb.motion = target, target == 0.0, None
                continue
            f = _fraction(now - t0, total, distance, speed, accel)
            if kind == 'blend':
                xb.x, xb.y = target.point(f*distance)
            elif kind == "move":
                xb.x = start[0] + (target[0] - start[0]) * f
                xb.y = start[1] + (target[1] - start[1]) * f
            else:
                xb.rz = start + (target - start) * f
            if f >= 1.0:
                if kind == "rotate":
                    xb.rz = wrap_angle(xb.rz)
                xb.motion = None
        self._check_overlaps()

    def _advance_auto(self, now):
        """Advance staged auto-routing motion and clear it when complete."""
        xids, stages, poses, t0, speed = self.auto
        steps = (now - t0) * speed / self.layout.pitch  # a stage takes one slot's pitch at speed
        k = min(int(steps), len(stages))
        f = steps - k if k < len(stages) else 0.0
        for i, xid in enumerate(xids):
            a = self.layout.center(poses[k][i])
            b = self.layout.center(poses[min(k + 1, len(stages))][i])
            xb = self.xbots[xid]
            xb.x, xb.y = a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
        if k == len(stages):
            for xid in xids:
                self.xbots[xid].motion = None
            self.auto = None

    def _half(self, xb):
        """Return the xbot's bounding half-width, including its rotation sweep."""
        if xb.motion and xb.motion[0] == "rotate":
            return self.layout.xbot_size / math.sqrt(2)  # the circle it sweeps
        return self.layout.xbot_size / 2 * (abs(math.cos(xb.rz)) + abs(math.sin(xb.rz)))

    def _check_overlaps(self):
        """Record intersecting xbot footprints at the current simulation time."""
        items = list(self.xbots.items())
        for a in range(len(items)):
            for b in range(a + 1, len(items)):
                (ia, xa), (ib, xbb) = items[a], items[b]
                reach = self._half(xa) + self._half(xbb) - OVERLAP_TOLERANCE_M
                if abs(xa.x - xbb.x) < reach and abs(xa.y - xbb.y) < reach:
                    self.collisions.append((self.now, ia, ib, (xa.x, xa.y), (xbb.x, xbb.y)))

    def at(self, xid, x, y, rz=None):
        """Whether the xbot is within the position and optional orientation tolerances."""
        xb = self.xbots[xid]
        ok = abs(xb.x - x) < POSITION_TOLERANCE_M and abs(xb.y - y) < POSITION_TOLERANCE_M
        return ok and (rz is None or abs(wrap_angle(xb.rz - rz)) < 0.01)
