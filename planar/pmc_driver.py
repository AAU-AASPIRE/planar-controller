"""Drive a physical or simulated PMC through the serialized pmclib .NET session."""

import logging
import math
import os
import tempfile
import threading
import time
from contextlib import contextmanager

from pmclib import pmc_types as pm
from pmclib import system_commands as sys_cmd
from pmclib import xbot_commands as xbot_cmd

if not hasattr(pm, "XBOTSTATE"):  # older pmclibs name their enums otherwise (XbotState)
    try:
        from importlib.metadata import version
        _have = f"pmclib {version('pmclib')}"
    except Exception:
        _have = "this pmclib"
    raise ImportError(f"{_have} is not the one the controller is written for: "
                      "pip install dependencies/pmclib-117.9.1-py3-none-any.whl")

from .driver import (HOVER_Z_M, LAND_S, WEIGH_S, Z_RANGE_M, Z_SPEED_M_S, Z_TOLERANCE_M, Driver, DriverError,
                     Reading)
from .layout import parse_pmc_config, pmc_flyway_ids, wrap_angle
from .statemachines import ErrorID

log = logging.getLogger(__name__)

LEVITATE_WAIT_S = 3.0     # how long levitate() waits for a landed xbot to fly before the height move
RISE_AGAIN_S = 1.0        # an xbot the PMC lifted that is not at the hover height by then is sent there again
MASTERSHIP_CHECK_S = 1.0  # how often read() asks the PMC whether this is still its master
ACCIDENT_CHECK_S = 1.0    # how often, while an xbot reads as off or in fault, whether it had an accident
_ZONE_OPERATIONS = {
    "deactivate": lambda zid: sys_cmd.zone_control(zid, pm.ZONEOPERATION.DEACTIVATE_ZONE),
    "activate": lambda zid: sys_cmd.zone_control(zid, pm.ZONEOPERATION.ACTIVATE_ZONE),
    "unfence": lambda zid: sys_cmd.zone_fence_control(zid, pm.FENCEOPERATION.REMOVE_FENCE),
}

_IDLE = {pm.XBOTSTATE.XBOT_IDLE}
# XBOT_RESERVED1: driven by the PMC's auto routing
_MOVING = {pm.XBOTSTATE.XBOT_MOTION, pm.XBOTSTATE.XBOT_WAIT, pm.XBOTSTATE.XBOT_STOPPING,
           pm.XBOTSTATE.XBOT_HOLDPOSITION, pm.XBOTSTATE.XBOT_RESERVED1}
_FAULT = {pm.XBOTSTATE.XBOT_ERROR, pm.XBOTSTATE.XBOT_OBSTACLE_DETECTED, pm.XBOTSTATE.XBOT_STOPPED}
# Landed: at rest on the table, healthy (idle, landed), not switched off.
_LANDED = {pm.XBOTSTATE.XBOT_LANDED}
_READY_PMC = {pm.PMCSTATUS.PMC_FULLCTRL, pm.PMCSTATUS.PMC_INTELLIGENTCTRL}
# The PMC's return codes (PMCRTN) of a refused command, as the controller's: the rest stay PMC_ERROR.
# WRONGXBOTPOSITION on a turn: the PMC turns an xbot only on a flyway's centre (to within a millimetre:
# probed on the simulator, 2 Dec 2026; not where four flyways meet).
_RTN_CODES = {
    "INVALIDPARAMS": ErrorID.OUT_OF_RANGE,
    "WRONGXBOTPOSITION": ErrorID.ANGLE_NOT_ALLOWED,
    "WRONGXBOTSTATE": ErrorID.XBOT_FAULT,
    "NOMASTERSHIP": ErrorID.MASTERSHIP_LOST,
    "NO_ROUTING_SOLUTION": ErrorID.BLOCKED,
    "WRONG_ZONE_STATE": ErrorID.ZONE_CLOSED,
    "NONETWORK": ErrorID.PMC_NOT_CONNECTED,
}


def squared(rz, within=math.radians(1.0)):
    """The quarter turn (rad, not wrapped) that ``rz`` is at, or ``rz`` itself if it is further from one than ``within``."""
    quarter = round(rz / (math.pi / 2)) * (math.pi / 2)
    return quarter if abs(rz - quarter) <= within else rz


class PmcDriver(Driver):
    """Implement the driver contract using pmclib, with one lock around the shared session."""
    supports_blended_moves = True

    def move_blended(self, xid, path, speed, accel):
        """Preload a line/arc/line batch while blocked, then release it ending at rest."""
        with self._pmc():
            xid = int(xid)
            info = next((i for i in self._all() if int(i.xbot_id) == xid), None)
            if (info is None or info.xbot_state != pm.XBOTSTATE.XBOT_IDLE
                    or math.dist((float(info.x_pos), float(info.y_pos)), path.start) > 0.0005):
                raise DriverError('blended move must start idle at its planned start')
            speed = float(speed)
            arc_speed = min(speed, math.sqrt(float(accel)*path.radius))
            accel = float(accel)
            entry, exit_ = path.tangents
            u, v = path.directions
            direction = (pm.ARCDIRECTION.COUNTERCLOCKWISE if u[0]*v[1]-u[1]*v[0] > 0
                         else pm.ARCDIRECTION.CLOCKWISE)

            def line(target, end_speed):
                """Queue one absolute straight segment with the requested ending speed."""
                return float(xbot_cmd.linear_motion_si(
                    self._next_label(), xid, pm.POSITIONMODE.ABSOLUTE, pm.LINEARPATHTYPE.DIRECT,
                    float(target[0]), float(target[1]), end_speed, speed, accel, 0.0))

            try:
                status = xbot_cmd.motion_buffer_control(xid, pm.MOTIONBUFFEROPTIONS.BLOCKBUFFER)
                if not status.is_buffer_blocked or status.buffered_motion_count:
                    raise DriverError('blended move requires an empty, blocked motion buffer')
                expected = line(entry, arc_speed)
                expected += float(xbot_cmd.arc_motion_meters_radians(
                    self._next_label(), xid, pm.ARCMODE.TARGETRADIUS, pm.ARCTYPE.MINORARC,
                    direction, pm.POSITIONMODE.ABSOLUTE, float(exit_[0]), float(exit_[1]),
                    arc_speed, arc_speed, accel, float(path.radius), 0.0))
                expected += line(path.end, 0.0)
                xbot_cmd.motion_buffer_control(xid, pm.MOTIONBUFFEROPTIONS.RELEASEBUFFER)
                return expected
            except BaseException:
                # Never release an incomplete nonzero-ending-speed batch. Stop clears
                # queued commands too. If it fails, keep the buffer blocked for recovery.
                try:
                    xbot_cmd.stop_motion(xid)
                    xbot_cmd.motion_buffer_control(xid, pm.MOTIONBUFFEROPTIONS.CLEARBUFFER)
                    xbot_cmd.motion_buffer_control(xid, pm.MOTIONBUFFEROPTIONS.RELEASEBUFFER)
                except Exception:
                    log.exception('xbot %d: failed to clean up blended motion buffer', xid)
                raise

    def __init__(self, ip=None, *, turn_speed=3.0, turn_accel=10.0, jerk=None, activate_timeout_s=30.0,
                 config_path=None):
        """Configure the connection, rotation limits, jerk and activation timeout without connecting."""
        self.ip = ip
        self.turn_speed, self.turn_accel = turn_speed, turn_accel
        self.jerk = jerk  # m/s^3, the PMC's X limit (for X and Y), set on every xbot at connect; None: the PMC's
        self.activate_timeout_s = activate_timeout_s
        self.config_path = config_path or os.path.join(tempfile.gettempdir(), "pmc_config.xml")
        self._lock = threading.RLock()
        self._label = 0
        self._connected = False
        self._master_checked = 0.0
        self._accidents, self._accidents_checked = set(), 0.0
        self._flyway_ids = {}  # (column, row): the PMC's flyway id
        self._zone_ids = set()
        self._rising = {}  # xbots the PMC itself lifts (to 1 mm only), to go to the hover height: xid -> when to send it

    @contextmanager
    def _pmc(self, code=ErrorID.PMC_ERROR):
        """Serialize pmclib calls and convert exceptions to DriverError, the PMC's return code (PMCRTN) as
        the controller's where there is one (``_RTN_CODES``).
        """
        with self._lock:
            try:
                yield
            except DriverError:
                raise
            except Exception as e:
                if code == ErrorID.PMC_ERROR:
                    code = next((c for name, c in _RTN_CODES.items() if name in str(e)), code)
                raise DriverError(str(e), code) from e

    def _next_label(self):
        """Allocate a nonzero 16-bit command label, wrapping after 65535."""
        self._label = self._label % 65535 + 1
        return self._label

    def connect(self):
        """Acquire mastership, initialize xbots and motion settings, and return the PMC layout."""
        with self._pmc():
            self._ensure_connected()
            try:
                sys_cmd.gain_mastership()
            except Exception as e:
                raise DriverError(f"could not take mastership of the PMC ({e}); is PMT or another controller "
                                  f"its master?", ErrorID.MASTERSHIP_LOST) from e
            if not sys_cmd.is_master():
                raise DriverError("could not take mastership of the PMC: is PMT or another controller its master?",
                                  ErrorID.MASTERSHIP_LOST)
            self._master_checked = time.monotonic()
            if sys_cmd.get_pmc_status() not in _READY_PMC:
                xbot_cmd.activate_xbots()
            deadline = time.monotonic() + self.activate_timeout_s
            while sys_cmd.get_pmc_status() not in _READY_PMC:
                if time.monotonic() > deadline:
                    raise DriverError(f"PMC not ready after {self.activate_timeout_s:.0f} s "
                                      f"({sys_cmd.get_pmc_status().name})")
                time.sleep(0.2)
            recovered = self.recover(self._ids())
            if recovered:
                log.info("xbots %s recovered after an accident", recovered)
            self._wait_levitated(deadline)
            for xid in self._ids():
                try:  # paused by a Hold of a controller that stopped since: the motions sent would wait
                    xbot_cmd.motion_interrupt_command(int(xid), pm.MOTIONINTERRUPTOPTIONS.RESUME)
                except Exception as e:
                    log.debug("xbot %d: resume: %s", xid, e)
                if self.jerk:
                    xbot_cmd.set_jerk_limit(int(xid), pm.JERKLIMAXIS.X, float(self.jerk))
            self._rising = dict.fromkeys(map(int, self._ids()), 0.0)
            self._wait_risen()
            sys_cmd.save_pmc_config_xml_file(self.config_path)
            self._flyway_ids = pmc_flyway_ids(self.config_path)
            return parse_pmc_config(self.config_path)

    def close(self):
        """Disconnect the shared session; explicit cleanup avoids stale simulator connections and runaway
        trace logs.
        """
        with self._pmc():
            if not self._connected:
                return
            self._connected = False
            sys_cmd.disconnect_from_pmc()
        log.info("disconnected from the PMC")

    def _ensure_connected(self):
        """Reuse a live session or connect to the configured PMC; raise if unavailable."""
        if self._connected and sys_cmd.check_tcp_connection():
            return
        ok = sys_cmd.connect_to_specific_pmc(self.ip) if self.ip else sys_cmd.auto_search_and_connect_to_pmc()
        if not ok:
            self._connected = False
            raise DriverError(f"no PMC at {self.ip or '(auto search)'}", ErrorID.PMC_NOT_CONNECTED)
        self._connected = True

    def _wait_levitated(self, deadline):
        """Request levitation outside closed zones until ready or the activation deadline passes."""
        ids = self._ids()
        for zid in self._zone_ids:  # not the ones in a zone switched off: they stay off
            status = sys_cmd.get_zone_status(zid)
            if status.zone_state != pm.ZONESTATE.ACTIVATED_UNFENCED:
                inside = set(status.xbot_ids[:status.xbot_count])
                ids = [x for x in ids if x not in inside]
        while True:
            states = {i.xbot_id: i.xbot_state for i in self._all()}
            waiting = [x for x in ids if states.get(x) not in _IDLE | _MOVING | _FAULT]
            if not waiting:
                return
            if time.monotonic() > deadline:
                log.warning("xbots %s not levitated: %s", waiting, {x: states.get(x) for x in waiting})
                return
            xbot_cmd.levitation_command(0, pm.LEVITATEOPTIONS.LEVITATE)
            time.sleep(0.5)

    def _rise(self, infos, now):
        """Send the xbots the PMC has lifted itself (at connect, after an accident, in a zone switched on) to the
        hover height once they are at rest. The ids of those not there yet: they read as moving."""
        below = set()
        for i in infos:
            xid = int(i.xbot_id)
            if xid not in self._rising or i.xbot_state not in _IDLE:
                continue                                # off, in fault or moving: as it reads, until it is at rest
            if abs(float(getattr(i, "z_pos", HOVER_Z_M)) - HOVER_Z_M) <= Z_TOLERANCE_M:
                del self._rising[xid]
                continue
            below.add(xid)
            if now >= self._rising[xid]:
                self._rising[xid] = now + RISE_AGAIN_S
                try:
                    self.levitate(xid, rising=True)
                except DriverError as e:
                    log.warning("xbot %d: to the hover height: %s", xid, e)
        return below

    def _wait_risen(self):
        """Until the xbots at rest are at the hover height, up to LEVITATE_WAIT_S; one that is not reads as moving."""
        deadline = time.monotonic() + LEVITATE_WAIT_S
        while True:
            below = self._rise(self._all(), time.monotonic())
            moving = {int(i.xbot_id) for i in self._all() if i.xbot_state in _MOVING} & set(self._rising)
            if not below and not moving:
                return
            if time.monotonic() > deadline:
                log.warning("xbots %s are not at the hover height", sorted(below | moving))
                return
            time.sleep(0.05)

    def _ids(self):
        """Return currently detected xbot IDs."""
        rtn = xbot_cmd.get_xbot_ids()
        return list(rtn.xbot_ids_array)[:rtn.xbot_count]

    def _all(self):
        """Read the complete xbot feedback array from the shared session."""
        return xbot_cmd.get_all_xbot_info(pm.ALLXBOTSFEEDBACKOPTION(0))

    def detect(self):
        """The xbot ids the PMC knows, without activating anything."""
        with self._pmc():
            self._ensure_connected()
            return self._ids()

    def read(self):
        """Return normalized xbot readings, checking mastership and annotating accident states."""
        with self._pmc(ErrorID.PMC_NOT_CONNECTED):
            infos = self._all()
            now = time.monotonic()
            if now - self._master_checked >= MASTERSHIP_CHECK_S:
                self._master_checked = now
                if not sys_cmd.is_master():
                    raise DriverError("another program has taken mastership of the PMC (PMT, or another "
                                      "controller); Reset the table to take it back", ErrorID.MASTERSHIP_LOST)
            troubled = [i for i in infos if i.xbot_state not in _IDLE | _MOVING | _LANDED]
            if not troubled:
                self._accidents = set()
            elif now - self._accidents_checked >= ACCIDENT_CHECK_S:
                self._accidents_checked = now
                rtn = xbot_cmd.get_all_accident_xbots()
                self._accidents = set(rtn.xbot_ids_array[:rtn.xbot_count])
            below = self._rise(infos, now) if self._rising else ()
        out = {}
        for i in infos:
            state = i.xbot_state
            if state in _IDLE or state in _LANDED:
                kind = "moving" if int(i.xbot_id) in below else "idle"
            elif state in _MOVING:
                kind = "moving"
            elif state in _FAULT:
                kind = "fault"
            else:
                kind = "off"
            detail = state.name if int(i.xbot_id) not in self._accidents else f"ACCIDENT ({state.name})"
            # The PMC's angle is not wrapped: turned round twice clockwise, it reads -720 deg.
            out[int(i.xbot_id)] = Reading(float(i.x_pos), float(i.y_pos), wrap_angle(float(i.rz_pos)), kind, detail,
                                          float(getattr(i, "z_pos", HOVER_Z_M)), state in _LANDED)
        return out

    def land(self, xid):
        """Set the xbot down where it stands (levitation_command LAND, about 400 ms)."""
        with self._pmc():
            self._rising.pop(int(xid), None)
            xbot_cmd.levitation_command(int(xid), pm.LEVITATEOPTIONS.LAND, pm.LEVITATIONSPEED.APPROX_400MS)
        return LAND_S

    def levitate(self, xid, z=None, rising=False):
        """Lift the xbot (levitation_command LEVITATE, about 400 ms, when it is landed: waited for, up to
        LEVITATE_WAIT_S), then to height z with a short-axes move (its Rx, Ry 0 and its Rz kept: exactly the quarter
        turn it is at, as it still swings by tenths of a degree when it has just lifted). ``rising``: the driver's own
        (``_rise``); any other ends that."""
        z = HOVER_Z_M if z is None else float(z)
        if not Z_RANGE_M[0] - 1e-9 <= z <= Z_RANGE_M[1] + 1e-9:
            raise DriverError(f"xbot {xid}: height {z * 1000:g} mm is out of its range "
                              f"({Z_RANGE_M[0] * 1000:g} to {Z_RANGE_M[1] * 1000:g} mm)", ErrorID.OUT_OF_RANGE)
        with self._pmc():
            if not rising:
                self._rising.pop(int(xid), None)
            info = next(i for i in self._all() if int(i.xbot_id) == int(xid))
            total = 0.0
            if info.xbot_state in _LANDED:
                xbot_cmd.levitation_command(int(xid), pm.LEVITATEOPTIONS.LEVITATE, pm.LEVITATIONSPEED.APPROX_400MS)
                deadline = time.monotonic() + LEVITATE_WAIT_S
                while True:
                    info = next(i for i in self._all() if int(i.xbot_id) == int(xid))
                    if info.xbot_state in _IDLE:
                        break
                    if time.monotonic() > deadline:
                        raise DriverError(f"xbot {xid} did not levitate ({info.xbot_state.name})", ErrorID.XBOT_FAULT)
                    time.sleep(0.05)
                total = LAND_S
            now = float(getattr(info, "z_pos", HOVER_Z_M))
            if abs(z - now) > 1e-5:
                xbot_cmd.short_axes_motion_si(
                    self._next_label(), int(xid), pm.POSITIONMODE.ABSOLUTE, z, 0.0, 0.0, squared(float(info.rz_pos)),
                    Z_SPEED_M_S, 1.0, 1.0, 1.0, pm.SHORTAXESCENTERMODE.XBOT_CENTER, 0.0, 0.0)
                total += abs(z - now) / Z_SPEED_M_S
            return total

    def move(self, xid, x, y, speed, accel):
        """Send an absolute straight XY move ending at rest; return its expected duration."""
        with self._pmc():
            return float(xbot_cmd.linear_motion_si(
                self._next_label(), int(xid), pm.POSITIONMODE.ABSOLUTE, pm.LINEARPATHTYPE.DIRECT,
                float(x), float(y), 0.0, float(speed), float(accel), 0.0))

    def rotate(self, xid, rz):
        """Turn the shorter way to exactly rz. The PMC's angles are not wrapped: its own angle nearest to that. (Turned
        by a difference, a shuttle that still swung when it was read stayed crooked, and could not pass another.)"""
        with self._pmc():
            now = next(float(i.rz_pos) for i in self._all() if int(i.xbot_id) == int(xid))
            return float(xbot_cmd.rotary_motion_p2p(
                self._next_label(), int(xid), pm.ROTATIONMODE.NO_ANGLE_WRAP, now + wrap_angle(float(rz) - now),
                float(self.turn_speed), float(self.turn_accel), pm.POSITIONMODE.ABSOLUTE))

    def stop(self, xid=0):
        """Stop one xbot, or all for xid=0, and clear its queued motion commands."""
        with self._pmc():
            xbot_cmd.stop_motion(int(xid))

    def auto_drive(self, xids, targets, speed, accel):
        """The PMC's auto routing, unlabelled: each xbot to one of the targets, whichever."""
        with self._pmc():
            xbot_cmd.auto_driving_motion_si_with_speed(
                xbot_count=len(xids), mode=pm.ASYNCOPTIONS.MOVEALL_UNLABELED,
                max_speed=float(speed), max_accel=float(accel),
                xbot_ids=[int(x) for x in xids],
                targets_x_meters=[float(t[0]) for t in targets],
                targets_y_meters=[float(t[1]) for t in targets])

    def pause(self, xid):
        """Pause an xbot's active motion without discarding it."""
        with self._pmc():
            xbot_cmd.motion_interrupt_command(int(xid), pm.MOTIONINTERRUPTOPTIONS.PAUSE)

    def resume(self, xid):
        """Resume the xbot's paused motion."""
        with self._pmc():
            xbot_cmd.motion_interrupt_command(int(xid), pm.MOTIONINTERRUPTOPTIONS.RESUME)

    def payload(self, xid):
        """Return payload kg, centre-of-gravity height m and maximum acceleration in m/s^2."""
        with self._pmc():
            settings = xbot_cmd.read_xbot_payload_settings(int(xid))
            max_accel = self._read_max_accel(xid)
        return float(settings.payloadkg), float(settings.payload_cg_heightm), max_accel

    def _read_max_accel(self, xid):
        """Read the mover's allowed acceleration using pmclib's integer property ID."""
        prop = pm.MOVERPROPERTY.MAXACCELERATION_7
        rtn = xbot_cmd.get_mover_properties(int(xid), int(prop))  # an int: pmclib takes none of its IntEnums
        values = [p.property_value for p in rtn.mover_properties[:rtn.valid_properties_count]
                  if p.property_id == prop]
        return float(values[0]) if values and values[0] > 0 else None

    def set_payload(self, xid, kg, cg_height):
        """Set payload kg and centre-of-gravity height m, preserve dimensions and return the acceleration
        limit.
        """
        with self._pmc():
            now = xbot_cmd.read_xbot_payload_settings(int(xid))
            xbot_cmd.write_xbot_payload_settings(int(xid), pm.XBotPayloadSettings(
                float(kg), float(cg_height), float(now.payload_dimension_xm), float(now.payload_dimension_ym)))
            return self._read_max_accel(xid)

    def weigh(self, xid, seconds=WEIGH_S):
        """The weight (kg) the xbot measures, refused unless it floats at rest. The time is always sent: without it
        payload_weighing_kg is the PMC's old weighing, repeatable to about 1 g instead of 0.2 g."""
        with self._pmc():
            info = next((i for i in self._all() if int(i.xbot_id) == int(xid)), None)
            if info is None or info.xbot_state not in _IDLE:
                raise DriverError(f"xbot {xid} weighs only while it floats at rest "
                                  f"({info.xbot_state.name if info else 'not there'})", ErrorID.XBOT_FAULT)
            return float(xbot_cmd.payload_weighing_kg(int(xid), float(seconds)))

    def recover(self, xids):
        """Recover requested accident-disabled xbots and return the IDs recovered."""
        with self._pmc():
            rtn = xbot_cmd.get_all_accident_xbots()
            accidents = set(rtn.xbot_ids_array[:rtn.xbot_count]) & {int(x) for x in xids}
            for xid in sorted(accidents):
                xbot_cmd.recover_accident_xbot(xid, pm.RECOVERXBOTMODE.STOP, pm.RECOVERXBOTOPTIONS.DEFAULT)
                self._rising[int(xid)] = 0.0
            self._accidents -= accidents
            return sorted(accidents)

    def define_zone(self, zid, box, speed):
        """Define a zone rectangle and apply its speed and acceleration scaling."""
        with self._pmc(ErrorID.ZONES_INVALID):
            sys_cmd.define_zone(int(zid), *(float(v) for v in box))
            sys_cmd.override_zone(int(zid), float(speed), float(speed))
            self._zone_ids.add(int(zid))

    def zone_status(self, zid):
        """Return the zone's state name and contained xbot IDs."""
        with self._pmc():
            status = sys_cmd.get_zone_status(int(zid))
        return status.zone_state.name, [int(x) for x in status.xbot_ids[:status.xbot_count]]

    def zone_control(self, zid, operation):
        """Apply the named zone operation through the PMC command mapping."""
        with self._pmc():
            _ZONE_OPERATIONS[operation](int(zid))
            if operation == "activate":                  # the PMC lifts the xbots inside
                status = sys_cmd.get_zone_status(int(zid))
                self._rising.update(dict.fromkeys(map(int, status.xbot_ids[:status.xbot_count]), 0.0))

    def flyways(self):
        """Read each flyway's power and temperatures, locking one vendor call at a time."""
        out = {}
        for flyway, fid in sorted(self._flyway_ids.items()):
            with self._pmc():  # one at a time, so the moves go on between them
                s = sys_cmd.get_flyway_physical_status(fid)
            out[flyway] = (float(s.power_consumption_w), float(s.cpu_temp_c), float(s.amplifier_temp_c),
                           float(s.motor_temp_c))
        return out
