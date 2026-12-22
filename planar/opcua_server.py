"""
The OPC UA interface, laid out like a generated module's (work.md, "A generated module"):

  /Objects/<Module>/Occupation      Occupy(Session), Release(Session); Occupied, OccupiedBy
  /Objects/<Module>/Module          Reset, Start, Stop, Abort, Clear (Session), ChangeMode (Session,
                                    Mode: 1 Production, 2 Maintenance); State, UnitMode, ErrorID
  /Objects/<Module>/Skills/<Skill>  Start(Session, <parameters>), Stop, Abort, Reset (Session);
                                    State, ErrorID, Parameters/<p>, Results/<r>
  /Objects/<Module>/Equipment/<Item>  the table's PMC: Connected and the layout (Columns, Rows,
                                    FlywaySize, Holes); a shuttle's Xbot: X, Y, Rz, XbotState

Every method answers [Accepted, ErrorID] at once. A MoveToPosition that was accepted finishes
when the xbot has arrived: its State turns Succeeded (3), or Failed (4) with an ErrorID. With
answer_when_done, a skill's Start that was accepted answers when its run has ended instead, as a
generated module's does (the lab's synchronous skill call: the DMP calls an action and takes its
answer): Accepted, and the run's ErrorID (0 when it succeeded).

Method calls run the controller's code in a worker thread, so a plan being made never holds up
the server, and a client's calls run beside each other: a move that waits holds up no other call.
Variables are refreshed from the controller every 50 ms and written when they change, and once more
before a method answers: a client that reads State after Start sees Running, never the Succeeded of
the run before.
"""

import asyncio
import logging
import math
import time

from asyncua import Server, ua
from asyncua.server.uaprocessor import UaProcessor
from asyncua.ua.ua_binary import nodeid_from_binary

from .statemachines import ErrorID, SkillState

log = logging.getLogger(__name__)

NAMESPACE = "urn:aau:smartproductionlab:planar"
_CALL = ua.ObjectIds.CallRequest_Encoding_DefaultBinary


def _calls_beside_each_other():
    """
    asyncua answers a connection's requests one after the other, so a method that takes long holds up
    every other request of that client. With answer_when_done a move answers when it has arrived, and
    one that waits for another shuttle to leave would hold up the very call that sends that one away
    (the DMP calls all shuttles over one session). So each method call runs in a task of its own; an
    answer carries its request's id, their order does not matter (OPC UA Part 4: a server may answer
    out of order).
    """
    if getattr(UaProcessor, "_calls_beside", False):
        return
    in_turn = UaProcessor.process_message

    async def process_message(self, seqhdr, body):
        if nodeid_from_binary(body.copy()).Identifier != _CALL:
            return await in_turn(self, seqhdr, body)
        running = self.__dict__.setdefault("_calls", set())
        task = asyncio.create_task(in_turn(self, seqhdr, body))
        running.add(task)
        task.add_done_callback(running.discard)
        return True

    UaProcessor.process_message = process_message
    UaProcessor._calls_beside = True


def _argument(name, type_id, description=""):
    a = ua.Argument()
    a.Name = name
    a.DataType = ua.NodeId(type_id)
    a.ValueRank = -1
    a.ArrayDimensions = []
    a.Description = ua.LocalizedText(description)
    return a


SESSION = _argument("Session", ua.ObjectIds.String, "The occupation's session ID (a UUID the client chose)")
MODE = _argument("Mode", ua.ObjectIds.Int32, "The PackML unit mode: 1 Production, 2 Maintenance (Manual, 3, is "
                                           "selected at the machine)")
ANSWER = [
    _argument("Accepted", ua.ObjectIds.Boolean, "Whether the command was taken"),
    _argument("ErrorID", ua.ObjectIds.Int32, "Why not: 4 NotReady, 5 NotPermitted, 6 Busy, 8 OutOfRange, ..."),
]


class OpcUaServer:
    def __init__(self, controller, endpoint="opc.tcp://0.0.0.0:4840/", name="Planar table", namespace=NAMESPACE,
                 answer_when_done=False):
        self.ctl = controller
        self.answer_when_done = answer_when_done
        self.endpoint = endpoint
        self.name = name
        self.namespace = namespace
        self.server = None
        self.idx = None
        self._publish = []  # (node, read() -> value, VariantType)
        self._last = {}
        self._refreshing = asyncio.Lock()

    async def init(self):
        _calls_beside_each_other()
        self.server = Server()
        await self.server.init()
        self.server.set_endpoint(self.endpoint)
        self.server.set_server_name(self.name)
        self.server.set_security_policy([ua.SecurityPolicyType.NoSecurity])
        self.idx = await self.server.register_namespace(self.namespace)
        objects = self.server.nodes.objects
        await self._module(objects, self.ctl.table, equipment=self._table_equipment)
        for xid, shuttle in self.ctl.shuttles.items():
            await self._module(objects, shuttle, equipment=lambda obj, xid=xid: self._shuttle_equipment(obj, xid))

    async def run(self):
        """Serve until cancelled."""
        if self.server is None:
            await self.init()
        async with self.server:
            log.info("OPC UA server on %s", self.endpoint)
            while True:
                await self._refresh()
                await asyncio.sleep(0.05)

    # --- building the address space ----------------------------------------------------------

    async def _module(self, parent, module, equipment):
        idx = self.idx
        obj = await parent.add_object(idx, module.name)

        occupation = await obj.add_object(idx, "Occupation")
        await self._method(occupation, "Occupy", module.occupation.occupy, [SESSION])
        await self._method(occupation, "Release", module.occupation.release, [SESSION])
        await self._variable(occupation, "Occupied", lambda m=module: m.occupation.occupied, ua.VariantType.Boolean)
        await self._variable(occupation, "OccupiedBy", lambda m=module: m.occupation.holder, ua.VariantType.String)

        control = await obj.add_object(idx, "Module")
        for command in ("Reset", "Start", "Stop", "Abort", "Clear"):
            await self._method(control, command, lambda s, c=command, m=module: m.command(c, s), [SESSION])
        await self._method(control, "ChangeMode", lambda s, mode, m=module: m.command("ChangeMode", s, mode),
                           [SESSION, MODE])
        await self._variable(control, "State", lambda m=module: int(m.state), ua.VariantType.Int32)
        await self._variable(control, "UnitMode", lambda m=module: int(m.mode), ua.VariantType.Int32)
        await self._variable(control, "ErrorID", lambda m=module: int(m.error), ua.VariantType.Int32)

        if module.skills:
            skills = await obj.add_object(idx, "Skills")
            for skill in module.skills.values():
                await self._skill(skills, skill)

        equipment_obj = await obj.add_object(idx, "Equipment")
        await equipment(equipment_obj)

    async def _skill(self, parent, skill):
        idx = self.idx
        obj = await parent.add_object(idx, skill.name)
        names = [p.name for p in skill.parameters]
        inputs = [SESSION] + [_argument(p.name, ua.ObjectIds.Double, f"{p.lower:g}..{p.upper:g} {p.unit}".strip())
                              for p in skill.parameters]

        def start(session, *values):
            accepted, error = skill.start(session, dict(zip(names, (float(v) for v in values))))
            if not (accepted and self.answer_when_done):
                return accepted, error
            while True:                 # the run, until it has ended
                with self.ctl.lock:
                    state, error = skill.state, skill.error
                if state in (SkillState.SUCCEEDED, SkillState.FAILED, SkillState.ABORTED, SkillState.IDLE):
                    return True, 0 if state == SkillState.SUCCEEDED else (int(error) or int(ErrorID.INTERRUPTED))
                time.sleep(0.05)

        await self._method(obj, "Start", start, inputs)
        await self._method(obj, "Stop", skill.stop, [SESSION])
        await self._method(obj, "Abort", skill.abort, [SESSION])
        await self._method(obj, "Reset", skill.reset, [SESSION])
        await self._variable(obj, "State", lambda: int(skill.state), ua.VariantType.Int32)
        await self._variable(obj, "ErrorID", lambda: int(skill.error), ua.VariantType.Int32)
        parameters = await obj.add_object(idx, "Parameters")
        for p in skill.parameters:
            await self._variable(parameters, p.name, lambda n=p.name: float(skill.values[n]), ua.VariantType.Double)
        results = await obj.add_object(idx, "Results")
        for r in skill.result_names:
            await self._variable(results, r, lambda n=r: float(skill.results[n]), ua.VariantType.Double)

    async def _table_equipment(self, parent):
        pmc = await parent.add_object(self.idx, "PMC")
        await self._variable(pmc, "Connected", lambda: self.ctl.coordinator.connected, ua.VariantType.Boolean)
        # The layout as the PMC reports it, for a client that draws or describes the table: Columns by
        # Rows flyways of FlywaySize mm, without the Holes ("<column>,<row>" apart by spaces). Zero
        # and empty until the PMC has been connected.
        def layout(read, empty):
            return lambda: read(self.ctl.coordinator.layout) if self.ctl.coordinator.layout else empty

        await self._variable(pmc, "Columns", layout(lambda t: t.cols, 0), ua.VariantType.Int32)
        await self._variable(pmc, "Rows", layout(lambda t: t.rows, 0), ua.VariantType.Int32)
        await self._variable(pmc, "FlywaySize", layout(lambda t: t.flyway_size * 1000.0, 0.0), ua.VariantType.Double)
        await self._variable(pmc, "Holes", layout(lambda t: " ".join(f"{c},{r}" for c, r in sorted(t.holes)), ""),
                             ua.VariantType.String)

    async def _shuttle_equipment(self, parent, xid):
        xbot = await parent.add_object(self.idx, "Xbot")

        def reading(i):
            snap = self.ctl.coordinator.snapshot(xid)
            if snap is None:
                return 0.0 if i < 3 else "UNKNOWN"
            pose, state, detail = snap
            return [pose.x * 1000.0, pose.y * 1000.0, math.degrees(pose.rz), detail or state][i]

        await self._variable(xbot, "X", lambda: float(reading(0)), ua.VariantType.Double)
        await self._variable(xbot, "Y", lambda: float(reading(1)), ua.VariantType.Double)
        await self._variable(xbot, "Rz", lambda: float(reading(2)), ua.VariantType.Double)
        await self._variable(xbot, "XbotState", lambda: str(reading(3)), ua.VariantType.String)

    async def _method(self, parent, name, fn, inputs):
        async def handler(_parent, *args):
            values = [a.Value if a.Value is not None else "" for a in args]
            try:
                accepted, error = await asyncio.to_thread(fn, *values)
            except Exception:
                log.exception("%s", name)
                accepted, error = False, 4
            await self._refresh()
            return [ua.Variant(bool(accepted), ua.VariantType.Boolean), ua.Variant(int(error), ua.VariantType.Int32)]

        await parent.add_method(self.idx, name, handler, inputs, ANSWER)

    async def _variable(self, parent, name, read, vtype):
        with self.ctl.lock:
            value = read()
        node = await parent.add_variable(self.idx, name, ua.Variant(value, vtype))
        self._publish.append((node, read, vtype))
        self._last[node.nodeid] = value

    # --- keeping variables current -----------------------------------------------------------

    def _snapshot(self):
        with self.ctl.lock:
            return [read() for _, read, _ in self._publish]

    async def _refresh(self):
        async with self._refreshing:  # one at a time, so an older snapshot never overwrites a newer
            values = await asyncio.to_thread(self._snapshot)
            for (node, _, vtype), value in zip(self._publish, values):
                if self._last.get(node.nodeid) != value:
                    self._last[node.nodeid] = value
                    await node.write_value(ua.Variant(value, vtype))
