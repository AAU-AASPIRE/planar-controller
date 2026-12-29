"""Verify the controller's OPC UA address space and commands end to end."""

import asyncio
import math
import socket
import time

from asyncua import Client, ua

from planar.layout import Layout
from planar.modules import PlanarController
from planar.opcua_server import NAMESPACE, OpcUaServer
from planar.sim_driver import SimDriver
from planar.statemachines import ErrorID, ModuleState, SkillState
from planar.zones import ZoneSpec

SIM = Layout(cols=4, rows=3, holes=frozenset({(2, 1)}))


def free_port():
    """Return an available loopback TCP port; the caller must bind it afterward."""
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_a_move_over_opc_ua():
    """Verify motion, occupation and equipment settings through the OPC UA interface."""
    asyncio.run(_move_over_opc_ua())


def test_a_start_answers_when_its_run_has_ended_where_asked():
    asyncio.run(_move_over_opc_ua(answer_when_done=True))


def test_a_move_that_waits_does_not_hold_up_the_call_that_clears_its_way():
    asyncio.run(_a_waiting_move_and_the_one_it_waits_for())


async def _a_waiting_move_and_the_one_it_waits_for():
    """Both over one session, as the DMP calls: the first waits for a place the second's shuttle stands in."""
    sim = SimDriver(SIM, {1: (0.06, 0.06, 0.0), 2: (0.66, 0.06, 0.0)})
    ctl = PlanarController(sim, [1, 2])
    ctl.coordinator.on_tick.insert(0, lambda: sim.advance(time.monotonic()))
    endpoint = f"opc.tcp://127.0.0.1:{free_port()}/"
    server = OpcUaServer(ctl, endpoint, answer_when_done=True)
    await server.init()
    ctl.start()
    serving = asyncio.create_task(server.run())
    try:
        await asyncio.sleep(0.5)
        async with Client(endpoint, timeout=8, watchdog_intervall=30) as client:
            ns = await client.get_namespace_index(NAMESPACE)

            async def call(names, method, *args):
                node = await client.nodes.objects.get_child([f"{ns}:{n}" for n in names])
                out = await node.call_method(f"{ns}:{method}", *args)
                return out[0], ErrorID(out[1])

            async def state(name):
                node = await client.nodes.objects.get_child([f"{ns}:{n}" for n in (name, "Module", "State")])
                return await node.read_value()

            async def until(name, value):
                for _ in range(200):
                    if await state(name) == int(value):
                        return
                    await asyncio.sleep(0.05)
                raise AssertionError(f"{name} did not reach {value.name}")

            text = lambda s: ua.Variant(s, ua.VariantType.String)
            mm = lambda v: ua.Variant(float(v), ua.VariantType.Double)
            await call(("PlanarTable", "Module"), "Reset", text("line"))
            await until("PlanarTable", ModuleState.IDLE)
            await call(("PlanarTable", "Module"), "Start", text("line"))
            for n in (1, 2):
                await until(f"PlanarShuttle{n}", ModuleState.EXECUTE)
                assert await call((f"PlanarShuttle{n}", "Occupation"), "Occupy", text(f"unit{n}")) == (True, ErrorID.NONE)

            def move(n, x, y):
                return call((f"PlanarShuttle{n}", "Skills", "MoveToPosition"), "Start", text(f"unit{n}"), mm(x), mm(y), mm(0))
            waiting = asyncio.create_task(move(1, 660, 60))
            await asyncio.sleep(1.0)
            assert not waiting.done()                                            # shuttle 2 stands there
            t0 = time.monotonic()
            assert await state("PlanarShuttle1") == int(ModuleState.EXECUTE)     # the session still answers
            assert time.monotonic() - t0 < 1.0
            assert await move(2, 900, 660) == (True, ErrorID.NONE)
            assert await waiting == (True, ErrorID.NONE)
    finally:
        serving.cancel()
        ctl.shutdown()


async def _move_over_opc_ua(answer_when_done=False):
    """Serve a simulated controller and exercise its published modules, motion and settings."""
    sim = SimDriver(SIM, {1: (0.06, 0.06, 0.0), 2: (0.90, 0.66, 0.0)})
    sim.flyway_status = {(0, 0): (12.0, 41.0, 36.0, 30.5)}
    ctl = PlanarController(sim, [1, 2], zones=[ZoneSpec("Service", (0.72, 0.48, 0.96, 0.72))])
    ctl.coordinator.on_tick.insert(0, lambda: sim.advance(time.monotonic()))
    endpoint = f"opc.tcp://127.0.0.1:{free_port()}/"
    server = OpcUaServer(ctl, endpoint, answer_when_done=answer_when_done)
    await server.init()
    ctl.start()
    serving = asyncio.create_task(server.run())
    try:
        await asyncio.sleep(0.5)
        # A Start that answers at the end holds the session for the move: the call and the watchdog wait for it.
        async with Client(endpoint, timeout=30, watchdog_intervall=30) as client:
            ns = await client.get_namespace_index(NAMESPACE)

            async def path(*names):
                """Resolve a node by its planar namespace browse path."""
                return await client.nodes.objects.get_child([f"{ns}:{n}" for n in names])

            async def read(*names):
                """Read the value at a planar namespace browse path."""
                return await (await path(*names)).read_value()

            async def call(node, method, *args):
                """Call a method and normalize its acceptance and ErrorID result."""
                out = await node.call_method(f"{ns}:{method}", *args)
                return out[0], ErrorID(out[1])

            async def wait(node, value, timeout=20.0):
                """Poll until a node equals the expected value or its timeout expires."""
                t0 = time.monotonic()
                while time.monotonic() - t0 < timeout:
                    if await node.read_value() == value:
                        return True
                    await asyncio.sleep(0.05)
                return False

            session = ua.Variant("6f1c2d3e-orchestrator", ua.VariantType.String)
            table = await path("PlanarTable", "Module")
            skill = await path("PlanarShuttle1", "Skills", "MoveToPosition")
            mm = lambda v: ua.Variant(float(v), ua.VariantType.Double)

            shuttle = await path("PlanarShuttle1", "Module")
            mode = lambda v: ua.Variant(v, ua.VariantType.Int32)
            assert await read("PlanarShuttle1", "Module", "UnitMode") == 1                  # Production at power-up
            assert await call(shuttle, "ChangeMode", session, mode(2)) == (True, ErrorID.NONE)
            assert await wait(await path("PlanarShuttle1", "Module", "UnitMode"), 2)
            assert await call(shuttle, "ChangeMode", session, mode(1)) == (True, ErrorID.NONE)
            xbot = ("PlanarShuttle1", "Equipment", "Xbot")
            assert all(math.isnan(v) for v in [await read(*xbot, k) for k in ("X", "Y", "Rz")]), "not read until the Reset"
            assert await call(table, "Reset", session) == (True, ErrorID.NONE)
            assert await wait(await path("PlanarTable", "Module", "State"), int(ModuleState.IDLE))
            assert [await read(*xbot, k) for k in ("X", "Y", "Rz")] == [60.0, 60.0, 0.0]
            pmc = ("PlanarTable", "Equipment", "PMC")
            assert [await read(*pmc, n) for n in ("Columns", "Rows", "FlywaySize", "Holes")] == [4, 3, 240.0, "2,1"]
            assert [await read("PlanarTable", "Equipment", n) for n in ("Mode", "LineLayout", "LineLayoutProblem")] \
                == ["free", "", ""]
            assert await call(table, "Start", session) == (True, ErrorID.NONE)
            assert await wait(await path("PlanarShuttle1", "Module", "State"), int(ModuleState.EXECUTE))

            assert await call(skill, "Start", session, mm(780), mm(60), mm(0)) == (False, ErrorID.NOT_PERMITTED)
            assert await call(await path("PlanarShuttle1", "Occupation"), "Occupy", session) == (True, ErrorID.NONE)
            assert await wait(await path("PlanarShuttle1", "Occupation", "Occupied"), True)
            assert await wait(await path("PlanarShuttle1", "Occupation", "OccupiedBy"), "6f1c2d3e-orchestrator")
            assert await call(skill, "Start", session, mm(600), mm(360), mm(0)) == (False, ErrorID.NOT_ON_TABLE)

            assert await call(skill, "Start", session, mm(780), mm(660), mm(90)) == (True, ErrorID.NONE)
            if answer_when_done:        # the answer came when the xbot had arrived
                assert await read("PlanarShuttle1", "Skills", "MoveToPosition", "Results", "X") == 780.0
            assert await wait(await path("PlanarShuttle1", "Skills", "MoveToPosition", "State"), int(SkillState.SUCCEEDED))
            assert await read("PlanarShuttle1", "Skills", "MoveToPosition", "Results", "X") == 780.0
            assert abs(await read("PlanarShuttle1", "Equipment", "Xbot", "Rz") - 90.0) < 0.1
            assert await read("PlanarShuttle1", "Skills", "MoveToPosition", "Parameters", "Y") == 660.0
            assert await wait(await path("PlanarShuttle1", "Skills", "MoveToPosition", "State"), int(SkillState.IDLE), 3)

            # Hold and Unhold; the payload, the occupant's to set.
            assert await call(table, "Hold", session) == (True, ErrorID.NONE)
            assert await wait(await path("PlanarShuttle1", "Module", "State"), int(ModuleState.HELD))
            assert await call(table, "Unhold", session) == (True, ErrorID.NONE)
            assert await wait(await path("PlanarShuttle1", "Module", "State"), int(ModuleState.EXECUTE))
            assert [await read(*xbot, k) for k in ("PayloadKg", "PayloadCgHeight", "MaxAcceleration")] == [0.0, 0.0, 20.0]
            xbot_node = await path(*xbot)
            assert await call(xbot_node, "SetPayload", session, mm(0.8), mm(25)) == (False, ErrorID.OUT_OF_RANGE)
            assert await call(xbot_node, "SetPayload", session, mm(0.25), mm(25)) == (True, ErrorID.NONE)
            assert await wait(await path(*xbot, "PayloadKg"), 0.25)
            assert await read(*xbot, "PayloadCgHeight") == 25.0

            # Speed: the table's, every xbot's; a shuttle's own keeps its xbot to less.
            equipment = await path("PlanarTable", "Equipment")
            other = ("PlanarShuttle2", "Equipment", "Xbot")
            assert [await read("PlanarTable", "Equipment", k) for k in ("Speed", "Acceleration")] == [0.5, 2.0]
            assert await call(equipment, "SetSpeed", session, mm(-1), mm(0)) == (False, ErrorID.OUT_OF_RANGE)
            assert await call(equipment, "SetSpeed", session, mm(1.0), mm(4.0)) == (True, ErrorID.NONE)
            assert await call(xbot_node, "SetSpeed", session, mm(0.25), mm(0)) == (True, ErrorID.NONE)
            assert [await read(*xbot, k) for k in ("Speed", "Acceleration")] == [0.25, 4.0]
            assert [await read(*other, k) for k in ("Speed", "Acceleration")] == [1.0, 4.0]

            # A zone, and the flyways (added at the Reset).
            zone = ("PlanarTable", "Equipment", "Zones", "Service")
            assert [await read(*zone, k) for k in ("State", "Xbots")] == ["ACTIVATED_UNFENCED", "1 2"]  # 1 moved in
            assert await call(await path(*zone), "Deactivate", session) == (True, ErrorID.NONE)
            assert await wait(await path(*zone, "State"), "LOADING_FENCED")
            assert await read("PlanarShuttle2", "Equipment", "Xbot", "XbotState") == "XBOT_DISABLED"
            assert await call(await path(*zone), "Activate", session) == (True, ErrorID.NONE)
            assert await wait(await path(*zone, "State"), "ACTIVATED_UNFENCED")
            flyway = ("PlanarTable", "Equipment", "PMC", "Flyways", "Flyway_0_0")
            assert await wait(await path(*flyway, "PowerConsumption"), 12.0)
            assert await read(*flyway, "MotorTemperature") == 30.5
            assert math.isnan(await read("PlanarTable", "Equipment", "PMC", "Flyways", "Flyway_3_2", "CpuTemperature"))

            # It stays where it was sent to until its occupant dismisses it.
            assert await read(*xbot, "KeepsPlace") is True and await read(*other, "KeepsPlace") is False
            assert await call(xbot_node, "Dismiss", ua.Variant("another", ua.VariantType.String)) == (False, ErrorID.NOT_PERMITTED)
            assert await call(xbot_node, "Dismiss", session) == (True, ErrorID.NONE)
            assert await wait(await path(*xbot, "KeepsPlace"), False)

            assert await call(await path("PlanarShuttle1", "Occupation"), "Release", session) == (True, ErrorID.NONE)
            assert await wait(await path("PlanarShuttle1", "Occupation", "OccupiedBy"), "")

            # The idle orientation: a multiple of 90 is taken, anything else reads back as it was.
            idle_rz = await path("PlanarTable", "Equipment", "IdleRz")

            async def taken(rz, timeout=3.0):  # the controller has it (a write lands on the node at once)
                """Wait for an IdleRz node write to reach the coordinator."""
                t0 = time.monotonic()
                while time.monotonic() - t0 < timeout:
                    if ctl.coordinator.idle_rz == rz:
                        return True
                    await asyncio.sleep(0.05)
                return False

            assert math.isnan(await idle_rz.read_value())
            await idle_rz.write_value(ua.Variant(-90.0, ua.VariantType.Double))
            assert await taken(math.radians(-90))
            await idle_rz.write_value(ua.Variant(45.0, ua.VariantType.Double))
            await asyncio.sleep(0.3)
            assert await read("PlanarTable", "Equipment", "IdleRz") == -90.0, "refused: it reads back as it was"
            assert ctl.coordinator.idle_rz == math.radians(-90)
            await idle_rz.write_value(ua.Variant(math.nan, ua.VariantType.Double))
            assert await taken(None)
            assert not sim.collisions
    finally:
        serving.cancel()
        ctl.shutdown()
