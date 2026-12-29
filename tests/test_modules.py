"""The table and shuttle modules on the simulated driver, as an orchestrator uses them."""

import math
import random

import pytest

from harness import STRIP, Cell, c
from planar.layout import Layout
from planar.statemachines import ErrorID, ModuleState, SkillState


def test_the_gate_checks_occupation_then_module_then_busy_then_range():
    """Verify skill gates check ownership, module readiness, activity and ranges in order."""
    cell = Cell({1: c(0, 0)})
    skill = cell.s[1].skills["MoveToPosition"]
    assert cell.move(1, "A", *c(3, 0)) == (False, ErrorID.NOT_PERMITTED)
    assert cell.s[1].occupation.occupy("A") == (True, ErrorID.NONE)
    assert cell.s[1].occupation.occupy("B") == (False, ErrorID.NOT_PERMITTED)
    assert cell.s[1].occupation.occupy("") == (False, ErrorID.OUT_OF_RANGE)
    assert cell.move(1, "A", *c(3, 0)) == (False, ErrorID.NOT_READY)
    cell.up()
    assert cell.move(1, "B", *c(3, 0)) == (False, ErrorID.NOT_PERMITTED)
    assert cell.move(1, "A", 100.0, 100.0, rz=200.0) == (False, ErrorID.OUT_OF_RANGE)
    assert cell.move(1, "A", 5000.0, 60.0) == (False, ErrorID.NOT_ON_TABLE)  # off the table
    assert cell.move(1, "A", *c(3, 0)) == (True, ErrorID.NONE)
    assert skill.state == SkillState.RUNNING
    assert cell.move(1, "A", *c(4, 0)) == (False, ErrorID.BUSY)
    assert cell.run(10, lambda: skill.state == SkillState.SUCCEEDED)
    assert skill.results["X"] == pytest.approx(c(3, 0)[0])
    assert cell.run(2, lambda: skill.state == SkillState.IDLE)
    assert cell.t > 1.4


def test_stop_interrupts_and_abort_needs_a_reset():
    """Verify Stop reports interruption and Abort requires Reset."""
    cell = Cell({1: c(0, 0)})
    cell.up()
    cell.s[1].occupation.occupy("A")
    skill = cell.s[1].skills["MoveToPosition"]
    cell.move(1, "A", *c(7, 0))
    cell.run(0.3)
    assert skill.stop("A") == (True, ErrorID.NONE)
    assert skill.state == SkillState.STOPPING
    assert cell.run(5, lambda: skill.state == SkillState.FAILED)
    assert skill.error == ErrorID.INTERRUPTED
    # Failed may start again without a reset.
    assert cell.move(1, "A", *c(7, 0)) == (True, ErrorID.NONE)
    cell.run(0.3)
    assert skill.abort("A") == (True, ErrorID.NONE)
    assert skill.state == SkillState.ABORTED
    assert cell.move(1, "A", *c(0, 0)) == (False, ErrorID.NOT_READY)
    assert skill.reset("A") == (True, ErrorID.NONE)
    assert cell.move(1, "A", *c(0, 0)) == (True, ErrorID.NONE)
    assert cell.run(10, lambda: skill.state == SkillState.SUCCEEDED)


def test_a_shuttle_that_takes_no_move_any_more_is_aborted_until_it_is_brought_back():
    """Verify a latched xbot fault takes the shuttle out of Execute, and Clear, Reset and Start bring it back."""
    cell = Cell({1: c(0, 0), 2: c(0, 1)})
    cell.up()
    shuttle, skill = cell.s[1], cell.skill(1)
    shuttle.occupation.occupy("A")
    cell.move(1, "A", *c(7, 0))
    cell.run(0.3)
    cell.sim.stop(1)                                           # behind the controller's back: it ends up elsewhere
    assert cell.run(20, lambda: skill.state == SkillState.FAILED)
    assert skill.error == ErrorID.MOTION_DEVIATED, "the call says why it failed"
    assert (shuttle.state, shuttle.error) == (ModuleState.ABORTED, ErrorID.MOTION_DEVIATED)
    assert shuttle.occupation.holds("A"), "whose it was lets it go"
    assert (cell.table.state, cell.s[2].state) == (ModuleState.EXECUTE, ModuleState.EXECUTE), "the others go on"
    assert cell.move(1, "A", *c(7, 0)) == (False, ErrorID.NOT_READY)
    for command, state in (("Clear", ModuleState.STOPPED), ("Reset", ModuleState.IDLE), ("Start", ModuleState.EXECUTE)):
        assert shuttle.command(command, "A") == (True, ErrorID.NONE)
        assert cell.run(5, lambda: shuttle.state == state)
    assert cell.move(1, "A", *c(7, 0)) == (True, ErrorID.NONE)
    assert cell.run(10, lambda: skill.state == SkillState.SUCCEEDED)


@pytest.mark.parametrize("cut_off_by", ["a fault", "an Abort"])
@pytest.mark.parametrize("name", ["Land", "MoveToPosition"])
def test_a_shuttle_brought_back_takes_every_skill_again(name, cut_off_by):
    """Verify no skill stays Aborted behind a shuttle that says Execute, whatever ended it."""
    cell = Cell({1: c(0, 0), 2: c(0, 1)})
    cell.up()
    shuttle, skill = cell.s[1], cell.s[1].skills[name]
    shuttle.occupation.occupy("A")
    to = {} if name == "Land" else {"X": c(7, 0)[0], "Y": c(7, 0)[1], "Rz": 0.0}
    assert skill.start("A", to) == (True, ErrorID.NONE)
    cell.run(0.04)
    assert skill.state == SkillState.RUNNING
    if cut_off_by == "a fault":
        cell.sim.xbots[1].fault = "XBOT_OBSTACLE_DETECTED"
        assert cell.run(1, lambda: shuttle.state == ModuleState.ABORTED)
        assert (skill.state, skill.error) == (SkillState.FAILED, ErrorID.XBOT_FAULT), "the call says why it failed"
        cell.sim.xbots[1].fault = cell.sim.xbots[1].motion = None
    else:
        shuttle.command("Abort", "")
        assert skill.state == SkillState.ABORTED
    cell.run(4)
    for command, state in (("Clear", ModuleState.STOPPED), ("Reset", ModuleState.IDLE), ("Start", ModuleState.EXECUTE)):
        assert shuttle.command(command, "A") == (True, ErrorID.NONE)
        assert cell.run(5, lambda: shuttle.state == state)
    if name == "MoveToPosition" or not cell.coord.agents[1].landed:
        assert skill.start("A", to) == (True, ErrorID.NONE)
        assert cell.run(20, lambda: skill.state == SkillState.SUCCEEDED)


def test_a_shuttle_that_only_did_not_get_there_goes_on():
    """Verify an interrupted move leaves the shuttle in Execute: it takes the next one."""
    cell = Cell({1: c(0, 0)})
    cell.up()
    cell.s[1].occupation.occupy("A")
    cell.move(1, "A", *c(7, 0))
    cell.run(0.3)
    cell.skill(1).stop("A")
    assert cell.run(5, lambda: cell.skill(1).state == SkillState.FAILED)
    assert cell.s[1].state == ModuleState.EXECUTE


def test_table_commands_reach_every_shuttle():
    """Verify table lifecycle commands propagate to shuttle modules."""
    cell = Cell({1: c(0, 0), 2: c(7, 1)})
    cell.up()
    cell.s[1].occupation.occupy("A")
    cell.move(1, "A", *c(7, 0))
    cell.run(0.3)
    assert cell.table.command("Stop", "") == (True, ErrorID.NONE)
    assert cell.run(5, lambda: cell.table.state == ModuleState.STOPPED)
    assert all(s.state == ModuleState.STOPPED for s in cell.s.values())
    assert cell.s[1].skills["MoveToPosition"].error == ErrorID.INTERRUPTED
    cell.up()
    cell.move(1, "A", *c(0, 0))
    cell.run(0.3)
    assert cell.table.command("Abort", "anyone") == (True, ErrorID.NONE)
    assert all(s.state == ModuleState.ABORTED for s in cell.s.values())
    assert cell.s[1].skills["MoveToPosition"].state == SkillState.ABORTED
    assert cell.table.command("Clear", "") == (True, ErrorID.NONE)
    assert all(s.state == ModuleState.STOPPED for s in cell.s.values())
    assert not cell.sim.collisions


def test_only_the_occupant_commands_an_occupied_module_but_anyone_aborts():
    """Verify occupation gates commands while module Abort remains available to anyone."""
    cell = Cell({1: c(0, 0)})
    cell.up()
    shuttle = cell.s[1]
    shuttle.occupation.occupy("A")
    assert shuttle.command("Stop", "B") == (False, ErrorID.NOT_PERMITTED)
    assert shuttle.command("Abort", "B") == (True, ErrorID.NONE)
    assert shuttle.command("Clear", "A") == (True, ErrorID.NONE)
    assert shuttle.command("Reset", "A") == (True, ErrorID.NONE)
    assert shuttle.state == ModuleState.IDLE
    assert shuttle.command("Start", "A") == (True, ErrorID.NONE)
    assert shuttle.state == ModuleState.EXECUTE
    assert shuttle.occupation.release("B") == (False, ErrorID.NOT_PERMITTED)
    assert shuttle.occupation.release("A") == (True, ErrorID.NONE)


def _walled_off():
    """Xbots 2 and 3 sent to where they stand, in the way of xbot 1: 2 in the lower lane, 3 in the upper one."""
    cell = Cell({1: c(0, 0), 2: c(4, 0), 3: c(3, 1)})
    cell.up()
    for xid, at in ((1, c(0, 0)), (2, c(4, 0)), (3, c(3, 1))):
        assert cell.s[xid].occupation.occupy("run") == (True, ErrorID.NONE)
        assert cell.move(xid, "run", *at) == (True, ErrorID.NONE)
    assert cell.run(5, lambda: all(cell.skill(x).state == SkillState.SUCCEEDED for x in (1, 2, 3)))
    cell.ctl.coordinator.patience_s = 3
    return cell


def test_a_shuttle_keeps_the_place_it_was_sent_to_until_it_is_dismissed():
    cell = _walled_off()
    assert cell.ctl.keeps_place(2)
    cell.move(1, "run", *c(7, 0))
    assert cell.run(10, lambda: cell.skill(1).state == SkillState.FAILED)
    assert cell.skill(1).error == ErrorID.BLOCKED
    assert cell.sim.at(2, *[v / 1000 for v in c(4, 0)])
    assert cell.ctl.dismiss(2, "another") == (False, ErrorID.NOT_PERMITTED)
    assert cell.ctl.dismiss(2, "run") == (True, ErrorID.NONE)
    assert not cell.ctl.keeps_place(2) and cell.s[2].occupation.holder == "run", "still the run's to command"
    cell.move(1, "run", *c(7, 0))
    assert cell.run(30, lambda: cell.skill(1).state == SkillState.SUCCEEDED)
    cell.run(10)
    assert cell.sim.at(2, *[v / 1000 for v in c(4, 0)]), "pushed aside and brought back"
    assert not cell.sim.collisions


def test_a_shuttle_that_was_sent_nowhere_is_pushed_whoever_occupies_it():
    cell = Cell({1: c(0, 0), 2: c(4, 0), 3: c(3, 1)})
    cell.up()
    for xid in (1, 2, 3):
        cell.s[xid].occupation.occupy("run")
    cell.move(1, "run", *c(7, 0))
    assert cell.run(30, lambda: cell.skill(1).state == SkillState.SUCCEEDED)
    assert not cell.sim.collisions


def test_a_shuttle_keeps_its_place_whatever_becomes_of_its_occupant_and_of_itself():
    cell = _walled_off()
    two, there = cell.s[2], [v / 1000 for v in c(4, 0)]
    assert two.occupation.release("run") == (True, ErrorID.NONE)
    assert cell.ctl.keeps_place(2), "nobody has it: it still stays"
    two.abort()
    for command in ("Clear", "Reset", "Start"):
        assert two.command(command, "") == (True, ErrorID.NONE)
        cell.run(1)
    assert two.state == ModuleState.EXECUTE and cell.ctl.keeps_place(2)
    cell.move(1, "run", *c(7, 0))
    assert cell.run(10, lambda: cell.skill(1).state == SkillState.FAILED)
    assert cell.sim.at(2, *there)
    assert cell.ctl.dismiss(2, "") == (True, ErrorID.NONE), "nobody has it: anybody may say so"
    assert cell.ctl.dismiss(2, "") == (True, ErrorID.NONE), "said twice"
    cell.move(1, "run", *c(7, 0))
    assert cell.run(30, lambda: cell.skill(1).state == SkillState.SUCCEEDED)
    assert not cell.sim.collisions


def test_a_shuttle_stopped_on_its_way_keeps_where_it_stands_and_is_not_dismissed_while_it_moves():
    cell = Cell({1: c(0, 0)}, loading_dock=(0.06, 0.06))
    cell.up()
    cell.s[1].occupation.occupy("run")
    assert not cell.ctl.keeps_place(1)
    cell.move(1, "run", *c(7, 0))
    cell.run(0.6)
    assert cell.ctl.dismiss(1, "run") == (False, ErrorID.BUSY)
    assert cell.skill(1).stop("run") == (True, ErrorID.NONE)
    assert cell.run(5, lambda: cell.skill(1).state == SkillState.FAILED)
    x = cell.x(1)
    cell.run(5)
    assert cell.x(1) == x and x > 0.1, "what it carries may be on it: it goes to no queue by itself"
    assert cell.ctl.dismiss(1, "run") == (True, ErrorID.NONE)
    assert cell.run(10, lambda: abs(cell.x(1) - 0.06) < 0.001), "empty again: into the loading queue"


@pytest.mark.parametrize("seed", range(6))
def test_nothing_moves_a_shuttle_that_keeps_its_place(seed):
    """Five shuttles sent about at random, aborted and brought back up, released, occupied again and dismissed: one that was sent
    somewhere and stands never moves before its next move, or before it is dismissed."""
    rng = random.Random(seed)
    cell = Cell({k + 1: c(k, 0) for k in range(5)}, layout=Layout(cols=4, rows=3), loading_dock=(0.06, 0.06))
    cell.up()
    kept, pushed = {}, set()

    def watch():
        for xid, xb in cell.sim.xbots.items():
            if not cell.ctl.keeps_place(xid) or cell.skill(xid).active:
                before = kept.pop(xid, None)
                if before is None and not cell.skill(xid).active and xb.motion is not None:
                    pushed.add(xid)
            else:
                assert kept.setdefault(xid, (xb.x, xb.y)) == (xb.x, xb.y), f"{xid} was moved from its place at {cell.t:.2f} s"
    cell.watch = watch
    for xid in cell.s:
        cell.s[xid].occupation.occupy("run")
    for _ in range(60):
        xid = rng.randint(1, 5)
        shuttle, what = cell.s[xid], rng.random()
        if what < 0.6:
            cell.move(xid, "run", *c(rng.randint(0, 7), rng.randint(0, 5)))
        elif what < 0.8:
            cell.ctl.dismiss(xid, "run")
        elif what < 0.9:
            shuttle.abort()
            for command in ("Clear", "Reset", "Start"):
                shuttle.command(command, "run")
                cell.run(0.3)
            cell.skill(xid).reset("run")
        else:
            shuttle.occupation.release("run")
            cell.run(1)
            shuttle.occupation.occupy("run")
        cell.run(rng.uniform(0.1, 3))
    assert pushed, "one that does not keep its place goes to the queue"
    assert not cell.sim.collisions


def test_a_shuttle_changes_its_own_mode_only_while_waiting_and_never_to_manual():
    from planar.statemachines import UnitMode
    cell = Cell({1: c(0, 0), 2: c(2, 0)})
    one, two = cell.s[1], cell.s[2]
    assert one.mode == UnitMode.PRODUCTION
    assert one.command("ChangeMode", "", 2) == (True, ErrorID.NONE)          # Stopped: taken
    assert one.mode == UnitMode.MAINTENANCE and two.mode == UnitMode.PRODUCTION and cell.table.mode == UnitMode.PRODUCTION
    assert one.command("ChangeMode", "", 3) == (False, ErrorID.NOT_PERMITTED)  # Manual: at the machine only
    assert one.command("ChangeMode", "", 9) == (False, ErrorID.OUT_OF_RANGE)
    cell.up()
    assert one.mode == UnitMode.MAINTENANCE                                   # Reset and Start keep it
    assert one.command("ChangeMode", "", 1) == (False, ErrorID.NOT_READY)     # Execute: refused
    assert one.occupation.occupy("task-a") == (True, ErrorID.NONE)
    one.abort()
    assert one.command("ChangeMode", "task-b", 1) == (False, ErrorID.NOT_PERMITTED)  # another task's
    assert one.command("ChangeMode", "task-a", 1) == (True, ErrorID.NONE)     # Aborted, by its occupant
    assert one.mode == UnitMode.PRODUCTION


def test_going_into_maintenance_frees_the_occupation():
    cell = Cell({1: c(0, 0)})
    one = cell.s[1]
    assert one.occupation.occupy("task-a") == (True, ErrorID.NONE)
    assert one.command("ChangeMode", "task-a", 1) == (True, ErrorID.NONE)   # Production: kept
    assert one.occupation.holder == "task-a"
    assert one.command("ChangeMode", "task-a", 2) == (True, ErrorID.NONE)   # Maintenance: freed
    assert not one.occupation.occupied
    assert one.occupation.occupy("task-b") == (True, ErrorID.NONE)


def test_without_cascade_each_shuttle_is_brought_up_on_its_own_and_only_once_the_table_is():
    cell = Cell({1: c(0, 0), 2: c(2, 0)}, cascade=False)
    table, one, two = cell.ctl.table, cell.ctl.shuttles[1], cell.ctl.shuttles[2]
    assert one.command("Reset", "") == (False, ErrorID.NOT_READY)            # the table is not up yet
    assert table.command("Reset", "") == (True, ErrorID.NONE)
    for _ in range(100):
        cell.t += 0.02
        cell.sim.advance(cell.t)
        cell.ctl.coordinator.tick(cell.t)
    assert table.state == ModuleState.IDLE and one.state == two.state == ModuleState.STOPPED
    assert one.command("Reset", "") == (True, ErrorID.NONE)                  # parent Idle: taken
    for _ in range(100):
        cell.t += 0.02
        cell.sim.advance(cell.t)
        cell.ctl.coordinator.tick(cell.t)
    assert one.state == ModuleState.IDLE
    assert one.command("Start", "") == (False, ErrorID.NOT_READY)            # parent not in Execute
    assert table.command("Start", "") == (True, ErrorID.NONE)
    assert one.state == ModuleState.IDLE and two.state == ModuleState.STOPPED
    assert one.command("Start", "") == (True, ErrorID.NONE) and one.state == ModuleState.EXECUTE
    table.abort()                                                            # Abort still reaches every one
    assert one.state == two.state == ModuleState.ABORTED
    assert table.command("Clear", "") == (True, ErrorID.NONE)
    assert table.state == ModuleState.STOPPED and one.state == ModuleState.ABORTED
def test_reset_routes_the_shuttles_into_the_loading_queue():
    """Verify Reset places shuttles in the loading queue."""
    cell = Cell({1: c(7, 1), 2: c(4, 0), 3: c(6, 1)}, loading_dock=(0.06, 0.06))
    assert cell.table.command("Reset", "") == (True, ErrorID.NONE)
    assert cell.run(1, lambda: cell.table.state == ModuleState.RESETTING)
    assert [cmd for cmd in cell.sim.commands if cmd[2] == "auto"], "one auto routing command"
    assert cell.run(30, lambda: cell.table.state == ModuleState.IDLE)
    slots = {cell.ctl.coordinator.agents[x].cell for x in (1, 2, 3)}
    assert slots == set(cell.ctl.coordinator.queue[:3]) and (0, 0) in slots
    assert [cmd for cmd in cell.sim.commands if cmd[2] != "auto"] == [], "the planner had nothing to do"
    assert not cell.sim.collisions


def test_a_stop_during_resetting_stops_the_auto_routing():
    """Verify Stop during Reset cancels auto routing."""
    cell = Cell({1: c(7, 1), 2: c(4, 0)}, loading_dock=(0.06, 0.06))
    assert cell.table.command("Reset", "") == (True, ErrorID.NONE)
    cell.run(1.0)
    assert cell.table.command("Stop", "") == (True, ErrorID.NONE)
    assert cell.run(2, lambda: cell.table.state == ModuleState.STOPPED)
    assert cell.sim.auto is None and all(xb.motion is None for xb in cell.sim.xbots.values())
    x = cell.sim.xbots[1].x
    cell.run(1.0)
    assert cell.sim.xbots[1].x == x, "nothing moves after the Stop"


def test_more_shuttles_than_one_auto_routing_command_takes_are_lined_up_by_the_planner():
    """Verify oversized loading groups fall back to planned placement."""
    table = Layout(cols=4, rows=3)  # 8 x 6 slots
    xbots = {k + 1: c(7 - k % 4, 5 - k // 4) for k in range(12)}  # the far corner, 4 x 3
    cell = Cell(xbots, layout=table, loading_dock=(0.06, 0.06), idle_rz=math.radians(90))
    assert cell.table.command("Reset", "") == (True, ErrorID.NONE)
    assert cell.run(60, lambda: cell.table.state == ModuleState.IDLE)
    assert not [cmd for cmd in cell.sim.commands if cmd[2] == "auto"], "no auto routing for 12"
    assert {a.cell for a in cell.ctl.coordinator.agents.values()} == set(cell.ctl.coordinator.queue[:12])
    assert all(abs(xb.rz - math.radians(90)) < 0.01 for xb in cell.sim.xbots.values())
    assert not cell.sim.collisions


def test_a_boxed_in_shuttle_keeps_its_slot_while_the_others_line_up_and_turn():
    """Verify a boxed-in shuttle stays put while other shuttles gather and turn."""
    # Turns claim flyways near the queue; one xbot is left without a free slot it can reach, and
    # the slot it stays on is not given to another as well.
    slots = [(6, 3), (2, 4), (3, 4), (7, 2), (6, 5), (5, 3), (0, 1), (4, 5), (2, 3), (0, 3)]
    angles = [180, 0, -90, 90, 180, 90, 0, 180, 0, 180]
    cell = Cell({k + 1: c(*s) for k, s in enumerate(slots)}, layout=Layout(cols=4, rows=3),
                loading_dock=(0.06, 0.06), idle_rz=math.radians(90))
    for k, deg in enumerate(angles):
        cell.sim.xbots[k + 1].rz = math.radians(deg)
    assert cell.table.command("Reset", "") == (True, ErrorID.NONE)
    assert cell.run(60, lambda: cell.table.state == ModuleState.IDLE)
    assert all(abs(xb.rz - math.radians(90)) < 0.01 for xb in cell.sim.xbots.values())
    assert not cell.sim.collisions


def test_reset_turns_every_shuttle_to_the_idle_orientation():
    """Verify Reset aligns shuttles with the idle orientation."""
    cell = Cell({1: c(7, 1), 2: c(4, 0), 3: c(6, 1)}, loading_dock=(0.06, 0.06), idle_rz=math.radians(90))
    cell.sim.xbots[2].rz = math.radians(-90)
    cell.sim.xbots[3].rz = math.radians(180)
    assert cell.table.command("Reset", "") == (True, ErrorID.NONE)
    assert cell.run(60, lambda: cell.table.state == ModuleState.IDLE)
    for xid in (1, 2, 3):
        xb = cell.sim.xbots[xid]
        assert abs(xb.rz - math.radians(90)) < 0.01, (xid, xb.rz)
        assert STRIP.cell_at(xb.x, xb.y, xb.rz) is not None, "back on a slot"
    assert not cell.sim.collisions
