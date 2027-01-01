"""Landing and levitating an xbot on the simulated table (SimDriver): the driver's side of a product set down on
a module's support (a scale's pedestal under the filling needle) and lifted again."""

import pytest

from harness import SIM
from planar.driver import HOVER_Z_M, LAND_S, PMC_Z_M, DriverError
from planar.sim_driver import SimDriver
from planar.statemachines import ErrorID


def driver():
    return SimDriver(SIM, {1: (0.06, 0.18, 0.0), 2: (0.42, 0.42, 0.0)})


def test_a_landed_xbot_reads_idle_and_landed_and_moves_in_x_and_y_only_once_levitated_again():
    d = driver()
    assert d.read()[1].z == HOVER_Z_M and not d.read()[1].landed
    assert d.land(1) == pytest.approx(LAND_S)
    assert d.read()[1].state == "moving"
    d.advance(LAND_S)
    r = d.read()[1]
    assert (r.state, r.detail, r.landed, r.z) == ("idle", "XBOT_LANDED", True, 0.0)
    for refused in (lambda: d.move(1, 0.18, 0.18, 0.5, 2.0), lambda: d.rotate(1, 1.57)):
        with pytest.raises(DriverError) as e:
            refused()
        assert e.value.code == ErrorID.XBOT_LANDED and "levitate it first" in str(e.value)
    took = d.levitate(1)
    assert took == pytest.approx(LAND_S + (HOVER_Z_M - PMC_Z_M) / 0.01) and not d.read()[1].landed
    d.advance(LAND_S + took + 0.001)
    assert (d.read()[1].state, d.read()[1].z) == ("idle", pytest.approx(HOVER_Z_M))
    d.move(1, 0.18, 0.18, 0.5, 2.0)


def test_levitated_to_a_height_within_the_s3_s_4_mm_and_no_higher():
    d = driver()
    took = d.levitate(2, 0.004)
    assert took == pytest.approx((0.004 - HOVER_Z_M) / 0.01)
    d.advance(took)
    assert d.read()[2].z == pytest.approx(0.004)
    with pytest.raises(DriverError) as e:
        d.levitate(2, 0.0045)
    assert e.value.code == ErrorID.OUT_OF_RANGE
    assert d.read()[2].z == pytest.approx(0.004), "nothing done"


def test_a_moving_xbot_is_not_landed():
    d = driver()
    d.move(1, 0.18, 0.18, 0.5, 2.0)
    with pytest.raises(DriverError, match="still moving"):
        d.land(1)


# --- the coordinators: a landed shuttle is a wall, given no goal until levitated ---------------------------------

def test_the_windowed_table_lands_a_shuttle_standing_still_gives_it_no_goal_and_levitated_routes_it_again():
    from types import SimpleNamespace
    from test_windowed import GRAPH, INFEED, slow_driver
    from planar.windowed import WindowedTable
    sim = slow_driver(INFEED, 1.0)
    wt = WindowedTable(GRAPH, sim)
    wt.connect(list(INFEED))
    done = []
    assert wt.land(1, lambda ok, error, _: done.append(("landed", ok))) == ErrorID.NONE
    t = 0.0
    while not done and t < 5:
        t += 0.05
        sim.advance(t)
        wt.tick(t)
    assert done == [("landed", True)] and sim.read()[1].landed
    there = SimpleNamespace(x=0.42, y=0.42, rz=0.0)
    assert wt.submit(1, there, lambda *a: None) == ErrorID.XBOT_LANDED
    assert wt.levitate(1, lambda ok, error, _: done.append(("levitated", ok)), z=0.003) == ErrorID.NONE
    assert wt.land(1, lambda *a: None) == ErrorID.BUSY, "one at a time"
    while len(done) < 2 and t < 10:
        t += 0.05
        sim.advance(t)
        wt.tick(t)
    assert done[1] == ("levitated", True) and sim.read()[1].z == pytest.approx(0.003)
    assert wt.submit(1, there, lambda ok, error, _: done.append(("there", ok))) == ErrorID.NONE
    while len(done) < 3 and t < 40:
        t += 0.05
        sim.advance(t)
        wt.tick(t)
    assert done[2] == ("there", True) and not sim.collisions


def test_the_coordinator_never_pushes_a_landed_shuttle_aside_and_pushes_it_again_once_levitated():
    from test_coordinator import STRIP, Harness, c
    h = Harness(STRIP, {1: (*c(0, 0), 0.0), 2: (*c(3, 0), 0.0), 3: (*c(3, 1), 0.0)}, patience_s=5)
    h.coord.pin(3, True)
    landed = []
    with h.lock:
        assert h.coord.land(2, lambda ok, error, _: landed.append(ok)) == ErrorID.NONE
    assert h.run(5, lambda: landed == [True])
    assert h.send(2, *c(5, 0)) == ErrorID.XBOT_LANDED
    assert h.send(1, *c(7, 0)) == ErrorID.NONE
    assert h.run(20, h.done(1))
    ok, error, _ = h.results[1][0]
    assert not ok and error == ErrorID.BLOCKED, "the landed shuttle was not pushed aside"
    assert h.sim.at(2, *c(3, 0)) and h.sim.read()[2].landed
    with h.lock:
        assert h.coord.levitate(2, lambda ok, error, _: landed.append(ok)) == ErrorID.NONE
    assert h.run(5, lambda: landed == [True, True])
    assert h.send(1, *c(7, 0)) == ErrorID.NONE
    assert h.run(60, lambda: len(h.results[1]) == 2)
    assert h.results[1][1][0], "levitated, it makes way again"
    h.assert_no_collisions()


# --- the shuttle's skills: Land and Levitate(Z), beside MoveToPosition ---------------------------------------------

def test_a_shuttle_s_land_and_levitate_skills_set_it_down_and_lift_it_to_a_height_it_moves_only_lifted():
    from harness import Cell, c
    from planar.statemachines import SkillState
    cell = Cell({1: c(0, 0)})
    land, levitate = cell.s[1].skills["Land"], cell.s[1].skills["Levitate"]
    assert cell.s[1].occupation.occupy("A") == (True, ErrorID.NONE)
    cell.up()
    assert land.start("A", {}) == (True, ErrorID.NONE)
    assert cell.run(3, lambda: land.state == SkillState.SUCCEEDED) and land.results["Z"] == 0.0
    assert cell.run(2, lambda: land.state == SkillState.IDLE)
    assert cell.move(1, "A", *c(3, 0)) == (False, ErrorID.XBOT_LANDED)
    assert levitate.start("A", {"Z": 4.5}) == (False, ErrorID.OUT_OF_RANGE), "the S3's 4 mm at most"
    assert levitate.start("A", {"Z": 3.0}) == (True, ErrorID.NONE)
    assert cell.run(3, lambda: levitate.state == SkillState.SUCCEEDED) and levitate.results["Z"] == pytest.approx(3.0)
    assert cell.run(2, lambda: levitate.state == SkillState.IDLE)
    assert cell.move(1, "A", *c(3, 0)) == (True, ErrorID.NONE)
    assert cell.run(10, lambda: cell.skill(1).state == SkillState.SUCCEEDED)


def test_a_shuttle_lands_between_slots_and_stays_there_held_or_not_until_it_is_lifted():
    """A dock's place need not be a slot's centre: neither the landing (a held shuttle's running skill) nor a landed
    shuttle nobody holds is stepped back onto the lattice."""
    from harness import Cell, c
    from planar.statemachines import SkillState
    cell = Cell({1: c(0, 0)})
    land, levitate = cell.s[1].skills["Land"], cell.s[1].skills["Levitate"]
    assert cell.s[1].occupation.occupy("A") == (True, ErrorID.NONE)
    cell.up()
    x, y = c(2, 0)
    assert cell.move(1, "A", x + 60, y) == (True, ErrorID.NONE)
    assert cell.run(10, lambda: cell.skill(1).state == SkillState.SUCCEEDED)
    there = pytest.approx((x + 60) / 1000, abs=1e-4)
    for _ in range(2):
        assert land.start("A", {}) == (True, ErrorID.NONE)
        assert cell.run(3, lambda: land.state == SkillState.SUCCEEDED) and cell.x(1) == there
        assert cell.s[1].occupation.release("A") == (True, ErrorID.NONE)
        assert cell.run(3) and cell.x(1) == there and cell.sim.read()[1].landed and not cell.coord.agents[1].fault
        assert cell.s[1].occupation.occupy("B") == (True, ErrorID.NONE)
        assert levitate.start("B", {"Z": 1.0}) == (True, ErrorID.NONE)
        assert cell.run(3, lambda: levitate.state == SkillState.SUCCEEDED) and cell.x(1) == there
        assert cell.s[1].occupation.release("B") == (True, ErrorID.NONE)
        assert cell.s[1].occupation.occupy("A") == (True, ErrorID.NONE)
    assert cell.move(1, "A", *c(4, 0)) == (True, ErrorID.NONE)
    assert cell.run(10, lambda: cell.skill(1).state == SkillState.SUCCEEDED)
