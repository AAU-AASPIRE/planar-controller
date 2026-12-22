"""Landing and levitating an xbot on the simulated table (SimDriver): the driver's side of a product set down on
a module's support (a scale's pedestal under the filling needle) and lifted again."""

import pytest

from harness import SIM
from planar.driver import HOVER_Z_M, LAND_S, DriverError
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
    assert took == pytest.approx(LAND_S) and not d.read()[1].landed
    d.advance(LAND_S + took)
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

