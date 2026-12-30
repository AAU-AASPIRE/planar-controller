"""Weighing: the loads learned, what a weighing may be, and tools/weigh.py on the simulated table."""

import importlib.util
import math
import random
from pathlib import Path

import pytest

from planar.driver import DriverError
from planar.layout import Layout
from planar.sim_driver import SimDriver
from planar.weighing import BARE, Weighing, Weights

spec = importlib.util.spec_from_file_location("weigh_tool", Path(__file__).parent.parent / "tools" / "weigh.py")
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)
tool.SETTLE_S = 0.0


def learned(*rows, spread=0.0, readings=5):
    """Weights from (load, shuttle, grams)."""
    return Weights(Weighing(load, shuttle, grams, spread, readings, 0.2, "") for load, shuttle, grams in rows)


def test_a_load_learned_on_one_shuttle_is_named_on_another_with_its_own_bare_weight():
    """The bare weights differ by 20 g; the holder is named by what it adds."""
    weights = learned((BARE, 1, 100), (BARE, 3, 120), ("syringe", 1, 112), ("vial-18", 1, 104))
    answer = weights.identify(3, 132.1)
    assert (answer.loads, answer.holder, round(answer.grams, 1)) == (["syringe"], "syringe", 12.1)


def test_loads_too_close_are_all_named_and_the_holder_only_if_they_share_it():
    """A vial in its holder weighs what an empty syringe holder does: neither is chosen."""
    weights = learned((BARE, 1, 0), ("syringe", 1, 12.4), ("vial-18", 1, 4.5), ("vial-18+vial-18", 1, 12.6))
    both = weights.identify(1, 12.5)
    assert set(both.loads) == {"syringe", "vial-18+vial-18"} and both.holder is None
    assert both.fits("syringe") is None and both.fits("cartridge") is False
    assert [pair[:2] for pair in weights.confused()] == [("syringe", "vial-18+vial-18")]
    assert weights.identify(1, 4.5).fits("vial-18") is True


def test_the_holder_is_known_when_only_its_product_is_not():
    """Two loads of one holder within the tolerance: the holder is sure, what is in it is not."""
    weights = learned((BARE, 1, 0), ("syringe", 1, 50), ("syringe+syringe", 1, 50.2))
    answer = weights.identify(1, 50.1)
    assert len(answer.loads) == 2 and answer.fits("syringe") is True


def test_a_weight_never_learned_is_nothing_and_proves_no_holder():
    """Far from every load: no load, and no word on the holder (it may carry a product never learned)."""
    answer = learned((BARE, 1, 0), ("syringe", 1, 12)).identify(1, 30)
    assert answer.loads == [] and answer.holder is None and answer.fits("syringe") is None


def test_the_tolerance_grows_with_how_much_weighings_of_a_load_differ():
    """Readings alike in a row, 2 g apart from one weighing to the next: the 2 g count."""
    quiet = learned((BARE, 1, 0), ("syringe", 1, 12), spread=0.1)
    assert quiet.tolerance() == pytest.approx(0.2) and not quiet.repeated()
    apart = learned((BARE, 1, 0), ("syringe", 1, 11), ("syringe", 1, 13), spread=0.1)
    assert apart.tolerance() == pytest.approx(3 * 2 ** 0.5) and apart.repeated()


def test_shuttles_bare_weights_are_not_a_spread_of_the_scale():
    """Bare shuttles 20 g apart say nothing about how alike one shuttle's weighings are."""
    assert learned((BARE, 1, 0), (BARE, 1, 0.1), (BARE, 3, 20), (BARE, 3, 20.1)).tolerance() < 0.3


def test_a_shuttle_never_weighed_bare_is_refused_not_guessed():
    """Without its own bare weight a shuttle's load has no meaning."""
    with pytest.raises(ValueError, match="never weighed bare"):
        learned((BARE, 1, 0), ("syringe", 1, 12)).identify(4, 12)


class Table(SimDriver):
    """The simulated table with a scale of its own error; it counts its closes."""

    def __init__(self, error=0.05):
        """Three shuttles that weigh 5 g apart while bare."""
        super().__init__(Layout(cols=4, rows=3), {1: (0.06, 0.06), 3: (0.54, 0.06), 4: (0.54, 0.42)})
        for xb in self.xbots.values():
            xb.z = 0.003
        self.heights = []
        self.bare, self.error, self.closes = {1: 0.0, 3: 5.0, 4: -5.0}, random.Random(1), 0
        self.sigma = error
        self.put()

    def put(self, **loads):
        """Put grams on shuttles, s1=12; the others bare."""
        for xid, xb in self.xbots.items():
            xb.carries = (self.bare[xid] + loads.get(f"s{xid}", 0.0)) / 1000

    def read(self):
        """The simulated time goes on with every reading."""
        self.advance(self.now + 0.1)
        return super().read()

    def weigh(self, xid, seconds=0.2):
        """The weight with the scale's error."""
        self.heights.append(round(self.xbots[xid].z * 1000, 3))
        return super().weigh(xid, seconds) + self.error.gauss(0, self.sigma) / 1000

    def close(self):
        """Count it."""
        self.closes += 1


def test_the_tool_learns_names_and_checks_the_holder(tmp_path, capsys):
    """Bare, then holders, then the holders on other shuttles: named, and the wrong one said."""
    table, file = Table(), ["--file", str(tmp_path / "weights.json")]
    assert tool.main([*file, "learn", "bare=1,3,4"], table) == 0
    table.put(s1=12, s3=20, s4=4.5)
    assert tool.main([*file, "learn", "syringe=1", "cartridge=3", "vial-18=4"], table) == 0
    assert tool.main([*file, "table"]) == 0
    assert "every load is told from every other" in capsys.readouterr().out
    table.put(s1=20, s3=12, s4=12)
    assert tool.main([*file, "identify", "--shuttles", "3", "4", "--holder", "syringe"], table) == 0
    assert tool.main([*file, "identify", "--shuttles", "1", "--holder", "syringe"], table) == 1
    assert "cartridge: NOT the syringe holder" in capsys.readouterr().out
    assert tool.main([*file, "noise", "--shuttles", "1", "--seconds", "0.5", "1"], table) == 0
    assert table.closes == 5, "closed after every command"


def test_the_tool_stops_at_a_shuttle_on_the_table_and_keeps_what_it_learned(tmp_path):
    """Shuttle 3 is landed: shuttle 1's weighing stays in the file, the table is closed."""
    table, path = Table(), tmp_path / "weights.json"
    table.xbots[3].landed = True
    table.connect = lambda: None
    with pytest.raises(SystemExit, match="does not float at rest"):
        tool.main(["--file", str(path), "learn", "bare=1,3"], table)
    assert [w.shuttle for w in Weights.load(path).weighings] == [1] and table.closes == 1


def test_identify_asks_for_the_bare_weight_before_it_touches_the_table(tmp_path):
    """No bare weight learned: refused before connecting."""
    table = Table()
    with pytest.raises(SystemExit, match="never weighed bare"):
        tool.main(["--file", str(tmp_path / "none.json"), "identify", "--shuttles", "1"], table)
    assert table.closes == 0


def test_a_load_without_a_shuttle_is_refused():
    """``syringe`` alone, or without a name."""
    for text in ("syringe", "=1", "syringe=a"):
        with pytest.raises(SystemExit):
            tool.main(["learn", text], Table())


def test_the_simulated_xbot_weighs_only_at_rest_in_the_air():
    """Landed: refused, as the PMC driver does."""
    table = Table()
    table.xbots[1].landed = True
    with pytest.raises(DriverError):
        table.weigh(1)


def test_it_weighs_at_1_mm_and_goes_back_to_its_height(tmp_path):
    """The shuttles float at 3 mm for the robots: 1 mm only while they weigh."""
    table = Table()
    assert tool.main(["--file", str(tmp_path / "w.json"), "learn", "-n", "2", "bare=1"], table) == 0
    assert table.heights == [1.0, 1.0] and table.xbots[1].z == pytest.approx(0.003)
    assert Weights.load(tmp_path / "w.json").weighings[0].z == pytest.approx(1.0)


def test_a_failed_weighing_still_puts_the_height_back(tmp_path):
    """The PMC refuses the weighing: the shuttle is sent back to 3 mm."""
    table = Table()

    def refuse(xid, seconds):
        """As the PMC's timeout."""
        raise DriverError("XBOT_WEIGHING_TIMEOUT")
    table.weigh = refuse
    with pytest.raises(SystemExit, match="TIMEOUT"):
        tool.main(["--file", str(tmp_path / "w.json"), "learn", "bare=1"], table)
    assert table.commands[-1][1:] == (1, "levitate", pytest.approx(0.003))


def test_off_a_corner_or_turned_it_weighs_only_if_told(tmp_path):
    """On the flyway's middle and at 90 degrees, where the robots have it: refused, unless --anywhere."""
    table, file = Table(), ["--file", str(tmp_path / "w.json")]
    table.xbots[1].x = table.xbots[1].y = 0.12
    table.xbots[1].rz = math.pi / 2
    with pytest.raises(SystemExit, match="60.0 mm from a corner of its flyway and turned by 90.0"):
        tool.main([*file, "learn", "bare=1"], table)
    assert table.heights == []
    assert tool.main([*file, "learn", "--anywhere", "-n", "1", "bare=1"], table) == 0


def test_bring_turns_on_the_middle_and_stops_at_the_corner_and_goes_back():
    """There and back again: the corner at 0 degrees, the middle at 90."""
    table = Table()
    table.xbots[1].x = table.xbots[1].y = 0.12
    table.xbots[1].rz = math.pi / 2
    assert tool.main(["bring", "--shuttles", "1", "--to", "ne"], table) == 0
    xb = table.xbots[1]
    assert (xb.x, xb.y, xb.rz) == pytest.approx((0.18, 0.18, 0.0), abs=1e-6)
    assert tool.main(["bring", "--shuttles", "1", "--to", "centre", "--rz", "90"], table) == 0
    assert (xb.x, xb.y, xb.rz) == pytest.approx((0.12, 0.12, math.pi / 2), abs=1e-6)


def test_bring_does_not_start_near_another_shuttle():
    """Another in the next flyway's near corner: refused before anything moves."""
    table = Table()
    table.xbots[3].x, table.xbots[3].y = 0.30, 0.18
    before = len(table.commands)
    with pytest.raises(SystemExit, match="shuttle 3 is .* mm from shuttle 1's way"):
        tool.main(["bring", "--shuttles", "1", "--to", "ne"], table)
    assert len(table.commands) == before


def test_a_holder_can_be_the_reference():
    """Shuttles without a holder shake at 1 mm: every weight then counts from the syringe holder's."""
    weights = Weights(learned(("syringe", 1, 110), ("syringe", 3, 115), ("vial-18", 1, 102)).weighings, "syringe")
    assert weights.identify(3, 107).loads == ["vial-18"] and weights.identify(3, 115).loads == ["syringe"]
