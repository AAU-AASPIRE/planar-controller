"""The route layout made from where the stations are (planar.autolayout): docks at the points, a queue and waiting
places in nobody's way, and what is not good about a layout said in plain words."""
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from planar.autolayout import assess, lay_out, main, standing
from planar.layout import Layout
from planar.lines import LineError
from planar.planned import RouteGraph, layout_of
from planar.sim_driver import SimDriver
from planar.windowed import WindowedTable

ROUTES = Path(__file__).resolve().parent.parent / "config" / "routes"
TABLE = Layout(3, 4)
# The lab on 22 Dec 2026: Stoppering at W2, Filling at N2, Stoppering2 at E3, Capping at N1; the robots' corners
LAB = {"Infeed": (120, 120, None), "Outfeed": (600, 120, None), "Stoppering": (60, 360, 90), "Filling": (360, 900, 0),
       "Stoppering2": (660, 600, -90), "Capping": (120, 900, 0)}


def graph(laid):
    return RouteGraph(layout_of(laid.spec), laid.spec)


@pytest.mark.parametrize("shuttles", [1, 3, 6])
def test_the_lab_as_it_stands_gets_a_layout_in_which_nobody_is_in_the_way(shuttles):
    laid = lay_out(TABLE, LAB, shuttles)
    stations = laid.spec["stations"]
    assert {n: tuple(st["dock"]) for n, st in stations.items()} == LAB          # the docks are the modules' points
    assert "queue" not in stations["Infeed"] and len(laid.spec["buffers"]) >= 1  # they wait anywhere, in any order,
    assert len(standing(laid.spec)) >= shuttles                                 # and all of them fit at the start
    assert laid.left_out == {} and laid.problems == [] and assess(graph(laid), shuttles) == []


@pytest.mark.parametrize("place, dock", {"W2": (60, 360, 90), "W3": (60, 600, 90), "N1": (120, 900, 0), "N2": (360, 900, 0),
                                         "E2": (660, 360, -90), "E3": (660, 600, -90)}.items())
def test_a_module_is_reached_at_each_of_the_six_places(place, dock):
    laid = lay_out(TABLE, {"Infeed": LAB["Infeed"], "Outfeed": LAB["Outfeed"], "Module": dock})
    assert laid.left_out == {} and not any("no way" in p for p in laid.problems), (place, laid.problems)
    assert graph(laid).travel("D:Infeed", "D:Module", station="Module") < math.inf


def test_the_same_stations_always_give_the_same_layout():
    assert lay_out(TABLE, LAB).spec == lay_out(TABLE, LAB).spec


def test_a_station_that_cannot_be_served_is_left_out_and_why_is_said():
    laid = lay_out(TABLE, {**LAB, "Beside": (60, 300, 90), "Robot": (-370, 120, None)})
    assert set(laid.spec["stations"]) == set(LAB)
    assert "same flyway as Stoppering's" in laid.left_out["Beside"]
    assert "not on the table" in laid.left_out["Robot"]
    with pytest.raises(LineError, match="no Infeed on the table: its point"):
        lay_out(TABLE, {**LAB, "Infeed": (-370, 120, None)})


def test_a_flyway_missing_from_the_table_is_gone_round_or_what_it_blocks_is_said():
    laid = lay_out(Layout(3, 4, holes=frozenset({(1, 2)})), LAB)
    assert laid.spec["table"]["holes"] == [[1, 2]] and laid.problems == []
    laid = lay_out(Layout(3, 4, holes=frozenset({(1, 1)})), LAB)       # one corridor left past the Infeed: kept clear
    assert laid.problems and all(p.endswith("a shuttle waits until Stoppering is free") for p in laid.problems)


def test_a_shuttle_gets_away_again_from_every_waiting_place():
    # (with a queue for four beside it, the flyway beside Stoppering2 was closed off: nobody drives over a queue's places)
    laid = lay_out(TABLE, {"Infeed": LAB["Infeed"], "Outfeed": LAB["Outfeed"], "Stoppering": (360, 900, 0),
                           "Capping": (120, 840, 0), "Filling": (660, 360, -90), "Inspection": (600, 600, -90),
                           "Stoppering2": (60, 600, 90)}, 4)
    assert len(laid.spec["buffers"]) >= 3 and not any("waiting place at" in p for p in laid.problems)
    laid.spec["buffers"] = [[60, 300]]
    laid.spec["stations"]["Infeed"]["queue"] = [[180, 300], [180, 420], [300, 420]]
    assert any(p.startswith("from the waiting place at (60, 300) mm there is no way to Capping, Filling")
               for p in assess(graph(laid), 4))


def test_a_hand_made_layout_is_assessed_too():
    """lab-places of 21 Dec: a shuttle at the Infeed gets out only while the dock beside it is free."""
    spec = json.loads((ROUTES / "lab-places.json").read_text(encoding="utf-8"))
    assert any(p.startswith("from Infeed to Capping") and "waits until" in p for p in assess(
        RouteGraph(layout_of(spec), spec), 3))
    spec = json.loads((ROUTES / "lab.json").read_text(encoding="utf-8"))
    assert assess(RouteGraph(layout_of(spec), spec), 3) == []


def test_from_the_command_line(tmp_path, capsys):
    given, out = tmp_path / "stations.json", tmp_path / "layout.json"
    given.write_text(json.dumps({"table": {"cols": 3, "rows": 4}, "stations": LAB}), encoding="utf-8")
    assert main([str(given), "--out", str(out)]) == 0
    assert "good:" in capsys.readouterr().out
    assert main(["--check", str(out)]) == 0


# The table takes a new layout while it runs --------------------------------------------------------------------

def test_a_running_table_stops_takes_the_new_layout_and_goes_on():
    """Stoppering2 moved from E3 to W3 while a shuttle is on its way: halted, the graph changed, sent to the new dock."""
    before, after = graph(lay_out(TABLE, LAB)), graph(lay_out(TABLE, {**LAB, "Stoppering2": (60, 600, 90)}))
    sim = SimDriver(before.layout, {1: (0.12, 0.12, 0.0), 2: (0.42, 0.18, 0.0)})
    table = WindowedTable(before, sim)
    table.connect([1, 2])
    done, t = {}, 0.0

    def go(xid, station, g):
        p = g.places[g.stations[station].dock]
        table.submit(xid, SimpleNamespace(x=p.x, y=p.y, rz=0.0), lambda ok, error, _: done.setdefault((xid, station), ok))

    def run(until, limit):
        nonlocal t
        end = t + limit
        while t < end and not until():
            t += 0.05
            sim.advance(t)
            table.tick(t)
        return until()
    go(1, "Filling", before)
    run(lambda: False, 1.0)
    with pytest.raises(ValueError, match="moving"):
        table.lay_out(after)
    table.halt(t)
    assert run(lambda: table.still, 5.0) and done == {}
    here = sim.read()[1]
    assert after.place_at(here.x, here.y) is not None          # (a slot of both here; the port sees to it)
    table.lay_out(after)
    go(1, "Stoppering2", after)
    assert run(lambda: (1, "Stoppering2") in done, 30.0) and done[(1, "Stoppering2")]
    r = sim.read()[1]
    assert (round(r.x, 3), round(r.y, 3)) == (0.06, 0.6) and sim.collisions == []
