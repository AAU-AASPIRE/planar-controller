"""The route layout made from where the stations are (planar.autolayout): docks at the points, a queue and waiting
places in nobody's way, and what is not good about a layout said in plain words."""
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from planar.autolayout import _Ways, assess, lay_out, main, picture, ready_places, standing
from planar.layout import Layout
from planar.lines import LineError
from planar.planned import Planner, Request, Reservations, RouteGraph, Visit, layout_of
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


def test_a_station_two_others_shut_in_is_not_laid_out_and_the_first_given_stays():
    """N1 between W3 and N2, modules that reach 60 and 120 mm: nobody drives over their docks, so none gets to N1's (a
    simulated line kept it, and its first vial waited at the Infeed for ever: 24 Dec 2026)."""
    ends = {"Infeed": LAB["Infeed"], "Outfeed": LAB["Outfeed"]}
    corner, beside = (120, 900, 0), {"Capping": (120, 600, 90), "Inspection": (360, 840, 0)}
    laid = lay_out(TABLE, {**ends, **beside, "Filling": corner}, 1)
    assert set(laid.spec["stations"]) == {*ends, *beside} and laid.problems == []
    assert laid.left_out["Filling"].startswith("shut in by Capping and Inspection: ")
    laid = lay_out(TABLE, {**ends, "Filling": corner, **beside}, 1)               # there first: the last one is left out
    assert set(laid.spec["stations"]) == {*ends, "Filling", "Capping"}
    assert laid.left_out == {"Inspection": "it would shut Filling in: no shuttle could get there or leave"}


def test_too_many_shuttles_for_the_table_are_said_to_be():
    stations = {**LAB, "Reject": (600, 840, None), "Filling": (60, 600, 90), "Stoppering": (360, 900, 0),
                "Capping": (120, 360, 90), "Stoppering2": (600, 600, -90), "Inspection": (600, 360, -90)}
    stations.pop("Infeed")
    with pytest.raises(LineError, match="no room on the table for 7 shuttles"):
        lay_out(TABLE, {"Infeed": LAB["Infeed"], **stations, "Inspection2": (120, 840, 0)}, 7)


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


def test_a_shuttle_does_not_leave_a_dock_into_a_corner_it_only_gets_out_of_over_that_dock():
    """Found in simulation, 24 Dec 2026: with Capping at N2 and Inspection at E3 the top right corner is reached over their two
    docks only. While the ways down were taken a shuttle left Inspection into it, to come back over the dock; routed again
    on the way it was no longer Inspection's, had no way out, and the line stood still."""
    g = graph(lay_out(TABLE, {**{n: LAB[n] for n in ("Infeed", "Outfeed")}, "Stoppering": (60, 360, 90), "Capping": (360, 840, 0),
                              "Filling": (120, 900, 0), "Inspection": (600, 600, -90), "Stoppering 2": (660, 360, -90)}, 4))
    slot = {(round(p.x * 1000), round(p.y * 1000)): n for n, p in g.places.items() if p.kind == "slot"}
    res = Reservations()
    for way in ((420, 540), (420, 660), (540, 420)):                    # the ways down taken for 6 s, and the dock
        res.add(9, g.places[slot[way]].cells, 0.0, 6.0)                 # itself wanted after 3 s
    res.add(9, g.places["D:Inspection"].cells, 3.0, 6.0)
    ask = Request(1, 0, "D:Inspection", -90.0, [], end="Outfeed")
    assert Planner(g)._route(ask, res, "D:Outfeed") is None             # it stands; the other one's way is planned again
    route = Planner(g)._route(ask, Reservations(), "D:Outfeed")
    assert route is not None and slot[660, 780] not in [s.to for s in route.steps]


def test_no_waiting_place_is_in_the_way_from_the_queue_onto_the_dock():
    """Found in simulation, 24 Dec 2026: with six shuttles the Infeed gets a queue of one place, off the dock's corner; the way
    from it onto the dock is a diagonal, and a waiting place beside it was grazed: the first shuttle there shut the Infeed."""
    stations = {**{n: LAB[n] for n in ("Infeed", "Outfeed")}, "Stoppering": (120, 900, 0), "Capping": (120, 600, 90),
                "Filling": (60, 360, 90), "Inspection": (600, 600, -90), "Stoppering 2": (360, 900, 0)}
    laid = lay_out(TABLE, stations, 6)
    assert not any("queue" in p and "in the way" in p for p in laid.problems)
    laid.spec["stations"]["Infeed"]["queue"], laid.spec["buffers"] = [[420, 180]], [[420, 60]]
    assert "the waiting place at (420, 60) mm is in the way of the Infeed's queue" in assess(graph(laid), 6)


@pytest.mark.parametrize("point", [(690, 420), (60, 660), (360, 480)])
def test_a_place_for_service_is_near_its_point_nobody_waits_there_and_a_shuttle_on_it_shuts_no_way(point):
    laid = lay_out(TABLE, LAB, 3, service=point)
    there = laid.spec["service"]
    assert math.dist(there, point) <= 180 and there not in standing(laid.spec)
    assert laid.problems == [] and "+" in picture(graph(laid)) and graph(laid).service is not None
    assert "service" not in lay_out(TABLE, LAB, 3).spec


def test_a_station_has_a_ready_place_beside_its_dock_where_a_shuttle_shuts_nobody_s_way():
    g = graph(lay_out(TABLE, LAB, 6))
    ready, ways = ready_places(g), _Ways(g)
    assert set(ready) == {"Stoppering", "Filling", "Stoppering2", "Capping"}            # not the ends: turned any way there
    docks = [st.dock for st in g.stations.values()]
    for station, place in ready.items():
        p, dock = g.places[place], g.places[g.stations[station].dock]
        assert math.dist((p.x, p.y), (dock.x, dock.y)) <= 0.31 and not p.cells & dock.cells
        for a in g.stations:                                # with a shuttle there, still a way from every station to every other
            assert set(ways.trips(a, ways.taken([*docks, place]))) == set(g.stations) - {a}, (station, a)
    x, y = (round(1000 * v) for v in (g.places[ready["Filling"]].x, g.places[ready["Filling"]].y))
    assert (x, y) == (540, 900)                             # along the edge: straight in once the dock is free


def test_two_docks_with_nothing_between_them_have_a_direct_way():
    line = {**LAB, "Inspection": (600, 360, -90), "Capping": (120, 840, 0)}
    g = graph(lay_out(TABLE, line, 3))
    straight = {(a.station, g.places[e.to].station) for a in g.places.values() if a.kind == "dock"
                for e in g.out[a.name] if g.places[e.to].kind == "dock"}
    assert ("Inspection", "Outfeed") in straight and ("Outfeed", "Inspection") in straight
    assert ("Stoppering2", "Outfeed") not in straight                       # over Inspection's dock, and too far
    start = g.places[g.stations["Inspection"].dock]
    route = Planner(g).route(Request(0, 0, start.name, -90, [Visit("Outfeed", 0.0, hold=False)]), Reservations())
    assert [s.to for s in route.steps if s.kind == "move"] == [g.stations["Outfeed"].dock]
    # the waiting places are chosen as if there were none: all the ways are still there with every other dock taken
    without = {n: {**st, "exit": [p for p in st["exit"] if p not in [list(d[:2]) for d in line.values()]]}
               for n, st in lay_out(TABLE, line, 3).spec["stations"].items()}
    assert assess(RouteGraph(TABLE, {**lay_out(TABLE, line, 3).spec, "stations": without}), 3) == assess(g, 3)


def test_a_shuttle_turns_in_the_dock_it_leaves_where_the_table_turns_one():
    line = {**LAB, "Capping": (120, 600, 90), "Filling": (60, 360, 90), "Stoppering": (660, 360, -90),
            "Stoppering2": (360, 900, 0), "Inspection": (120, 840, 0)}              # shut in behind Stoppering2, but for Capping
    g = graph(lay_out(TABLE, line, 3))
    dock = {n: st.dock for n, st in g.stations.items()}
    def way(taken):
        res = Reservations()
        res.add(9, taken, 0.0, math.inf, static=True)
        route = Planner(g).route(Request(0, 0, dock["Capping"], 90, [Visit("Inspection", 0.0, hold=False)]), res)
        return route and [(s.kind, s.frm, s.to) for s in route.steps if s.kind in ("move", "turn")]
    straight = [("turn", dock["Capping"], dock["Capping"]), ("move", dock["Capping"], dock["Inspection"])]
    assert way([]) == straight and way(g.places[dock["Stoppering2"]].cells) == straight
    beside = g.turns[dock["Capping"]] - g.places[dock["Capping"]].cells
    assert beside and straight[0] not in (way(beside) or [])                # another in the square it would sweep


def change(second, delay, first=(0.36, 0.90, 0.0), goes=("Stoppering", 90), limit=12.0):
    """1 leaves Filling's dock for ``goes``, 2 waits at Filling's ready place for that dock, and 3 is sent on its way after
    ``delay`` s: when each got there, and the places 2 was sent to."""
    g = graph(lay_out(TABLE, {**LAB, "Capping": (120, 840, 0)}, 6))
    at = g.places[ready_places(g)["Filling"]]
    sim = SimDriver(g.layout, {1: first, 2: (at.x, at.y, 0.0), 3: second[0]})
    wt, there = WindowedTable(g, sim, stable_s=0.5), {}
    wt.connect([1, 2, 3])
    wt.priority = lambda x: (3, 1, 2).index(x)
    def send(x, station, rz):
        d = g.places[g.stations[station].dock]
        wt.submit(x, SimpleNamespace(x=d.x, y=d.y, rz=math.radians(rz)), lambda ok, e, _: there.setdefault(x, round(sim.now, 2)))
    send(1, *goes)
    send(2, "Filling", 0)
    for k in range(1, int(limit / 0.05)):
        if k == round(delay / 0.05) + 1:
            send(3, *second[1])
        sim.advance(k * 0.05)
        wt.tick(k * 0.05)
    assert sim.collisions == []
    return there, [(c[3], c[4]) for c in sim.commands if c[1] == 2 and c[2] == "move"]


def test_the_next_shuttle_is_in_the_dock_two_seconds_after_the_one_before_sets_off():
    """The one leaving has a long run ahead: the one waiting goes as soon as the dock is free, before that run is sent (no
    move goes into the trail of another's, and it reaches back a shuttle's length)."""
    there, _ = change(((0.60, 0.12, 0.0), ("Outfeed", 0)), 0.0)
    assert there[2] <= 2.0


@pytest.mark.parametrize("x, delay", [(0.30, 0.6), (0.30, 0.9), (0.30, 1.6), (0.30, 1.8), (0.42, 1.15), (0.42, 1.2)])
def test_a_shuttle_on_its_way_into_a_dock_does_not_come_out_again_for_one_passing(x, delay):
    there, sent = change(((x, 0.54, 0.0), ("Capping", 0)), delay)
    assert set(there) == {1, 2, 3} and len(sent) == 1, sent


def test_a_service_point_with_no_free_place_near_it_is_said_and_the_line_is_laid_out_without():
    laid = lay_out(TABLE, LAB, 3, service=(-400, 500))
    assert "service" not in laid.spec and laid.problems == ["no free place for a shuttle near the service point (-400, 500) mm"]
    assert laid.spec["buffers"] == lay_out(TABLE, LAB, 3).spec["buffers"]
    with pytest.raises(LineError, match="service: .* is not a free slot"):
        RouteGraph(TABLE, {**laid.spec, "service": laid.spec["buffers"][0]})
