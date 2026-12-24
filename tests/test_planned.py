"""Planned mode (planar.planned) on the lab's table: the route graph's rules, plans routed in priority order
around each other in space and time, executed by dependencies on the simulated driver, re-planned when a
station is late and when a unit is rerouted."""
import itertools
import json
import math
import random
from pathlib import Path

import pytest

from planar.layout import Layout
from planar.lines import LineError
from planar.planned import (Order, PlannedTable, Planner, Request, RouteGraph, Visit, conflicts)
from planar.sim_driver import SimDriver

ROOT = Path(__file__).resolve().parent.parent
LAB = Layout(cols=3, rows=4, holes=frozenset({(2, 3)}))
# the lab's table as a layout of lanes only (the lane rules; the line's own layouts are free)
SPEC = json.loads((ROOT / "tests" / "lab-lanes.json").read_text(encoding="utf-8"))
STARTS = [(60, 180), (60, 60), (180, 60), (300, 60), (420, 60)]     # the Infeed's dock and queue
STOPS = ["Stoppering", "Stoppering2", "Stoppering", "Stoppering2", "Stoppering"]   # two: the slowest step


def graph(**changes):
    spec = json.loads(json.dumps(SPEC))
    spec.update(changes)
    return RouteGraph(LAB, spec)


def vial(k, stop=None):
    return [Visit("Infeed", 2.0), Visit("Filling", 8.0), Visit(stop or STOPS[k], 16.0), Visit("Capping", 3.0),
            Visit("Inspection", 2.0), Visit("Outfeed", 2.0, hold=False)]


def requests(g, n=5):
    return [Request(k + 1, k, g.place_at(x / 1000, y / 1000), 0.0, vial(k), end="Infeed")
            for k, (x, y) in enumerate(STARTS[:n])]


class Line:
    """The table in planned mode on the simulated driver; the stations send go after their step's time
    (times slow for a filler: slower than booked)."""

    def __init__(self, n=5, slow=1.0, seed=1):
        self.g = graph()
        self.sim = SimDriver(LAB, {k + 1: (x / 1000, y / 1000, 0.0) for k, (x, y) in enumerate(STARTS[:n])})
        self.table = PlannedTable(self.g, self.sim)
        for k in range(n):
            self.table.orders[k + 1] = Order(k + 1, k, vial(k), "Infeed")
        self.rng = random.Random(seed)
        self.slow = slow
        self.took = {}
        self.t = 0.0
        self.table.replan(0.0)
        self.planned = {x: self.table.schedule(x) for x in self.table.timelines}
        self.positions = []
        self.hooks = []

    def run(self, seconds=200):
        while self.t < seconds:
            self.t += 0.02
            self.sim.advance(self.t)
            self.table.tick(self.t)
            for xid, track in self.table.executor.tracks.items():
                s = self.table.executor.current(xid)
                if s is not None and s.kind == "dwell" and track.dwell_since is not None and s.visit.hold and not track.go:
                    slow = self.slow if s.visit.station.startswith("Fill") else 1.0
                    need = self.took.setdefault(s.visit.id, s.visit.duration * slow * self.rng.uniform(0.9, 1.1))
                    if self.t - track.dwell_since >= need:
                        self.table.go(xid, self.t)
            for hook in list(self.hooks):
                hook(self)
            if self.table.executor.finished():
                return True
        return False

    def events(self, xid, what=None):
        return [(t, w, d) for t, x, w, d in self.table.events if x == xid and (what is None or w == what)]


# --- the graph -----------------------------------------------------------------------------------

def test_the_lab_graph_has_its_stations_queues_and_turn_spots():
    g = graph()
    assert set(g.stations) == {"Infeed", "Filling", "Stoppering2", "Stoppering", "Capping", "Inspection", "Outfeed"}
    assert g.stations["Stoppering"].queue == ("Q:Stoppering:1", "Q:Stoppering:2", "Q:Stoppering:3")
    spots = [p for p in g.places.values() if p.kind == "spot"]
    assert len(spots) == 2 and all(len(p.cells) == 4 for p in spots)           # a turn takes the whole flyway
    # a queue is joined only at its tail, and only moves forward to the dock
    into = {e.frm for edges in g.out.values() for e in edges if e.to == "Q:Stoppering:1"}
    assert into == {"Q:Stoppering:2"}
    assert {e.to for e in g.out["Q:Stoppering:1"]} == {"D:Stoppering"}
    # off the ring only by the stations' entries and exits, and the turn spots; the fillers side by side, a
    # flyway each
    assert {e.to for e in g.out["1,2"]} == {"1,3", "D:Filling", "T:360,360"}
    assert {e.to for e in g.out["1,4"]} == {"1,5", "D:Stoppering2", "T:360,600"}
    assert {e.to for e in g.out["1,5"]} == {"1,6", "Q:Stoppering:3", "T:360,600"}


@pytest.mark.parametrize("change, message", [
    ({"turnSpots": [[240, 360]]}, "not a flyway's centre"),
    ({"stations": {**SPEC["stations"], "Filling": {**SPEC["stations"]["Filling"], "dock": [180, 540, 90]}}}, "on a lane"),
    ({"stations": {**SPEC["stations"], "Filling": {**SPEC["stations"]["Filling"], "queue": [[180, 420]]}}}, "on a lane"),
])
def test_a_layout_against_the_rules_is_refused(change, message):
    with pytest.raises(LineError, match=message):
        graph(**change)


# --- planning ------------------------------------------------------------------------------------

def test_plans_routed_alone_collide_and_routed_in_priority_order_do_not():
    g = graph()
    planner = Planner(g)
    alone, failed = planner.plan(requests(g), alone=True)
    assert not failed
    assert any(conflicts(a, b) for a, b in itertools.combinations(alone.values(), 2))
    together, failed = planner.plan(requests(g))
    assert not failed and len(together) == 5
    assert not [c for a, b in itertools.combinations(together.values(), 2) for c in conflicts(a, b)]
    # the top priority's route is the one it has alone (the others give way)
    assert [s.t1 for s in together[1].steps[:-1]] == pytest.approx([s.t1 for s in alone[1].steps[:-1]])


def test_turns_only_on_turn_spots_and_queues_first_come_first_served():
    g = graph()
    together, _ = Planner(g).plan(requests(g))
    for tl in together.values():
        for k, s in enumerate(tl.steps):
            if s.kind == "turn":
                assert g.places[s.frm].kind == "spot"
            if s.kind == "move" and g.places[s.to].kind == "queue":
                assert g.places[s.frm].kind == "queue" or s.to == g.stations[g.places[s.to].station].queue[-1]
        for v, _, _, _ in tl.visits():         # at the dock with the station's orientation
            dwell = next(s for s in tl.steps if s.kind == "dwell" and s.visit is v)
            want = g.stations[v.station].rz
            assert want is None or dwell.rz % 360 == want % 360        # (None: the Infeed, the Outfeed: any)
    for name, st in g.stations.items():
        tail = st.queue[-1] if st.queue else st.dock
        joined = sorted((s.t1, tl.xid) for tl in together.values() for s in tl.steps if s.kind == "move" and s.to == tail
                        and name != "Infeed")
        served = sorted((s.t0, tl.xid) for tl in together.values() for s in tl.steps if s.kind == "dwell" and s.visit.station == name
                        and name != "Infeed")
        assert [x for _, x in joined] == [x for _, x in served]


def test_a_higher_priority_goes_first_at_a_shared_station():
    g = graph()

    def at_filling(priorities):
        """{xid: when its Filling starts}: unit 1 from the Infeed's dock, unit 2 already near the Filling
        (on the ring, turned to it)."""
        reqs = [Request(1, priorities[0], "D:Infeed", 0.0, [Visit("Infeed", 1.0), Visit("Filling", 5.0),
                                                          Visit("Outfeed", 1.0, hold=False)], end="Infeed"),
                Request(2, priorities[1], "1,1", 90.0, [Visit("Filling", 5.0), Visit("Outfeed", 1.0, hold=False)],
                        end="Infeed")]
        out, failed = Planner(g).plan(reqs)
        assert not failed
        return {x: next(b for v, a, b, c in out[x].visits() if v.station == "Filling") for x in out}
    near_first = at_filling((1, 0))
    assert near_first[2] < near_first[1]
    # unit 1 above: unit 2, nearer, gives way and is filled after it
    far_first = at_filling((0, 1))
    assert far_first[1] < far_first[2] and far_first[1] < near_first[1]


def test_in_a_queue_first_come_first_served_whatever_the_priority():
    """The unit behind in the Infeed's queue, though above, is routed after the one ahead of it: routed
    first, it would be routed through the one ahead, which can leave the queue only forward."""
    g = graph()
    visits = lambda: [Visit("Infeed", 1.0), Visit("Filling", 5.0), Visit("Outfeed", 1.0, hold=False)]
    reqs = [Request(1, 1, "D:Infeed", 0.0, visits(), end="Infeed"),
            Request(2, 0, "Q:Infeed:1", 0.0, visits(), end="Infeed"),
            Request(3, 2, "Q:Infeed:2", 0.0, visits(), end="Infeed")]
    out, failed = Planner(g).plan(reqs)
    assert not failed
    at = lambda x, name: next(b for v, a, b, c in out[x].visits() if v.station == name)
    assert at(1, "Infeed") < at(2, "Infeed") < at(3, "Infeed")
    assert at(1, "Filling") < at(2, "Filling") < at(3, "Filling")
    assert not [c for a, b in itertools.combinations(out.values(), 2) for c in conflicts(a, b)]


def test_one_coming_back_joins_the_end_queue_behind_the_shuttles_parked_there():
    """Shuttles with nothing to do stand in the Infeed's queue; one coming back from the Outfeed ends
    behind them, and a parked one moves up only to behind where the one parked ahead of it stands (further
    at a later plan)."""
    g = graph()
    reqs = [Request(1, 0, "D:Outfeed", 0.0, [], end="Infeed"),
            Request(2, 1, "Q:Infeed:2", 0.0, [], end="Infeed"),
            Request(3, 2, "Q:Infeed:3", 0.0, [], end="Infeed")]
    out, failed = Planner(g).plan(reqs)
    assert not failed
    ends = {x: tl.steps[-1].to for x, tl in out.items()}
    assert ends == {1: "Q:Infeed:4", 2: "D:Infeed", 3: "Q:Infeed:3"}


# --- executing -----------------------------------------------------------------------------------

def test_executed_on_the_simulated_table_by_dependencies_without_a_collision():
    line = Line()
    assert line.run()
    assert line.sim.collisions == []
    assert line.table.replans == 1                       # as planned: no re-plan needed
    for xid in range(1, 6):
        assert [d for _, _, d in line.events(xid, "arrived")] == \
            ["Infeed", "Filling", STOPS[xid - 1], "Capping", "Inspection", "Outfeed"]
        # it left a station only after the product agent's go (the Outfeed: not held)
        gone = [t for t, _, _ in line.events(xid, "go")]
        left = [t for t, _, d in line.events(xid, "left") if d != "Outfeed"]
        assert len(gone) == len(left) and all(g <= l for g, l in zip(gone, left))
        # and about when the table said it would get there: the stations' times vary by 10 % (seen: at
        # most 1.7 s late at the sixth station)
        arrived = [t for t, _, _ in line.events(xid, "arrived")]
        assert all(abs(a - p[1]) < 2.5 for a, p in zip(arrived, line.planned[xid]))
    turns = {round(abs(rz) * 180 / 3.141592653589793) for _, rz in line.sim.turns}
    assert turns == {90}


def test_a_station_slower_than_booked_makes_the_table_re_plan_and_all_still_get_through():
    line = Line(slow=1.8, seed=3)
    assert line.run()
    assert line.sim.collisions == []
    assert line.table.replans > 2 and not line.table.failed
    assert any(w == "late" for _, _, w, _ in line.table.events)


def test_a_unit_rerouted_after_a_failed_step_goes_straight_to_the_outfeed():
    line = Line()

    def fail_at_filling(line):
        track = line.table.executor.tracks[3]
        s = line.table.executor.current(3)
        if s is not None and s.kind == "dwell" and s.visit.station == "Filling" and track.dwell_since is not None \
                and line.t - track.dwell_since > 2.0:
            line.hooks.clear()
            line.table.reroute(3, [Visit("Outfeed", 2.0, hold=False)], line.t)
    line.hooks.append(fail_at_filling)
    assert line.run()
    assert line.sim.collisions == []
    assert [d for _, _, d in line.events(3, "arrived")] == ["Infeed", "Filling", "Outfeed"]
    for xid in (1, 2, 4, 5):
        assert [d for _, _, d in line.events(xid, "arrived")][-1] == "Outfeed"


def test_a_route_layout_says_its_table_and_is_refused_on_another():
    from planar.planned import layout_of, table_of
    variants = sorted(p.stem for p in (ROOT / "config" / "routes").glob("*.json"))
    assert len(variants) >= 13
    for name in variants:
        spec = json.loads((ROOT / "config" / "routes" / f"{name}.json").read_text(encoding="utf-8"))
        RouteGraph(layout_of(spec), spec)                       # fits the table it says
    holed = json.loads((ROOT / "config" / "routes" / "sim.json").read_text(encoding="utf-8"))
    assert table_of(holed) == (4, 3, frozenset({(2, 1)}))
    with pytest.raises(LineError, match="is for a table of 4 x 3 flyways"):
        RouteGraph(Layout(cols=4, rows=3), holed)               # the full table: the hole's layout refused


def test_unused_flyways_have_no_places_and_nothing_may_lie_in_them():
    """sim-full-corner-clear: the middle's two flyways left out (the table has them; not holes), so no shuttle
    waits or turns there; the shuttles go round it."""
    from planar.planned import layout_of
    spec = json.loads((ROOT / "config" / "routes" / "sim-full-corner-clear.json").read_text(encoding="utf-8"))
    g = RouteGraph(layout_of(spec), spec)
    middle = g.layout.flyway_cells((1, 1)) | g.layout.flyway_cells((2, 1))
    assert g.unused_cells == middle and not g.buffers
    assert not any(p.cells & middle for p in g.places.values())
    assert not any(e.cells & middle for es in g.out.values() for e in es)     # no move crosses it
    with pytest.raises(LineError, match="in an unused flyway"):
        RouteGraph(layout_of(spec), {**spec, "turnSpots": [*spec["turnSpots"], [360, 360]]})
    with pytest.raises(LineError, match="not flyways of this table"):
        RouteGraph(layout_of(spec), {**spec, "unused": [[4, 0]]})


def test_one_station_in_front_of_a_flyway():
    with pytest.raises(LineError, match=r"in front of flyway \(0, 1\), as Filling's: one station in front of a flyway"):
        graph(stations={**SPEC["stations"], "Stoppering2": {"dock": [60, 420, 90], "entry": [[180, 420]], "exit": [[180, 420]]}})


def test_free_mode_any_neighbour_the_ring_its_way_and_every_station_from_every_other():
    from planar.planned import layout_of
    spec = json.loads((ROOT / "config" / "routes" / "sim-full.json").read_text(encoding="utf-8"))
    g = RouteGraph(layout_of(spec), spec)
    assert g.free and len(g.buffers) == 8
    names = list(g.stations)
    assert all(g.travel(g.stations[a].dock, g.stations[b].dock, station=b) < float("inf")
               for a in names for b in names if a != b)
    links = {(e.frm, e.to) for edges in g.out.values() for e in edges}
    assert ("2,2", "3,2") in links and ("3,2", "2,2") in links            # free slots: both ways
    against = {(e.frm, e.to) for edges in g.out.values() for e in edges if e.against}
    assert ("6,3", "6,2") in links and ("6,2", "6,3") in against          # the ring's right side: down, up slower
    assert ("6,3", "D:Inspection") in links                               # a dock from a free neighbour
    assert ("D:Inspection", "Q:Inspection:1") not in links                # not back into its own queue
    # a shuttle not visiting the station is kept out of its places
    assert not g.allowed("Q:Inspection:1", "Outfeed") and g.allowed("Q:Inspection:1", "Inspection")



def _corner_clear_turned(**changes):
    from planar.planned import layout_of
    spec = json.loads((ROOT / "config" / "routes" / "sim-full-corner-clear-turned.json").read_text(encoding="utf-8"))
    spec = {**spec, **changes.pop("top", {})}
    for name, st in changes.items():
        spec["stations"] = {**spec["stations"], name: {**spec["stations"][name], **st}}
    return layout_of(spec), spec


def test_fine_cells_change_nothing_where_every_place_is_on_the_slots():
    lay, spec = _corner_clear_turned()
    coarse = RouteGraph(lay, spec)
    fine = RouteGraph(lay, {**spec, "fine": True})
    assert fine.layout.pitch == pytest.approx(0.06) and coarse.layout.pitch == pytest.approx(0.12)
    assert set(fine.places) == set(coarse.places)
    links = lambda g: {(e.frm, e.to, e.against) for edges in g.out.values() for e in edges}
    assert links(fine) == links(coarse)
    assert fine.keep_clear == coarse.keep_clear and fine.spot_stations == coarse.spot_stations
    # a place on a slot: the 2 x 2 fine cells under it; a dock between two slots: its own 2 x 2 (not the 4 x 2 of
    # the two coarse cells it straddles)
    assert all(len(p.cells) == 4 for p in fine.places.values() if p.kind != "spot")
    assert all(len(coarse.places[n].cells) in (1, 2) for n, p in fine.places.items() if p.kind == "dock")


def test_fine_a_queue_place_on_the_half_line_between_two_docks():
    lay, spec = _corner_clear_turned(top={"fine": True}, Stoppering2={"queue": [[60, 480]]})
    g = RouteGraph(lay, spec)
    q = g.places["Q:Stoppering2:1"]
    assert (q.x, q.y) == (0.06, 0.48) and len(q.cells) == 4
    assert not q.cells & g.places["D:Filling"].cells and not q.cells & g.places["D:Stoppering2"].cells
    links = {(e.frm, e.to) for edges in g.out.values() for e in edges}
    assert ("Q:Stoppering2:1", "D:Stoppering2") in links and ("D:Filling", "Q:Stoppering2:1") in links
    assert g.allowed("Q:Stoppering2:1", "Stoppering2") and not g.allowed("Q:Stoppering2:1", "Filling")
    # without fine cells it is no slot's centre
    with pytest.raises(LineError, match=r"queue place \(60, 480\) mm is not a slot's centre"):
        RouteGraph(lay, {**spec, "fine": False})


def test_fine_places_that_overlap_are_still_refused():
    lay, spec = _corner_clear_turned(top={"fine": True}, Stoppering2={"queue": [[60, 540]]})
    with pytest.raises(LineError, match=r"is already D:Stoppering2's"):
        RouteGraph(lay, spec)
    lay, spec = _corner_clear_turned(top={"fine": True}, Stoppering2={"queue": [[60, 450]]})
    with pytest.raises(LineError, match=r"not a slot's centre or a point of the 60 mm half lines"):
        RouteGraph(lay, spec)                       # 30 mm off: between the half lines
    lay, spec = _corner_clear_turned(top={"fine": True, "free": False})
    with pytest.raises(LineError, match="fine: in free mode only"):
        RouteGraph(lay, spec)


def test_fine_a_dock_on_a_flyway_s_centre_is_found_there_not_its_turn_spot():
    # the lab (21 Dec): the docks at the modules' points, four of them on a flyway's centre, where a turn spot is too
    from planar.planned import layout_of
    spec = json.loads((ROOT / "config" / "routes" / "lab-places.json").read_text(encoding="utf-8"))
    g = RouteGraph(layout_of(spec), spec)
    on_spots = [n for n, st in g.stations.items()
                if f"T:{round(g.places[st.dock].x * 1000)},{round(g.places[st.dock].y * 1000)}" in g.places]
    assert len(on_spots) == 4
    for st in g.stations.values():
        p = g.places[st.dock]
        assert g.place_at(p.x, p.y) == st.dock and g.place_at(p.x + 0.001, p.y) == st.dock


def test_free_mode_plans_routed_in_priority_order_do_not_collide():
    from planar.planned import layout_of
    spec = json.loads((ROOT / "config" / "routes" / "sim-full.json").read_text(encoding="utf-8"))
    g = RouteGraph(layout_of(spec), spec)
    starts = [(60, 180), (60, 60), (180, 60)]
    reqs = [Request(k + 1, k, g.place_at(x / 1000, y / 1000), 0.0, vial(k), end="Infeed")
            for k, (x, y) in enumerate(starts)]
    out, failed = Planner(g).plan(reqs)
    assert not failed and len(out) == 3
    assert all(not conflicts(out[a], out[b]) for a, b in itertools.combinations(out, 2))


def test_a_strict_lane_is_one_way_without_exception():
    from planar.planned import layout_of
    for name, against in (("sim-full-edge-midturn", True), ("sim-full-edge-strict", False)):
        spec = json.loads((ROOT / "config" / "routes" / f"{name}.json").read_text(encoding="utf-8"))
        g = RouteGraph(layout_of(spec), spec)
        assert any(e.against for edges in g.out.values() for e in edges) is against, name


def test_turns_where_four_flyways_meet_and_a_turn_that_blocks_a_station_costs_more():
    from planar.planned import layout_of
    spec = json.loads((ROOT / "config" / "routes" / "sim-full-turnaware.json").read_text(encoding="utf-8"))
    g = RouteGraph(layout_of(spec), spec)
    spots = {p.name for p in g.places.values() if p.kind == "spot"}
    assert {"T:240,480", "T:720,240"} <= spots and "T:120,360" in spots       # junctions and flyway centres
    assert g.spot_stations["T:240,480"] == frozenset()                        # a junction's square: no station's
    assert g.spot_stations["T:120,360"] == {"Filling"}                        # Filling's flyway: its dock, queue
    assert g.turn_blocking == 2.0
    with pytest.raises(LineError, match="flyway's centre or where four flyways meet"):
        RouteGraph(layout_of(spec), {**spec, "turnSpots": [[300, 300]]})


def test_a_goal_every_way_to_which_crosses_a_shuttle_standing_is_given_up_without_a_search():
    """sim-full-centred-straight: Filling's dock is reached from its flyway's centre or along the edge from the
    Infeed's or Stoppering2's dock; with shuttles standing on all three ways it is out of reach for good, which is
    seen without expanding a state (a search would expand its whole limit); with the centre's way open it is
    found."""
    from planar.planned import INF, Reservations, layout_of
    spec = json.loads((ROOT / "config" / "routes" / "sim-full-centred-straight.json").read_text(encoding="utf-8"))
    g = RouteGraph(layout_of(spec), spec)
    planner = Planner(g)
    req = Request(9, 0, g.place_at(0.3, 0.3), 90.0, [], end="Filling")
    for open_way in (None, "2,3"):
        res = Reservations()
        for k, place in enumerate(("2,3", "D:Infeed", "D:Stoppering2")):     # (2,3): on the centre's flyway
            if place != open_way:
                res.add(k + 1, g.places[place if place != "2,3" else g.place_at(0.18, 0.42)].cells, 0.0, INF,
                        static=True)
        before = planner.expanded
        tl = planner._route(req, res, "D:Filling")
        assert (tl is None) == (open_way is None)
        if open_way is None:
            assert planner.expanded == before


@pytest.mark.parametrize("back, follower", [(4, 3), (3, 4)])
def test_a_shuttle_that_turns_back_waits_for_the_one_that_came_in_behind_it(back, follower):
    """Routed again while both move: one has passed a slot in its run, the other is on its way onto it. Back on that slot
    the first waits for the other to leave (it drove into it: its own run came between the two; 24 Dec 2026)."""
    from planar.autolayout import lay_out
    from planar.layout import Layout
    from planar.planned import Executor, Step, Timeline, layout_of
    spec = lay_out(Layout(3, 4), {"Infeed": (120, 120, None), "Outfeed": (600, 120, None)}, 2).spec
    g = RouteGraph(layout_of(spec), spec)
    cells = lambda *places: frozenset().union(*(g.places[p].cells for p in places))                 # noqa: E731
    ex = Executor(g, None)
    ex.load({back: Timeline(back, 0, [Step("move", "1,4", "1,2", 0.0, 0.2, 0.0, cells("1,4", "1,3", "1,2"), sent=True),
                                      Step("move", "1,2", "1,3", 0.2, 0.7, 0.0, cells("1,2", "1,3")),
                                      Step("move", "1,3", "1,4", 1.1, 1.6, 0.0, cells("1,3", "1,4")),
                                      Step("stay", "1,4", "1,4", 1.6, math.inf, 0.0, cells("1,4"))]),
             follower: Timeline(follower, 1, [Step("move", "2,4", "1,4", 0.0, 0.4, 0.0, cells("2,4", "1,4"), sent=True),
                                              Step("move", "1,4", "2,4", 0.4, 0.9, 0.0, cells("2,4", "1,4")),
                                              Step("stay", "2,4", "2,4", 0.9, math.inf, 0.0, cells("2,4"))])}, 0.0)
    ex.done |= {(back, 0), (back, 1), (follower, 0)}
    assert not ex.ready(back, 2)
    ex.done.add((follower, 1))
    assert ex.ready(back, 2)


def test_a_goal_only_got_to_over_another_station_s_dock_is_given_up_without_a_search():
    """Stoppering at N1 between Capping's and Inspection's docks: nobody drives over those, so its dock is out of
    reach on an empty table too, which is seen without expanding a state (each plan searched its whole limit)."""
    from planar.autolayout import _spec
    from planar.layout import Layout
    from planar.planned import Reservations, layout_of
    spec = _spec(Layout(3, 4), {"Infeed": (120, 120, None), "Outfeed": (600, 120, None), "Stoppering": (120, 900, 0),
                                "Capping": (360, 840, 0), "Filling": (60, 360, 90), "Inspection": (120, 600, 90),
                                "Stoppering2": (660, 360, -90)})                # (``lay_out`` leaves one of the three out)
    planner = Planner(RouteGraph(layout_of(spec), spec))
    assert planner._route(Request(1, 0, "D:Filling", 90.0, [], end="Stoppering"), Reservations(), "D:Stoppering") is None
    assert planner.expanded == 0
    assert planner._route(Request(1, 0, "D:Filling", 90.0, [], end="Stoppering2"), Reservations(), "D:Stoppering2")


def test_in_its_station_s_queue_a_shuttle_bound_further_up_it_moves_only_up_the_queue():
    """sim-full-centred-straight, the Infeed's queue along the bottom: a shuttle on its 4th place sent to the
    3rd, which another leaves only later, waits where it is and moves up one place, not out round the middle
    and back in along the queue with a run-up (as quick or a little quicker, timed alone)."""
    from planar.planned import Reservations, layout_of
    spec = json.loads((ROOT / "config" / "routes" / "sim-full-centred-straight.json").read_text(encoding="utf-8"))
    g = RouteGraph(layout_of(spec), spec)
    for leaves in (0.6, 1.0, 1.5, 2.0, 3.0):
        planner = Planner(g)
        planner.quantum = 0.5                       # (as the agents' table: stable_s)
        res = Reservations()
        res.add(2, g.places["Q:Infeed:3"].cells, 0.0, leaves)
        tl = planner._route(Request(9, 0, "Q:Infeed:4", 90.0, [], end="Infeed"), res, "Q:Infeed:3")
        moves = [(s.frm, s.to) for s in tl.steps if s.kind == "move"]
        assert moves == [("Q:Infeed:4", "Q:Infeed:3")], (leaves, moves)
    # one standing for good in the way (nowhere to go): round it, out of the queue
    from planar.planned import INF
    res = Reservations()
    res.add(2, g.places["Q:Infeed:3"].cells, 0.0, INF, static=True)
    tl = Planner(g)._route(Request(9, 0, "Q:Infeed:4", 90.0, [], end="Infeed"), res, "Q:Infeed:2")
    assert tl is not None and any(g.places[s.to].station != "Infeed" for s in tl.steps if s.kind == "move")