"""Windowed planning (planar.windowed) on the simulated full table: goals one at a time, as a port sends them,
reached without a collision; with shuttles slower than planned too (stopped moves sent again)."""
import json
import math
from pathlib import Path
from types import SimpleNamespace

from planar.planned import RouteGraph, layout_of
from planar.sim_driver import SimDriver, _travel_time
from planar.windowed import WindowedTable, WindowedReservations

ROOT = Path(__file__).resolve().parent.parent
SPEC = json.loads((ROOT / "config" / "routes" / "sim-full.json").read_text(encoding="utf-8"))
GRAPH = RouteGraph(layout_of(SPEC), SPEC)
INFEED = {1: (0.06, 0.18, 0.0), 2: (0.06, 0.06, 0.0), 3: (0.18, 0.06, 0.0)}     # its dock and queue


def slow_driver(poses, slow, graph=None):
    class Slow(SimDriver):
        def move(self, xid, x, y, speed, accel):
            xb = self.xbots[xid]
            d = math.hypot(x - xb.x, y - xb.y)
            super().move(xid, x, y, speed / slow, accel / slow ** 2)
            return _travel_time(d, speed, accel)              # says the planned time, as if on time
    return Slow((graph or GRAPH).layout, poses, turn_speed=3.0 / slow, turn_accel=10.0 / slow ** 2)


def drive(goals, poses=INFEED, slow=1.0, limit=60.0, graph=None, **options):
    """Each shuttle sent to its goal (x mm, y mm, rz deg or None); {xid: (ok, when)} and the driver."""
    sim = slow_driver(poses, slow, graph)
    wt = WindowedTable(graph or GRAPH, sim, **options)
    wt.connect(list(poses))
    done = {}
    for xid, (x, y, rz) in goals.items():
        r = sim.read()[xid]
        target = SimpleNamespace(x=x / 1000, y=y / 1000, rz=math.radians(rz) if rz is not None else r.rz)
        assert wt.submit(xid, target, lambda ok, error, _, xid=xid: done.setdefault(xid, (ok, sim.now))) == 0
    t = 0.0
    while len(done) < len(goals) and t < limit:
        t += 0.05
        sim.advance(t)
        wt.tick(t)
    return done, sim, wt


def test_the_window_counts_the_others_only_so_far_ahead_and_one_standing_for_good():
    res = WindowedReservations(0.0, horizon=5.0)
    res.add(2, {(0, 0)}, 2.0, 3.0)                 # inside the window
    res.add(2, {(1, 0)}, 7.0, 8.0)                 # beyond it: not there
    res.add(3, {(2, 0)}, 9.0, math.inf, static=True)    # standing for good: always there
    assert res.blocked({(0, 0)}, 2.5, 2.6, 1) == 3.0
    assert res.blocked({(1, 0)}, 7.5, 7.6, 1) is None
    assert res.safe_intervals({(2, 0)}, 1) == [(0.0, 9.0)]


def test_goals_across_the_table_reached_without_a_collision_turned_as_the_stations_are():
    goals = {1: (660, 660, 0), 2: (540, 300, None), 3: (900, 420, -90)}   # Capping's dock, a buffer, Inspection's
    done, sim, wt = drive(goals)
    assert set(done) == {1, 2, 3} and all(ok for ok, _ in done.values())
    assert sim.collisions == []
    for xid, (x, y, rz) in goals.items():
        r = sim.read()[xid]
        assert math.hypot(r.x * 1000 - x, r.y * 1000 - y) < 1.0
        if rz is not None:
            assert abs(math.remainder(r.rz - math.radians(rz), 2 * math.pi)) < 0.01
    assert wt.plans >= 2                            # routed again as it went


def test_shuttles_slower_than_planned_still_get_there_stopped_moves_sent_again():
    goals = {1: (660, 660, 0), 2: (540, 300, None), 3: (900, 420, -90)}
    done, sim, wt = drive(goals, slow=1.6, limit=90.0)
    assert set(done) == {1, 2, 3} and all(ok for ok, _ in done.values())
    assert sim.collisions == []


def test_shuttles_swapping_places_pass_each_other():
    poses = {1: (0.30, 0.30, 0.0), 2: (0.66, 0.30, 0.0)}
    done, sim, wt = drive({1: (660, 300, None), 2: (300, 300, None)}, poses=poses)
    assert set(done) == {1, 2} and sim.collisions == []


def test_a_layout_with_lanes_only_is_refused():
    import pytest
    from planar.layout import Layout
    lab = json.loads((ROOT / "tests" / "lab-lanes.json").read_text(encoding="utf-8"))
    g = RouteGraph(Layout(cols=3, rows=4, holes=frozenset({(2, 3)})), lab)
    with pytest.raises(ValueError, match="free route layout"):
        WindowedTable(g, SimDriver(g.layout, {}))


def test_a_corner_with_its_inside_free_is_one_rounded_move():
    done, sim, wt = drive({1: (660, 420, None)}, poses={1: (0.18, 0.18, 0.0)})
    assert done[1][0] and sim.collisions == []
    assert [c[2] for c in sim.commands] == ["blend"]                 # not two moves, stopping at the corner


def test_no_corner_rounded_over_a_slot_another_shuttle_stands_on():
    # the two slots inside the corners the way could take, each with a shuttle standing on it
    poses = {1: (0.18, 0.18, 0.0), 2: (0.54, 0.30, 0.0), 3: (0.30, 0.30, 0.0)}
    done, sim, wt = drive({1: (660, 420, None)}, poses=poses)
    assert done[1][0] and sim.collisions == []
    for c in sim.commands:
        if c[2] == "blend":
            boxes = c[3].boxes(GRAPH.layout)
            swept = frozenset().union(*(GRAPH.layout.footprint_of(b) for b in boxes))
            assert not swept & {(4, 2), (2, 2)}


def test_stable_and_simple_routes_still_reach_their_goals_without_a_collision():
    goals = {1: (660, 660, 0), 2: (540, 300, None), 3: (900, 420, -90)}
    for options in ({"stable_s": 0.5}, {"stable_s": 0.5, "simple": True}):
        done, sim, wt = drive(goals, slow=1.3, limit=90.0, **options)
        assert set(done) == {1, 2, 3} and all(ok for ok, _ in done.values()), options
        assert sim.collisions == [], options


def test_joint_ccbs_routes_reach_their_goals_without_a_collision():
    goals = {1: (660, 660, 0), 2: (540, 300, None), 3: (900, 420, -90)}
    for slow in (1.0, 1.4):
        done, sim, wt = drive(goals, slow=slow, limit=90.0, joint=True, stable_s=0.5)
        assert set(done) == {1, 2, 3} and all(ok for ok, _ in done.values())
        assert sim.collisions == []
        assert wt.joint_stats["joint"] > 0                      # found together, not in priority order
    poses = {1: (0.30, 0.30, 0.0), 2: (0.66, 0.30, 0.0)}       # head on: the joint search resolves it
    done, sim, wt = drive({1: (660, 300, None), 2: (300, 300, None)}, poses=poses, joint=True)
    assert set(done) == {1, 2} and sim.collisions == [] and wt.joint_stats["fallback"] == 0


def test_a_visit_is_one_goal_the_queue_taken_in_order_and_moved_up_without_the_port():
    sim = slow_driver(INFEED, 1.0)
    wt = WindowedTable(GRAPH, sim, stable_s=0.5)
    wt.priority = lambda xid: xid                                # 1 first, then 2, then 3
    wt.connect(list(INFEED))
    st = GRAPH.stations["Inspection"]
    chain = [st.dock, *st.queue]
    aside = [GRAPH.place_at(b[0] / 1000, b[1] / 1000) for b in GRAPH.spec["buffers"]]
    arrived, seen = [], {}
    for xid in INFEED:
        assert wt.visit(xid, chain, lambda ok, error, _, xid=xid: arrived.append((xid, ok, sim.now)),
                        aside=aside) == 0
    t, held = 0.0, {}
    while len(arrived) < 3 and t < 120.0:
        t += 0.05
        sim.advance(t)
        wt.tick(t)
        for x, place in wt.targets.items():
            seen.setdefault(x, set()).add(place)
        for x, ok, when in arrived:
            if x not in held:
                held[x] = when
                wt.pin(x, True)                                  # at the station for 3 s
            elif x in wt.pinned and t - held[x] > 3.0:
                wt.pin(x, False)
                r = SimpleNamespace(x=0.3 + 0.12 * x, y=0.3, rz=0.0)   # then away (each to a buffer)
                assert wt.submit(x, r, lambda *a: None) == 0
    assert [x for x, ok, _ in arrived] == [1, 2, 3] and all(ok for _, ok, _ in arrived)
    assert sim.collisions == []
    assert st.queue[0] in seen[2] and st.queue[1] in seen[3]     # waited in the queue, in order


def _graph(name):
    spec = json.loads((ROOT / "config" / "routes" / f"{name}.json").read_text(encoding="utf-8"))
    return RouteGraph(layout_of(spec), spec)


def test_a_turn_the_table_refuses_is_said_once_and_planned_elsewhere():
    """The PMC turns a shuttle only on a flyway centre (not where four flyways meet): a turn it refuses is
    not sent again; the spot is avoided and the shuttle turns elsewhere."""
    g = _graph("sim-full-turnaware")
    done, sim, wt = drive({1: (900, 420, -90), 2: (660, 660, 0)}, graph=g, limit=90.0)
    assert set(done) == {1, 2} and all(ok for ok, _ in done.values())
    assert sim.collisions == []
    refused = [e for e in wt.events if e[2] == "refused"]
    assert len(refused) == len(wt.planner.no_turn)               # each spot refused once
    assert all(g.places[p].kind == "spot" for p in wt.planner.no_turn)


def test_with_only_junctions_to_turn_on_the_goal_is_given_back_not_hung_on():
    """Where the only turn spots are junctions a turn is impossible: the goal is given back failed (as
    one with no route) rather than the turn sent again for ever."""
    g = _graph("sim-full-junctions")
    done, sim, wt = drive({1: (900, 420, -90)}, poses={1: INFEED[1]}, graph=g, limit=60.0)
    assert done.get(1, (True,))[0] is False
    assert wt.planner.no_turn and sim.collisions == []
    assert len([e for e in wt.events if e[2] == "refused"]) == len(wt.planner.no_turn)


def test_with_its_dock_taken_and_no_queue_place_free_a_visitor_does_not_move_and_is_not_searched_for():
    """Filling has no queue on sim-full-centred-straight: with another on its dock the visitor stays where it
    stands, unsearched (no search would find a way), and is not given back blocked however long it waits;
    once the dock is free it goes in."""
    g = _graph("sim-full-centred-straight")
    sim = slow_driver({1: (0.06, 0.36, math.pi / 2), 2: (0.3, 0.06, math.pi / 2)}, 1.0, g)
    wt = WindowedTable(g, sim)
    wt.connect([1, 2])
    searched, route = [], wt.planner._route
    wt.planner._route = lambda req, *a, **k: searched.append(req.xid) or route(req, *a, **k)
    arrived = []
    assert wt.visit(2, [g.stations["Filling"].dock], lambda ok, error, _: arrived.append((ok, sim.now))) == 0
    t = 0.0
    while t < 30.0:
        t += 0.05
        sim.advance(t)
        wt.tick(t)
    assert arrived == [] and not [c for c in sim.commands if c[1] == 2]       # waited, unmoved, not failed
    assert 2 not in searched
    assert wt.submit(1, SimpleNamespace(x=0.42, y=0.42, rz=math.pi / 2), lambda *a: None) == 0  # 1 leaves
    while not arrived and t < 60.0:
        t += 0.05
        sim.advance(t)
        wt.tick(t)
    assert arrived and arrived[0][0] and sim.collisions == []


def test_a_dock_centred_on_its_flyway_is_entered_turned_from_the_flyway_centre_only():
    """The modules' docks as on the real modules (sim-full-centred): centred on their flyway at the edge,
    right in front of its centre, so a shuttle turns on the centre and moves straight in and out."""
    g = _graph("sim-full-centred")
    for name in ("Filling", "Stoppering2", "Stoppering", "Capping", "Inspection"):
        dock = g.places[g.stations[name].dock]
        spot = [e.to for e in g.out[dock.name]]
        assert len(spot) == 1 and g.places[spot[0]].kind == "spot"
        s = g.places[spot[0]]
        assert math.isclose(s.x, dock.x) or math.isclose(s.y, dock.y)          # straight in front of it
        assert math.isclose(math.dist((s.x, s.y), (dock.x, dock.y)), 0.06)
    done, sim, wt = drive({1: (60, 360, 90)}, poses={1: INFEED[1]}, graph=g, limit=60.0)
    assert done[1][0] and sim.collisions == []


def test_with_straight_moves_it_goes_along_the_edge_to_the_next_station_not_round_the_ring():
    """sim-full-centred-straight: from Inspection down the edge to the Outfeed, from Stoppering along the
    top edge to Capping, each one straight move; from Filling straight to the middle, turned there, and
    straight on up into Stoppering."""
    g = _graph("sim-full-centred-straight")
    for start, goal, moves in (((0.9, 0.36, -math.pi / 2), (900, 60, None), [(0.9, 0.06)]),
                               ((0.36, 0.66, 0.0), (600, 660, 0), [(0.6, 0.66)]),
                               ((0.06, 0.36, math.pi / 2), (360, 660, 0),
                                [(0.12, 0.36), (0.36, 0.36), (0.36, 0.6), (0.36, 0.66)])):
        done, sim, _ = drive({1: goal}, poses={1: start}, graph=g, limit=30.0)
        assert done[1][0] and sim.collisions == []
        assert [(round(c[3], 3), round(c[4], 3)) for c in sim.commands if c[2] == "move"] == moves


def test_with_the_stations_after_its_goal_it_arrives_turned_as_the_way_on_is_quickest():
    """The Infeed's dock says nothing of how to stand turned; with Filling next (a station taking it turned
    90, entered through its queue already turned so), it is turned on the way, not after."""
    turned = {}
    for then in ((), ("Filling",)):
        sim = slow_driver({1: (0.9, 0.06, math.radians(-90))}, 1.0)        # on the Outfeed's dock
        wt = WindowedTable(GRAPH, sim)
        wt.connect([1])
        done = {}
        target = SimpleNamespace(x=0.06, y=0.18, rz=math.radians(-90))     # the Infeed's dock
        assert wt.submit(1, target, lambda ok, error, _: done.setdefault(1, ok), then=then) == 0
        t = 0.0
        while not done and t < 60.0:
            t += 0.05
            sim.advance(t)
            wt.tick(t)
        assert done == {1: True} and sim.collisions == []
        turned[then] = round(math.degrees(sim.read()[1].rz))
    assert turned == {(): -90, ("Filling",): 90}


def test_of_the_visitors_standing_in_a_station_s_queue_the_front_one_gets_the_dock_whatever_the_priority():
    """sim-full-corner, the Infeed's queue straight along the bottom edge: seen live, a shuttle further back
    with the higher priority was given the free dock and had to pass the front one, out and round (blocked
    meanwhile, the dock stood free). The front one goes in first; the one behind moves up and stays in line."""
    g = _graph("sim-full-corner")
    q = [g.places[p] for p in g.stations["Infeed"].queue]
    sim = slow_driver({1: (q[0].x, q[0].y, math.pi / 2), 2: (q[1].x, q[1].y, math.pi / 2)}, 1.0, g)
    wt = WindowedTable(g, sim)
    wt.connect([1, 2])
    wt.priority = lambda x: -x                                 # 2, behind, first by priority
    chain = [g.stations["Infeed"].dock, *g.stations["Infeed"].queue]
    arrived = []
    for x in (1, 2):
        assert wt.visit(x, chain, lambda ok, error, _, x=x: arrived.append((x, ok))) == 0
    t = 0.0
    while len(arrived) < 1 and t < 30.0:
        t += 0.05
        sim.advance(t)
        wt.tick(t)
    assert arrived == [(1, True)]
    assert all(abs(c[4] - q[0].y) < 1e-6 for c in sim.commands if c[1] == 2 and c[2] == "move")   # in line


def test_a_visitor_given_the_dock_with_no_route_gives_it_up_to_another_visitor():
    """sim-full-corner, seen live: 1 on the Infeed's dock was given Stoppering2's dock (by priority), its only
    way past Filling's dock (taken) through the slot where 2, also bound for Stoppering2, waited its turn:
    neither moved until 1's goal was given back blocked (15 s). Now 2 gets the dock and goes."""
    g = _graph("sim-full-corner")
    st, h = g.stations, math.pi / 2
    pos = {1: g.places[st["Infeed"].dock], 3: g.places[st["Filling"].dock]}
    sim = slow_driver({1: (pos[1].x, pos[1].y, h), 2: (0.18, 0.18, h), 3: (pos[3].x, pos[3].y, h)}, 1.0, g)
    wt = WindowedTable(g, sim)
    wt.connect([1, 2, 3])
    wt.priority = lambda x: x                                  # 1 first
    arrived = []
    for x in (1, 2):
        assert wt.visit(x, [st["Stoppering2"].dock], lambda ok, error, _, x=x: arrived.append((x, ok))) == 0
    t = 0.0
    while not arrived and t < 20.0:
        t += 0.05
        sim.advance(t)
        wt.tick(t)
    assert arrived == [(2, True)] and t < 8.0
    assert sim.collisions == [] and not any(e[2] == "blocked" for e in wt.events)

def _hit_between_slots():
    """lab: 3 hit while moving, stopped at (136, 136) mm, between four slots by the Infeed (seen in
    aaspire-mas's quarantine test); 1 on Filling's dock."""
    g = _graph("lab")
    dock = g.places[g.stations["Filling"].dock]
    sim = slow_driver({1: (dock.x, dock.y, 0.0), 3: (0.136, 0.136, 0.0)}, 1.0, g)
    sim.accident(3)
    wt = WindowedTable(g, sim)
    wt.connect([1, 3])
    covered = g.layout.cells_in(g.layout.square(0.136, 0.136))
    return g, sim, wt, covered


def _run(sim, wt, done, limit):
    t = 0.0
    while not done and t < limit:
        t += 0.05
        sim.advance(t)
        wt.tick(t)
    return t


def test_a_shuttle_switched_off_between_slots_holds_every_slot_it_covers():
    """Counted as on one slot, the others were routed through the rest it covers and stopped there for an
    obstacle, again and again. Now they go round it."""
    g, sim, wt, covered = _hit_between_slots()
    out = g.places[g.stations["Outfeed"].dock]
    done = []
    assert wt.submit(1, SimpleNamespace(x=out.x, y=out.y, rz=0.0), lambda ok, error, _: done.append(ok)) == 0
    t = _run(sim, wt, done, 30.0)
    assert done == [True] and t < 15.0 and sim.collisions == []
    assert not any(e[2] in ("unplanned", "fault") for e in wt.events)
    assert covered == {(0, 0), (0, 1), (1, 0), (1, 1)}


def test_a_goal_on_a_slot_a_switched_off_shuttle_covers_is_given_back_blocked():
    """The Infeed's dock under it: no way there; the goal is given back, not driven into it."""
    g, sim, wt, covered = _hit_between_slots()
    infeed = g.places[g.stations["Infeed"].dock]
    assert infeed.cells <= covered
    done = []
    assert wt.submit(1, SimpleNamespace(x=infeed.x, y=infeed.y, rz=0.0), lambda ok, error, _: done.append(ok)) == 0
    _run(sim, wt, done, 30.0)
    assert done == [False] and sim.collisions == []
    assert not any(c in covered for c in sim_cells(sim, g, 1))


def sim_cells(sim, g, xid):
    xb = sim.xbots[xid]
    return g.layout.cells_in(g.layout.square(xb.x, xb.y))
