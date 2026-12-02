"""Windowed planning: the table's paths by space-time search with a short horizon (aaspire-mas's line
uses it by default where the route layout is free).

The agents decide who goes where and in which order; a port (aaspire-mas ``CoordinatedTablePort``) sends
each shuttle to one place at a time: a station's dock or queue place, a buffer, home. ``WindowedTable``
takes those goals where the controller's coordinator (LaCAM with PIBT) would, with the same calls
(``connect``, ``submit``, ``pin``, ``check_xbot``, ``tick``), and finds the paths as ``planar.planned``
does, prioritized and in space and time (SIPP on the route graph), with one difference:

* **A window.** Each shuttle is routed around the others' routes only for the next ``window_s``
  seconds; beyond that the table counts as free (Silver's windowed cooperative A*, WHCA*). A route is
  then found whenever the shuttle is not walled in by shuttles standing still (they count for ever), and
  quickly, where planning every route to its end in space and time could find none and so leave a
  shuttle standing (what made the full planned mode get stuck live).
* **Planned again** every ``replan_s`` (shorter than the window), when a shuttle is given a goal, and
  when one reaches its goal: the part of a route being driven is always inside a window planned without
  conflicts. A move in flight finishes first.
* **Executed by dependencies** (``planar.planned.Executor``): the times are estimates; a shuttle takes a
  step once every shuttle planned to hold the step's slots before it has left them, so a late shuttle
  delays the ones behind it but never makes a collision. An obstacle stop is recovered there.

It needs a route layout in free mode (``"free": true``): every slot a place, so that any goal a port
sends is one. Shuttles with no goal (parked, waiting, held at a station: ``pin``) stand where they are; the others are
routed around them. Order: the port's priority (``priority``: a function of the shuttle, lower first),
with the shuttles in a station's queue front first. A goal not reached because no route was found for
``blocked_s`` is given back failed (``ErrorID.BLOCKED``): the port decides again.
"""

import heapq
import itertools
import logging
import math

from .planned import (INF, MARGIN_S, STATIC_S, Executor, Planner, Request, Reservations, Step, Timeline,
                      Timing)
from .statemachines import ErrorID

log = logging.getLogger(__name__)

WINDOW_S = 5.0             # the others' routes are kept clear of this far ahead
REPLAN_S = 1.0             # and every shuttle routed again this often (while any has a goal)
JOINT_NODES = 60           # a joint (conflict-based) search gives up after this many nodes
BLOCKED_S = 15.0           # a goal with no route this long: given back failed


class WindowedReservations(Reservations):
    """Reservations kept only up to a horizon: a hold that starts after it is not there (one standing for
    good, ``static``, always is)."""

    def __init__(self, margin, horizon):
        super().__init__(margin)
        self.horizon = horizon

    def copy(self):
        other = WindowedReservations(self.margin, self.horizon)
        for c, held in self.by_cell.items():
            other.by_cell[c] = list(held)
        return other

    def _held(self, c, xid):
        for a, b, x, static in self.by_cell.get(c, ()):
            if x != xid and (static or a < self.horizon):
                yield a, b

    def blocked(self, cells, t0, t1, xid):
        m = self.margin
        latest = None
        for c in cells:
            for a, b in self._held(c, xid):
                if a - m < t1 and t0 < b + m:
                    latest = b + m if latest is None else max(latest, b + m)
        return latest

    def safe_intervals(self, cells, xid, start=0.0):
        m = self.margin
        held = sorted((a - m, b + m) for c in cells for a, b in self._held(c, xid))
        out = []
        t = start
        for a, b in held:
            if b <= t:
                continue
            if a > t:
                out.append((t, a))
            t = max(t, b)
            if t == INF:
                break
        if t < INF:
            out.append((t, INF))
        return out


class WindowedTable:
    """The paths for the goals a port sends (see the module's description)."""

    def __init__(self, graph, driver, *, timing=Timing(), margin=MARGIN_S, window_s=WINDOW_S, replan_s=REPLAN_S,
                 blocked_s=BLOCKED_S, stable_s=0.0, simple=False, joint=False, joint_nodes=JOINT_NODES):
        """``stable_s``: a shuttle keeps the route it had unless another arrives at least about that much
        sooner (0: re-routed whenever another is quicker at all); ``simple``: of routes as quick, the one
        with fewer changes of direction; ``joint``: the routes found together by a conflict-based search
        (CCBS) over the same space-time search, ``joint_nodes`` nodes at most, else in priority order."""
        if not getattr(graph, "free", False):
            raise ValueError("windowed paths need a free route layout (\"free\": true): with lanes only, a "
                             "goal off the graph (a buffer) cannot be routed to")
        self.graph = graph
        self.layout = graph.layout
        self.driver = driver
        self.timing = timing
        self.margin = margin
        self.window_s, self.replan_s, self.blocked_s = window_s, replan_s, blocked_s
        self.planner = Planner(graph, timing, margin)
        self.planner.quantum, self.planner.simple = stable_s, simple
        self.joint, self.joint_nodes = joint, joint_nodes
        self.joint_stats = {"joint": 0, "fallback": 0, "nodes": 0}
        self.events = []
        self.executor = Executor(graph, driver, timing, self._event)
        self.connected = False
        self.xids = []
        self.goals = {}            # xid: [place, finished, since when it had no route (None: it has one)]
        self.pinned = set()
        self.priority = lambda xid: xid
        self.timelines = {}
        self.plans = 0
        self._next = 0.0
        self._now = 0.0

    def _event(self, now, xid, what, detail=""):
        self.events.append((now, xid, what, detail))

    # the coordinator's calls ---------------------------------------------------------------------

    def connect(self, xids=None):
        """The shuttles on the table (the driver is connected already)."""
        self.xids = sorted(set(self.driver.read()) | set(xids or ()))
        self.connected = True
        return ErrorID.NONE

    def check_xbot(self, xid, clear=True):
        r = self.driver.read().get(xid)
        if r is None or r.state == "off":
            return ErrorID.XBOT_NOT_DETECTED
        return ErrorID.XBOT_FAULT if r.state == "fault" and not clear else ErrorID.NONE

    def pin(self, xid, pinned=True):
        (self.pinned.add if pinned else self.pinned.discard)(xid)

    def submit(self, xid, target, finished):
        """To ``target`` (a pose on a place of the route graph); ``finished(ok, error, None)`` when there."""
        place = self.graph.place_at(target.x, target.y)
        if place is None:
            return ErrorID.OUT_OF_RANGE
        if xid in self.goals:
            return ErrorID.BUSY
        self.goals[xid] = [place, finished, None]
        self._next = -INF                          # routed at the next tick
        return ErrorID.NONE

    def tick(self, now):
        self._now = now
        self.executor.tick(now)
        for xid in list(self.goals):
            place, finished, unrouted = self.goals[xid]
            if self._there(xid, place):
                del self.goals[xid]
                finished(True, None, None)
            elif unrouted is not None and now - unrouted > self.blocked_s:
                del self.goals[xid]
                self._event(now, xid, "blocked", place)
                finished(False, ErrorID.BLOCKED, None)
        if self.goals and now >= self._next:
            self._plan(now)
            self._next = now + self.replan_s
            self.executor.tick(now)                # its first moves sent at once

    def way(self, xid):
        """Where the shuttle is going, as routed now: [(x, y)] m, from the step it is at."""
        track = self.executor.tracks.get(xid)
        if track is None:
            return []
        steps = track.timeline.steps[track.k:]
        pts = [(self.graph.places[s.to].x, self.graph.places[s.to].y) for s in steps if s.kind == "move"]
        return pts

    # planning ------------------------------------------------------------------------------------

    def _there(self, xid, place):
        track = self.executor.tracks.get(xid)
        if track is None or track.running:
            return False
        steps = track.timeline.steps
        return bool(steps) and track.k >= len(steps) - 1 and steps[-1].kind == "stay" and steps[-1].to == place

    def _start(self, xid, r, now):
        """(place, rz deg, from when, the move in flight as a first step or None)."""
        track = self.executor.tracks.get(xid)
        if track is not None and track.running:
            s = track.running[-1]
            t0 = now + max(0.0, track.expected - (now - track.sent))
            cells = frozenset().union(*[m.cells for m in track.running]) | track.extra   # (inside a corner)
            return s.to, s.rz, t0, Step(s.kind, track.running[0].frm, s.to, now, t0, s.rz, cells,
                                         direction=s.direction, sent=True)
        if track is not None and track.timeline.steps:
            steps = track.timeline.steps
            return steps[min(track.k, len(steps) - 1)].frm, math.degrees(r.rz), now, None
        place = self.graph.place_at(r.x, r.y)
        if place is None:
            raise RuntimeError(f"xbot {xid} at ({r.x * 1000:.0f}, {r.y * 1000:.0f}) mm is on no place of the "
                               f"route graph")
        return place, math.degrees(r.rz), now, None

    def _plan(self, now):
        g = self.graph
        readings = self.driver.read()
        res = WindowedReservations(self.margin, now + self.window_s)
        requests, stands, goal_of = [], {}, {}
        for xid in self.xids:
            r = readings.get(xid)
            if r is None:
                continue
            place, rz, t0, first = self._start(xid, r, now)
            firsts = [first] if first is not None else []
            if first is not None:
                res.add(xid, first.cells, now, t0)
            goal = self.goals.get(xid)
            if goal is None or r.state == "off":
                stands[xid] = (place, rz, t0, firsts)
                res.add(xid, g.places[place].cells, t0, INF, static=True)
                continue
            goal_of[xid] = goal[0]
            req = Request(xid, self.priority(xid), place, rz, [], end=g.places[goal[0]].station, t0=t0,
                          first=firsts)
            requests.append(req)
        # the route each had to the same goal: kept where it is about as quick (``stable_s``)
        self._prefer = {}
        for xid, goal in goal_of.items():
            old = self.timelines.get(xid)
            if old is not None and old.steps and old.steps[-1].to == goal:
                self._prefer[xid] = frozenset((s.frm, s.to) if s.kind == "move" else ("turn", s.frm)
                                              for s in old.steps if s.kind in ("move", "turn"))
        order = self.planner._queue_first(sorted(requests, key=lambda q: (q.priority, q.xid)))
        best = self._joint(order, res, goal_of, now) if self.joint and len(order) > 1 else None
        for _ in range(0 if best is not None else max(1, len(order))):
            out, failed = self._route_all(order, res, goal_of)
            if best is None or len(failed) < len(best[1]):
                best = (out, failed)
            if not failed or failed[0] is order[0]:
                break
            order = self.planner._queue_first([failed[0]] + [q for q in order if q is not failed[0]])
        out, failed = best
        timelines = dict(out)
        for q in failed:
            stands[q.xid] = (q.start, q.rz, q.t0, list(q.first))
        for xid, (place, rz, t0, firsts) in stands.items():
            cells = g.places[place].cells
            timelines[xid] = Timeline(xid, INF, list(firsts) + [Step("stay", place, place, t0, INF, rz, cells)])
        for xid, goal in self.goals.items():
            if xid in out:
                goal[2] = None
            elif goal[2] is None:
                goal[2] = now
        self.timelines = timelines
        self.executor.load(timelines, now)
        self.plans += 1

    def _joint(self, order, base, goal_of, now):
        """The routes found together (a conflict-based search, CCBS, its low level this module's space-time
        search): each routed alone around what is fixed (moves in flight, shuttles standing); the earliest
        conflict within the window between two routes branched on, one or the other kept off those slots
        while the other holds them, and only that one routed again; the conflict-free set with the least
        sum of arrivals. ({xid: Timeline}, []), or None when none is found within ``joint_nodes`` nodes (the
        routes are then made in priority order)."""
        horizon = now + self.window_s
        reqs = {q.xid: q for q in order}
        prefer = getattr(self, "_prefer", {})

        def route(xid, constraints):
            res = base.copy()
            for cells, a, b in constraints:                 # kept off these slots then (held by no one)
                res.add(-1, cells, a, b)
            return self.planner._route(reqs[xid], res, goal_of[xid], prefer=prefer.get(xid, frozenset()))

        def cost(paths):
            return sum(tl.end for tl in paths.values())

        def first_conflict(paths):
            found = None
            xs = sorted(paths)
            for i, a in enumerate(xs):
                for b in xs[i + 1:]:
                    for sa in paths[a].steps:
                        if sa.t0 >= horizon:
                            break
                        for sb in paths[b].steps:
                            if sb.t0 >= horizon:
                                break
                            common = sa.cells & sb.cells
                            if not common or not (sa.t0 < sb.t1 + self.margin and sb.t0 < sa.t1 + self.margin):
                                continue
                            if sa.sent and sb.sent:                   # both in flight: nothing to choose
                                continue
                            t = max(sa.t0, sb.t0)
                            if found is None or t < found[0]:
                                found = (t, a, sa, b, sb, common)
            return found

        paths = {}
        for xid in reqs:
            tl = route(xid, [])
            if tl is None:
                return None
            paths[xid] = tl
        tie = itertools.count()
        heap = [(cost(paths), next(tie), {x: () for x in reqs}, paths)]
        nodes = 0
        while heap and nodes < self.joint_nodes:
            _, _, constraints, paths = heapq.heappop(heap)
            nodes += 1
            conflict = first_conflict(paths)
            if conflict is None:
                self.joint_stats["joint"] += 1
                self.joint_stats["nodes"] += nodes
                return paths, []
            _, a, sa, b, sb, common = conflict
            for me, mine, theirs in ((a, sa, sb), (b, sb, sa)):
                if mine.sent:                              # its move in flight cannot change
                    continue
                kept = constraints[me] + ((common, theirs.t0, theirs.t1),)
                tl = route(me, kept)
                if tl is None:
                    continue
                child = dict(paths)
                child[me] = tl
                heapq.heappush(heap, (cost(child), next(tie), {**constraints, me: kept}, child))
        self.joint_stats["fallback"] += 1
        self.joint_stats["nodes"] += nodes
        return None

    def _route_all(self, order, base, goal_of):
        """Each in ``order`` around the ones before it: ({xid: Timeline}, [requests not routed])."""
        res = base.copy()
        for q in order:                            # held where it stands until routed (then made to leave)
            res.add(q.xid, self.graph.places[q.start].cells, q.t0, q.t0 + STATIC_S, static=True)
        out, failed = {}, []
        for q in order:
            res.drop_static(q.xid)
            tl = self.planner._route(q, res, goal_of[q.xid], prefer=getattr(self, "_prefer", {}).get(q.xid, frozenset()))
            if tl is None:
                failed.append(q)
                res.add(q.xid, self.graph.places[q.start].cells, q.t0, INF, static=True)
                continue
            out[q.xid] = tl
            res.add_timeline(tl)
        return out, failed
