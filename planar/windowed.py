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

A station visit can also be one goal (``visit``): the station's dock by way of its queue. Where in the
queue the shuttle stops on the way is then decided here at each re-plan (``_targets``, the rules a port
follows: the first of the station's visitors to the dock when it is free, the others up the queue as far as
the places ahead are free, never past another), so a shuttle moving up the queue is routed on as soon as
the place ahead frees, without stopping where it was going first. The one given the dock that has had no
route for ``PASS_S`` gives it up to another of the station's visitors (the one waiting may stand in its way).
"""

import heapq
import itertools
import logging
import math

from .planned import (INF, MARGIN_S, STATIC_S, Executor, Planner, Request, Reservations, Step, Timeline,
                      Timing, heading)
from .height import HeightMoves
from .statemachines import ErrorID

log = logging.getLogger(__name__)

WINDOW_S = 5.0             # the others' routes are kept clear of this far ahead
REPLAN_S = 1.0             # and every shuttle routed again this often (while any has a goal)
JOINT_NODES = 60           # a joint (conflict-based) search gives up after this many nodes
BLOCKED_S = 15.0           # a goal with no route this long: given back failed
PASS_S = 2.0               # a visitor given its station's dock with no route this long: another gets it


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
                 blocked_s=BLOCKED_S, stable_s=0.0, simple=False, joint=False, joint_nodes=JOINT_NODES,
                 keep_clear=False, keep_s=0.0):
        """``stable_s``: a shuttle keeps the route it had unless another arrives at least about that much
        sooner (0: re-routed whenever another is quicker at all); ``simple``: of routes as quick, the one
        with fewer changes of direction; ``joint``: the routes found together by a conflict-based search
        (CCBS) over the same space-time search, ``joint_nodes`` nodes at most, else in priority order;
        ``keep_clear``: no waiting on the slots the route graph keeps clear (turn spots' and docks' flyways);
        ``keep_s``: a move off the route a shuttle had ranks that many seconds worse (``Planner``)."""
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
        self.planner.keep_clear, self.planner.keep_s = keep_clear, keep_s
        self.joint, self.joint_nodes = joint, joint_nodes
        self.joint_stats = {"joint": 0, "fallback": 0, "nodes": 0}
        self.events = []
        self.executor = Executor(graph, driver, timing, self._event)
        self.height = HeightMoves(driver)  # landings and levitations under way
        self.connected = False
        self.xids = []
        self.goals = {}            # xid: [place, finished, since when it had no route (None: it has one)]
        self.visits = {}           # xid: (the station's dock and queue, places to wait aside): goal its dock
        self.targets = {}          # xid: where a visiting shuttle is going for now (its last plan's)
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

    def submit(self, xid, target, finished, heading=None, then=()):
        """To ``target`` (a pose on a place of the route graph); ``finished(ok, error, None)`` when there.
        ``heading`` (deg): turned so when there, where the place itself does not say (turned on the way,
        where it is cheapest: as the next station will want it, say). ``then``: the stations it goes to
        after (its trip): where the place does not say how to be turned, turned as the way on is quickest."""
        place = self.graph.place_at(target.x, target.y)
        if place is None:
            return ErrorID.OUT_OF_RANGE
        if xid in self.goals or xid in self.height.going:
            return ErrorID.BUSY
        if self._landed(xid):
            return ErrorID.XBOT_LANDED
        self.goals[xid] = [place, finished, None, heading, tuple(then)]
        self._next = -INF                          # routed at the next tick
        return ErrorID.NONE

    def visit(self, xid, chain, finished, aside=(), then=()):
        """A station visit as one goal: to ``chain[0]`` (the station's dock) by way of the rest of
        ``chain`` (its queue, the place next to the dock first), stopping in the queue as long as the places
        ahead are taken; ``aside``: places to wait on should it stand on another station's dock with no
        place of the queue free (no holding one station while waiting for another). ``finished(ok, error,
        None)`` once at the dock. ``then``: the stations after (``submit``)."""
        if xid in self.goals or xid in self.height.going:
            return ErrorID.BUSY
        if any(p not in self.graph.places for p in chain):
            return ErrorID.OUT_OF_RANGE
        if self._landed(xid):
            return ErrorID.XBOT_LANDED
        self.goals[xid] = [chain[0], finished, None, None, tuple(then)]
        self.visits[xid] = (tuple(chain), tuple(a for a in aside if a in self.graph.places))
        self._next = -INF
        return ErrorID.NONE

    def land(self, xid, finished):
        """Set the shuttle down where it stands (``planar.height``): one with no goal and standing still;
        ``finished(ok, error, None)`` once landed."""
        return self._height(xid, True, None, finished)

    def levitate(self, xid, finished, z=None):
        """Lift the shuttle off the table, to height ``z`` (m; None: the hover height), or change its height;
        ``finished(ok, error, None)`` once there."""
        return self._height(xid, False, z, finished)

    def _height(self, xid, land, z, finished):
        track = self.executor.tracks.get(xid)
        if xid in self.goals or (track is not None and track.running):
            return ErrorID.BUSY
        return self.height.start(xid, land, z, finished, self._now, self.driver.read().get(xid))

    def _landed(self, xid):
        r = self.driver.read().get(xid)
        return r is not None and r.landed

    def cancel(self, xid):
        """Its goal dropped (not finished): it stands where its move in flight ends."""
        self.goals.pop(xid, None)
        self.visits.pop(xid, None)
        self.targets.pop(xid, None)
        self._next = -INF

    def halt(self, now):
        """Every goal dropped (not finished): each shuttle stops where its move in flight ends."""
        self.goals.clear()
        self.visits.clear()
        self.targets.clear()
        self._plan(now)

    @property
    def still(self):
        """No shuttle moving, landing or being lifted."""
        return not self.height.going and not any(t.running for t in self.executor.tracks.values())

    def lay_out(self, graph):
        """Another route graph of the same table (a station moved), while it stands: ``halt`` first, then once it is
        ``still`` and every shuttle stands on a place of the new graph. ValueError if one of these does not hold."""
        if self.goals or not self.still:
            raise ValueError("the shuttles are moving")
        off = [x for x, r in self.driver.read().items() if r.state != "off" and graph.place_at(r.x, r.y) is None]
        if off:
            raise ValueError(f"shuttles {off} stand on no place of the new route layout")
        old = self.planner
        self.graph, self.layout = graph, graph.layout
        self.planner = Planner(graph, self.timing, self.margin)
        for name in ("quantum", "simple", "keep_clear", "keep_s"):
            setattr(self.planner, name, getattr(old, name))
        self.planner.no_turn |= {spot for spot in old.no_turn if spot in graph.places}
        self.executor = Executor(graph, self.driver, self.timing, self._event)
        self.timelines, self._prefer = {}, {}

    def tick(self, now):
        self._now = now
        self.height.tick(now)
        self.executor.tick(now)
        if self.executor.refused:                  # a turn the table refused: not planned there again
            for xid, spot in self.executor.refused.items():
                if spot not in self.planner.no_turn:
                    log.warning("xbot %d: the table would not turn it on %s; no turns planned there", xid, spot)
                self.planner.no_turn.add(spot)
            self.executor.refused = {}
            self._next = -INF                      # routed again now, turning elsewhere
        for xid in list(self.goals):
            place, finished, unrouted = self.goals[xid][:3]
            if self._there(xid, place):
                del self.goals[xid]
                self.visits.pop(xid, None)
                self.targets.pop(xid, None)
                finished(True, None, None)
            elif unrouted is not None and now - unrouted > self.blocked_s:
                del self.goals[xid]
                self.visits.pop(xid, None)
                self.targets.pop(xid, None)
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

    def _targets(self, starts):
        """Each visiting shuttle's place for now: of a station's visitors the first (``priority``; of the ones
        standing in its queue only the front one) to the
        dock when it is free; the others, the ones in the queue front first, up the queue (not to the dock)
        as far as the places ahead are free, never past another, else where they are in it. A place once
        given is kept (the one sent to the dock keeps it unless it has had no route for ``PASS_S`` and
        another visitor can have it; the ones sent into the queue come before the ones newly come). One
        not in the queue with no place free there stands where it is, or, on another
        station's dock that another is to go to, waits aside (the free place of ``aside`` nearest its own
        station's dock). Taken: where shuttles with no goal stand, where the others are going, and a dock a
        visitor of another station stands on."""
        g = self.graph
        prev = self.targets
        taken = set()
        for xid, place in starts.items():
            if xid not in self.goals:
                taken |= g.places[place].cells
            elif xid not in self.visits:
                taken |= g.places[self.goals[xid][0]].cells
            elif g.places[place].kind == "dock" and place != self.visits[xid][0][0]:
                taken |= g.places[place].cells

        def free(p):
            return not (g.places[p].cells & taken)

        out, by_chain = {}, {}
        for xid in sorted(self.visits):
            if xid in starts:
                by_chain.setdefault(self.visits[xid][0], []).append(xid)
        for chain, xs in by_chain.items():
            rank_of = {p: i for i, p in enumerate(chain)}
            # with no route a while (another visitor waiting for the dock may stand in its only way), it
            # gives the dock up while there is another to take it
            stuck = {x for x in xs if self.goals[x][2] is not None and self._now - self.goals[x][2] >= PASS_S}
            if len(stuck) == len(xs):
                stuck = set()
            holder = [x for x in xs if prev.get(x) == chain[0] and x not in stuck]   # sent to the dock: it keeps it
            # the queue in its order: of the ones standing in it only the front one may have the dock (any
            # other would have to pass it, out and round); one coming from elsewhere, by priority
            lined = [x for x in xs if rank_of.get(starts[x], 0) > 0]
            front = min(lined, key=lambda x: (rank_of[starts[x]], x)) if lined else None
            fair = [x for x in xs if rank_of.get(starts[x], 0) == 0 or x == front]
            fair = [x for x in fair if x not in stuck] or fair
            first = holder[0] if holder else min(fair, key=lambda x: (self.priority(x), x))
            if free(chain[0]):
                out[first] = chain[0]
                taken |= g.places[chain[0]].cells

            def order(x):       # in the queue front first, then the ones sent into it (as far forward), the rest
                if starts[x] in rank_of:
                    return (0, rank_of[starts[x]], self.priority(x), x)
                if prev.get(x) in rank_of:
                    return (1, rank_of[prev[x]], self.priority(x), x)
                return (2, 0, self.priority(x), x)
            for x in sorted((x for x in xs if x not in out), key=order):
                rank = rank_of.get(starts[x], len(chain))
                best = None
                for i in range(rank - 1, 0, -1):
                    if not free(chain[i]):
                        break
                    best = chain[i]
                if best is None and rank < len(chain):
                    best = starts[x]                       # where it is in the queue
                out[x] = best
                if best is not None:
                    taken |= g.places[best].cells
        wanted = {c[0] for c, _ in self.visits.values()} | {gl[0] for x, gl in self.goals.items() if x not in self.visits}
        for x in sorted(x for x, p in out.items() if p is None):
            here, (chain, aside) = starts[x], self.visits[x]
            p = here
            if g.places[here].kind == "dock" and here in wanted:
                d = g.places[chain[0]]
                free_aside = [a for a in aside if free(a)]
                if free_aside:
                    p = min(free_aside, key=lambda a: abs(g.places[a].x - d.x) + abs(g.places[a].y - d.y))
            out[x] = p
            taken |= g.places[p].cells
        return out

    def _plan(self, now):
        g = self.graph
        readings = self.driver.read()
        res = WindowedReservations(self.margin, now + self.window_s)
        requests, stands, goal_of = [], {}, {}
        waiting = set()             # visitors with no place to go yet (dock taken, the queue ahead full)
        starts, off = {}, {}
        for xid in self.xids:
            r = readings.get(xid)
            if r is None:
                continue
            if r.state == "off":
                # switched off (hit something), maybe between slots, mid-move: it holds every slot it covers,
                # for good (counted as on one place, the others were routed into the rest of it)
                lay = g.layout
                cells = lay.cells_in(lay.square(r.x, r.y, r.rz))
                near = min(g.places.values(), key=lambda p: math.hypot(p.x - r.x, p.y - r.y))
                off[xid] = (near.name, cells)
                stands[xid] = (near.name, math.degrees(r.rz), now, [])
                res.add(xid, cells, now, INF, static=True)
                continue
            starts[xid] = self._start(xid, r, now)
        targets = self._targets({x: s[0] for x, s in starts.items()})
        self.targets = {x: p for x, p in targets.items()}
        for xid, (place, rz, t0, first) in starts.items():
            r = readings[xid]
            firsts = [first] if first is not None else []
            if first is not None:
                res.add(xid, first.cells, now, t0)
            goal = self.goals.get(xid)
            if goal is None or xid in self.pinned:     # (pinned: held where it is)
                stands[xid] = (place, rz, t0, firsts)
                res.add(xid, g.places[place].cells, t0, INF, static=True)
                continue
            goal_of[xid] = targets.get(xid, goal[0])
            wants = g.places[place].rz if g.places[place].rz is not None else goal[3]
            if first is not None and place == goal[0] and (wants is None or heading(wants) == heading(rz)):
                # its last move, under way: it stays where that ends, the others go round it (planned as if it
                # could still make way, it drove into its dock, out again for one passing, and back in)
                stands[xid] = (place, rz, t0, firsts)
                res.add(xid, g.places[place].cells, t0, INF, static=True)
                waiting.add(xid)
                continue
            if xid in self.visits and goal_of[xid] == place and place != goal[0]:
                # nowhere to go yet (its station's dock taken, the queue ahead of it full): it does not move,
                # and is not searched for, until a place ahead frees; the others go round it
                stands[xid] = (place, rz, t0, firsts)
                res.add(xid, g.places[place].cells, t0, INF, static=True)
                waiting.add(xid)
                continue
            then = goal[4] if len(goal) > 4 else ()
            if then and xid in self.visits and goal_of[xid] != goal[0]:
                then = (g.places[goal[0]].station,) + then      # (in its station's queue: the dock next)
            req = Request(xid, self.priority(xid), place, rz, [], end=g.places[goal_of[xid]].station, t0=t0,
                          first=firsts, goal_rz=goal[3] if len(goal) > 3 and xid not in self.visits else None,
                          then=then)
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
            cells = off[xid][1] if xid in off else g.places[place].cells
            timelines[xid] = Timeline(xid, INF, list(firsts) + [Step("stay", place, place, t0, INF, rz, cells)])
        for xid, goal in self.goals.items():
            if xid in out or xid in waiting:        # (waiting its turn is not being blocked)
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
