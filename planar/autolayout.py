"""A route layout made from where the stations are: the docks and the waiting places, with a queue at the Infeed if need be.

A line is configured by putting its modules round the table; each module's AAS says where it works on the
product. ``lay_out`` turns those points into the route layout the planned mode takes (``planar.planned.RouteGraph``),
and ``assess`` says of any route layout, laid out or drawn by hand, whether it is a good one, in words an operator can
act on. Points in mm, headings in degrees.

    python -m planar.autolayout stations.json            # {"table": {"cols", "rows", "holes"}, "stations": {name: [x, y, rz]}}
    python -m planar.autolayout --check config/routes/lab-places.json

What is given and what is chosen:

* **Docks** are given: a station's dock is the point its module works at. A point off the table, in front of a flyway
  that has a station already, or overlapping another dock is left out, and why is said. So is one that shuts a station in,
  or is shut in itself: nobody drives over another station's dock, so between two others in a corner none may get there.
* **Waiting places** (``buffers``) are chosen: where a shuttle stands out of the way while its next station is taken, and
  an empty one until it is loaded. Any shuttle may stand on any of them, and leave in any order.
* **A queue at the Infeed** only where there are too few waiting places for every shuttle to stand somewhere: as short as
  it can be, straight where it can be, else with one bend. (Until 24 Dec 2026 it always had a place for every shuttle: a
  queue is a wall the others drive round. On 50 random lines of five modules and 2 to 6 shuttles, 17 got stuck with it
  and 3 without.)
* **A place for service**, where a person takes a shuttle off the table and puts it back, if the line has a point for it:
  the free slot near that point (``SERVICE_MM``) where a shuttle shuts the fewest ways, then the nearest. Nobody waits there,
  and the other places are chosen as if a shuttle stood on it.

* **A ready place** at each station (``ready_places``, from the route graph, not in the layout): the free slot beside its dock
  with the quickest way in, where the next shuttle for it waits turned as the dock wants while another is served there.

They are chosen so that nobody standing where the layout says to stand is in anybody's way: from every station there is
a way to every other, its turn included, with a shuttle on every other dock, queue place and waiting place (a
*well-formed* infrastructure: Cap, Vokrinek and Kleiner 2015), and from every waiting place to every station. Where the stations stand too close for that, a way that
is shut only while another station's dock is taken comes before one shut by a shuttle that waits: a dock frees by itself.
Of the choices as good, the one with the least travel, summed over all pairs of stations, is taken. It is a good start,
not the best there is: neither the product's sequence nor the traffic is looked at, which a simulation can do from here.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import heapq
import json
import math
import sys

from .layout import Layout, hull
from .lines import LineError
from .planned import HEADINGS, INF, TURN_SETTLE_S, RouteGraph, Timing, heading, layout_of, load_spec

INFEED = "Infeed"
DIRECT_MM = 400.0            # docks this near each other have a direct way, where nothing is between them
REACH_MM = 200.0             # a dock is entered and left from the free slots this near its centre (a slot and a half)
GAP_MM = 330.0               # the queue may start this far off: a slot left between, the way out of the dock
SERVICE_MM = 180.0           # the place for service is this near the point given for it
QUEUES = 6                   # the best queues for which waiting places are looked for
READY_MM = 310.0             # a ready place is this near its station's dock
TURN_BLOCKING_S = 1.0        # a turn in front of another station's dock counts this much longer: it is the way in there
UNREACHED_S = 10_000.0       # a pair of stations with no way between them counts this much: fewest first,
DOCK_SHUT_S = 100.0          # then those with a way only once another station's dock is free, then the travel


@dataclass
class LaidOut:
    """What ``lay_out`` made: the route layout, the stations left out (name: why) and what is not good about it."""
    spec: dict
    left_out: dict = field(default_factory=dict)
    problems: list = field(default_factory=list)


def lay_out(table: Layout, stations: dict, shuttles: int = 3, comment: str = "", service=None) -> LaidOut:
    """The route layout for ``stations`` ({name: (x, y, rz)}, rz None: turned any way) on ``table``, for this many
    shuttles. The first given come first where two are in each other's way; the ``Infeed`` (where the shuttles
    wait to be loaded) must be among them. ``service``: (x, y) mm of the line's service point, if it has one.
    LineError if there is no layout at all."""
    docks, left_out = _docks(table, stations)
    if INFEED not in docks:
        raise LineError(f"no {INFEED} on the table: {left_out.get(INFEED, 'no station of that name')}")
    if len(docks) < 2:
        raise LineError("a layout needs at least two stations on the table")
    for name in [n for n in docks if n != INFEED and not _beside(table, n, docks, REACH_MM, across=True)]:
        left_out[name] = "no free slot beside its point: a shuttle can neither get there nor leave"
        del docks[name]
    if _shut_in(table, docks):
        docks = _open(table, docks, left_out)
        if len(docks) < 2:
            raise LineError(f"no station that a shuttle gets to from the {INFEED}")
    spec = _spec(table, docks, comment)
    graph = RouteGraph(table, spec)                     # every free slot a place, to choose from
    ways, unserved = _Ways(graph), []
    if service is not None:
        graph.service = _service(ways, service)
        if graph.service is None:
            unserved = [f"no free place for a shuttle near the service point ({service[0]:g}, {service[1]:g}) mm"]
        else:
            spec["service"], ways.always = _mm(graph.places[graph.service]), ways.cells[graph.service]
    try:
        chosen = _choose(table, ways, docks, shuttles)
    except LineError:
        if not ways.always:
            raise
        ways.always = 0                                 # (no room with a shuttle at the service place: ``assess`` says so)
        chosen = _choose(table, ways, docks, shuttles)
    queue, waiting = chosen
    mm = lambda names: [_mm(graph.places[n]) for n in names]                                        # noqa: E731
    infeed = spec["stations"][INFEED]
    if queue:
        infeed["queue"] = mm(queue)
        del infeed["entry"]                             # by way of its queue
    for name, st in spec["stations"].items():           # out onto the queue's last place only, not by the Infeed's own
        kept = mm(queue[:-1] if name != INFEED else queue)
        st["exit"] = [p for p in st["exit"] if p not in kept]
        if "entry" in st:
            st["entry"] = [p for p in st["entry"] if p not in mm(queue)]
    spec["buffers"] = mm(waiting)
    try:
        graph = RouteGraph(table, spec)
    except LineError as e:                              # the queue for so many closes a station off
        raise LineError(f"no room on the table for {shuttles} shuttles beside the stations ({e})") from None
    problems = assess(graph, shuttles) + unserved
    for name, others in _in_line(table, docks).items():  # last: the places are to do without these ways
        spec["stations"][name]["exit"] += [list(docks[o][:2]) for o in others if o != INFEED or not queue]
    return LaidOut(spec, left_out, problems)


def _choose(table, ways, docks, shuttles) -> tuple[tuple, tuple]:
    """The Infeed's queue, the shortest with which every shuttle has a place, and the waiting places."""
    chosen = None
    for length in range(max(1, shuttles)):
        found = _with_queue(ways, _queues(table, ways.graph, docks, length), length, shuttles)
        chosen = found or chosen
        if found and 1 + len(found[0]) + len(found[1]) >= shuttles:
            return found
    if chosen is None or 1 + len(chosen[0]) + len(chosen[1]) < shuttles:
        raise LineError(f"no room on the table for {shuttles} shuttles beside the stations")
    return chosen


def assess(graph: RouteGraph, shuttles: int | None = None) -> list[str]:
    """What is not good about a route layout, in plain words; nothing: a shuttle standing anywhere the layout has one
    stand is in nobody's way."""
    found = []
    places = [q for st in graph.stations.values() for q in st.queue] + list(graph.buffers)
    docks, ways = {n: st.dock for n, st in graph.stations.items()}, _Ways(graph)
    named = lambda shut: "any station" if len(shut) == len(docks) - 1 else ", ".join(sorted(shut))    # noqa: E731
    for a in docks:
        shut = set(docks) - {a} - set(ways.trips(a, ways.taken([*docks.values(), *places])))
        never = shut - set(ways.trips(a, ways.taken(places))) if shut else set()
        if never:
            found.append(f"from {a} there is no way to {named(never)} while shuttles stand on the queue's and the waiting places")
        if shut - never:
            keeps = [d for d in docks if d != a and (shut - never - {d}) & set(
                ways.trips(a, ways.taken([v for n, v in docks.items() if n != d] + places)))]
            found.append(f"from {a} to {named(shut - never)} a shuttle waits until "
                         f"{' or '.join(keeps) + ' is' if keeps else 'the docks on its way are'} free")
    for b in graph.buffers:
        shut = set(docks) - ways.onward(b, ways.taken(places))
        if shut:
            x, y = _mm(graph.places[b])
            found.append(f"from the waiting place at ({x:g}, {y:g}) mm there is no way to {', '.join(sorted(shut))}")
    infeed = graph.stations.get(INFEED)
    if infeed is not None and infeed.queue:
        for b in graph.buffers:
            if ways.cells[b] & ways.moving_up(infeed.queue):
                x, y = _mm(graph.places[b])
                found.append(f"the waiting place at ({x:g}, {y:g}) mm is in the way of the Infeed's queue")
    if graph.service is not None:
        free, away = ways.taken(places), ways.onward(graph.service, ways.taken(places))
        x, y = _mm(graph.places[graph.service])
        if set(docks) - away:
            found.append(f"from the service place at ({x:g}, {y:g}) mm there is no way to {named(set(docks) - away)}")
        for a in docks:
            shut = set(ways.trips(a, free)) - set(ways.trips(a, free | ways.cells[graph.service]))
            if shut:
                found.append(f"with a shuttle at the service place there is no way from {a} to {named(shut)}")
    room = 1 + len(places)
    if shuttles and infeed is not None and room < shuttles:
        found.append(f"room for {room} shuttles to stand with nothing to do, there are {shuttles}")
    if not graph.buffers:
        found.append("no waiting place: a shuttle whose next station is taken stays where it is")
    return found


# What is given ------------------------------------------------------------------------------------------------

def _docks(table, stations) -> tuple[dict, dict]:
    """The stations that can be served, their docks as given, and the others with why not."""
    docks, left_out = {}, {}
    size, flyway = table.xbot_size * 1000, table.flyway_size * 1000
    for name, (x, y, rz) in stations.items():
        x, y = round(float(x), 3), round(float(y), 3)
        if not table.on_table(x / 1000, y / 1000):
            left_out[name] = f"its point ({x:g}, {y:g}) mm is not on the table (a shuttle there would hang over the edge)"
            continue
        front = (x // flyway, y // flyway)
        other = next((n for n, d in docks.items() if (d[0] // flyway, d[1] // flyway) == front
                      or (abs(d[0] - x) < size - 0.5 and abs(d[1] - y) < size - 0.5)), None)
        if other is not None:
            left_out[name] = f"its point ({x:g}, {y:g}) mm is in front of the same flyway as {other}'s"
            continue
        docks[name] = (x, y, None if rz is None else float(rz))
    return docks, left_out


def _spec(table, docks, comment="") -> dict:
    """The route layout of these docks alone: every free slot beside a dock a way in and out, nobody waiting anywhere."""
    links = {name: _beside(table, name, docks, REACH_MM, across=True) for name in docks}
    return {"comment": comment or "Laid out by planar.autolayout from where the stations are.",
            "variant": "laid out automatically", "free": True, "fine": True, "turnBlocking": TURN_BLOCKING_S,
            "table": {"cols": table.cols, "rows": table.rows, "holes": sorted([c, r] for c, r in table.holes)},
            "stations": {name: {"dock": list(d), "entry": links[name], "exit": links[name]} for name, d in docks.items()}}


def _shut_in(table, docks) -> list:
    """The stations with no way from the Infeed or none back to it, even with no other shuttle on the table."""
    ways = _Ways(RouteGraph(table, _spec(table, docks), check=False))
    there = ways.trips(INFEED, 0)
    return [n for n in docks if n != INFEED and (n not in there or INFEED not in ways.trips(n, 0))]


def _open(table, docks, left_out) -> dict:
    """The docks without those that shut one given before them in, or are shut in by them; why goes to ``left_out``."""
    kept = {INFEED: docks[INFEED]}
    for name, dock in docks.items():
        if name == INFEED:
            continue
        shut = _shut_in(table, {**kept, name: dock})
        if not shut:
            kept[name] = dock
        elif name in shut:
            by = [o for o in kept if o != INFEED and name not in _shut_in(
                table, {**{n: d for n, d in kept.items() if n != o}, name: dock})]
            left_out[name] = (f"shut in by {' and '.join(by) or 'the other docks'}: a shuttle can neither get there nor "
                              "leave, as none drives over another station's dock")
        else:
            left_out[name] = f"it would shut {' and '.join(shut)} in: no shuttle could get there or leave"
    return kept


def _beside(table, name, docks, reach, across=False) -> list:
    """The free slots within ``reach`` mm of a dock, the nearest first; the way there over another dock only with
    ``across`` (a way in or out for while that dock is free)."""
    x, y = (v / 1000 for v in docks[name][:2])
    boxes = {n: table.square(d[0] / 1000, d[1] / 1000) for n, d in docks.items()}
    found = []
    for cell in table.cells:
        cx, cy = table.center(cell)
        distance = math.hypot(cx - x, cy - y) * 1000
        if distance > reach or any(_over(table.square(cx, cy), box) for box in boxes.values()):
            continue
        way = hull(table.square(x, y), table.square(cx, cy))
        if table.footprint_of(way) <= table.cells and (
                across or not any(_over(way, box) for n, box in boxes.items() if n != name)):
            found.append((round(distance, 3), [round(cx * 1000, 3), round(cy * 1000, 3)]))
    return [p for _, p in sorted(found)]


def _in_line(table, docks) -> dict:
    """{station: those whose docks a shuttle gets to straight from its own}: near, and over no other dock on the way."""
    boxes = {n: table.square(d[0] / 1000, d[1] / 1000) for n, d in docks.items()}

    def straight(a, b):
        way = hull(boxes[a], boxes[b])
        return (math.dist(docks[a][:2], docks[b][:2]) <= DIRECT_MM and table.footprint_of(way) <= table.cells
                and not any(_over(way, box) for n, box in boxes.items() if n not in (a, b)))
    return {a: [b for b in docks if b != a and straight(a, b)] for a in docks}


def _over(a, b) -> bool:
    return a[0] < b[2] - 1e-4 and b[0] < a[2] - 1e-4 and a[1] < b[3] - 1e-4 and b[1] < a[3] - 1e-4


# What is chosen -----------------------------------------------------------------------------------------------

def _slots(graph) -> dict:
    """The free slots by their cell on the table, not the one for service: {(column, row): place}."""
    return {graph.routing.cell_at(p.x, p.y): n for n, p in graph.places.items() if p.kind == "slot" and n != graph.service}


def _service(ways, point) -> str | None:
    """The free slot near the service point where a shuttle shuts the fewest ways, then the nearest; never one that
    a shuttle could not leave again."""
    graph, nothing, found = ways.graph, _cost(ways, (), ()), []
    for n in _slots(graph).values():
        p = graph.places[n]
        away = math.hypot(p.x * 1000 - point[0], p.y * 1000 - point[1])
        if away <= SERVICE_MM and len(ways.onward(n, ways.taken([n]))) == len(graph.stations):
            found.append((round((_cost(ways, (), (n,)) - nothing) / DOCK_SHUT_S), round(away, 3), n))
    return min(found)[2] if found else None


def _with_queue(ways, queues, length, shuttles) -> tuple[tuple, tuple] | None:
    """(The best of the ``queues`` of this length, its waiting places): places for twice the shuttles but one in all, so
    that there is a choice. None: there is no such queue."""
    ranked = sorted(((_cost(ways, q, ()), bend, q) for bend, q in queues), key=lambda f: (f[0], f[1], f[2]))
    best, count = None, max(1, 2 * (shuttles - 1) - length)
    for _, bend, queue in ranked[:QUEUES]:
        cost, waiting = _waiting(ways, queue, count)
        # one waiting place too few counts as one pair of stations without a way
        found = (cost + DOCK_SHUT_S * (count - len(waiting)), bend, queue, waiting)
        if best is None or found[:2] < best[:2]:
            best = found
    return best and best[2:]


def standing(spec: dict) -> list:
    """Where shuttles can stand with nothing to do, [x, y] mm: the Infeed's dock, its queue, the waiting places."""
    infeed = spec["stations"][INFEED]
    return [infeed["dock"][:2], *infeed.get("queue", []), *spec.get("buffers", [])]


def _queues(table, graph, docks, length) -> list:
    """The queues the Infeed could have: [(bends, places)], the place next to the dock first."""
    if length < 1:
        return [(0, ())]
    slots = _slots(graph)
    starts = [table.cell_at(x / 1000, y / 1000) for x, y in _beside(table, INFEED, docks, GAP_MM)]
    found = set()
    for start in starts:
        for step in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            for bend_at in range(1, length + 1):                 # (``length``: no bend)
                for turn in ((step[1], step[0]), (-step[1], -step[0])) if bend_at < length else (step,):
                    cells = [start]
                    for k in range(1, length):
                        d = step if k < bend_at else turn
                        cells.append((cells[-1][0] + d[0], cells[-1][1] + d[1]))
                    if all(c in slots for c in cells):
                        found.add((int(bend_at < length), tuple(slots[c] for c in cells)))
    # not back along the dock: every place at least as far from it as the one before
    dock = graph.places[graph.stations[INFEED].dock]
    away = lambda n: math.hypot(graph.places[n].x - dock.x, graph.places[n].y - dock.y)              # noqa: E731
    return sorted(f for f in found if all(away(a) < away(b) for a, b in zip(f[1], f[1][1:])))


def _waiting(ways, queue, count) -> tuple[float, tuple]:
    """The waiting places for a queue, one after the other: each the free slot that costs the least travel."""
    graph = ways.graph
    chosen, cost, moving_up = (), _cost(ways, queue, ()), ways.moving_up(queue)
    for _ in range(count):
        options = [(_cost(ways, queue, chosen + (n,)), _far(graph, n), n) for n in sorted(_slots(graph).values())
                   if n not in queue and n not in chosen and not ways.cells[n] & moving_up]
        # never one it could not leave again (behind the queue, say: nobody drives over its places), nor one that shuts
        # another waiting place in
        least = next((o for o in sorted(options) if all(
            len(ways.onward(b, ways.taken([*queue, *chosen, o[2]]), queue)) == len(graph.stations)
            for b in (o[2], *chosen))), None)
        if least is None or least[0] >= cost + DOCK_SHUT_S:      # it would shut a way: rather one fewer
            break
        cost, chosen = least[0], chosen + (least[2],)
    return cost, chosen


def ready_places(graph) -> dict:
    """{station: the free slot where the next shuttle for it waits while its dock is taken, turned as the dock wants}: the
    one with the quickest way in, the travel it costs the others counted, among those where a shuttle shuts nobody's way
    (with one on every other dock). A station with a queue has none, nor one that takes a shuttle turned any way (the ends),
    nor one with no such slot near its dock."""
    ways = _Ways(graph)
    if graph.service is not None:
        ways.always = ways.cells[graph.service]
    infeed = graph.stations.get(INFEED)
    queue = infeed.queue if infeed is not None else ()
    nobody, found = _cost(ways, queue, ()), {}
    for name, st in graph.stations.items():
        if name == INFEED or st.queue or st.rz is None:
            continue
        dock, options = graph.places[st.dock], []
        others = ways.taken([o.dock for n, o in graph.stations.items() if n != name])
        for n in _slots(graph).values():
            p = graph.places[n]
            if n in queue or math.hypot(p.x - dock.x, p.y - dock.y) * 1000 > READY_MM or ways.cells[n] & ways.cells[st.dock]:
                continue
            way_in = ways._search(n, [heading(st.rz)], others, {st.dock: name}).get(name)
            if way_in is None:
                continue
            detour = _cost(ways, queue, (n,)) - nobody
            if detour < DOCK_SHUT_S / 2:                     # (more: it shuts a way)
                options.append((round(way_in + detour / len(graph.stations), 3), n))
        if options:
            found[name] = min(options)[1]
    return found


def _far(graph, name) -> float:
    """How far a place is from the stations, summed (a waiting place is best near them all)."""
    p = graph.places[name]
    docks = [graph.places[st.dock] for st in graph.stations.values()]
    return round(sum(abs(p.x - d.x) + abs(p.y - d.y) for d in docks), 6)


def _cost(ways, queue, waiting) -> float:
    """The travel between every two stations with every other dock, the queue and the waiting places taken (s)."""
    stations = ways.graph.stations
    standing = ways.taken([*queue, *waiting])
    taken = standing | ways.taken([st.dock for st in stations.values()])
    total = 0.0
    for a in stations:
        times = ways.trips(a, taken, queue)
        total += sum(times.values())
        missing = [b for b in stations if b != a and b not in times]
        if missing:
            later = ways.trips(a, standing, queue)
            total += sum(DOCK_SHUT_S + later[b] if b in later else UNREACHED_S for b in missing)
    return round(total, 6)


class _Ways:
    """The ways between the stations of a route graph, with a shuttle standing on some of its places. Which slots a
    move sweeps is kept as a number with a bit per slot (hundreds of searches choose a layout)."""

    def __init__(self, graph, timing=Timing()):
        self.graph = graph
        self.bit = {c: 1 << k for k, c in enumerate(sorted(graph.layout.cells))}
        self.cells = {n: self._bits(p.cells) for n, p in graph.places.items()}
        self.moves = {n: [(e.to, e.distance / timing.speed + timing.speed / timing.accel, self._bits(e.cells))
                          for e in graph.out[n]] for n in graph.places}
        self.quarter = timing.turn(math.pi / 2) + TURN_SETTLE_S
        self.always = 0                                # slots taken whatever else is (the place for service)

    def _bits(self, cells) -> int:
        return sum(self.bit[c] for c in cells)

    def taken(self, places) -> int:
        found = self.always
        for n in places:
            found |= self.cells[n]
        return found

    def moving_up(self, queue) -> int:
        """What the shuttles of the Infeed's queue sweep on their way up it and onto the dock."""
        lay, line = self.graph.layout, [self.graph.places[n] for n in (self.graph.stations[INFEED].dock, *queue)]
        return self._bits({c for a, b in zip(line, line[1:])
                           for c in lay.footprint_of(hull(lay.square(a.x, a.y), lay.square(b.x, b.y)))})

    def trips(self, station, taken, queue=None) -> dict:
        """{station: s} from this station's dock to the others (to the end of the Infeed's ``queue``, of their own
        else), a shuttle standing on every ``taken`` slot but where it starts and where it goes, turned as the dock
        there wants; the ones it cannot get to missing."""
        st = self.graph.stations[station]
        goals = {place: name for place, name in self._ends(queue).items() if name != station}
        return self._search(st.dock, [heading(st.rz)] if st.rz is not None else range(len(HEADINGS)), taken, goals)

    def onward(self, place, taken, queue=None) -> set:
        """The stations a shuttle gets to from this place whichever way it stands turned, one standing on every
        ``taken`` slot but where it starts and where it goes."""
        goals = self._ends(queue)
        return set.intersection(*(set(self._search(place, [h], taken, goals)) for h in range(len(HEADINGS))))

    def _ends(self, queue) -> dict:
        """{where a way to it ends: station}: the end of its queue (the Infeed's: ``queue`` if given), else its dock."""
        ends = {}
        for name, st in self.graph.stations.items():
            line = tuple(queue) if queue is not None and name == INFEED else st.queue
            ends[line[-1] if line else st.dock] = name
        return ends

    def _search(self, start, begin, taken, goals) -> dict:
        g = self.graph
        others = taken & ~self.cells[start]
        best = {(start, h): 0.0 for h in begin}
        heap = [(0.0, start, h) for h in begin]
        found = {}
        while heap and len(found) < len(goals):
            t, here, h = heapq.heappop(heap)
            if t > best[(here, h)]:
                continue
            spot = g.places[here].kind == "spot"
            if here in goals:                              # there: no way on through it
                rz = g.stations[goals[here]].rz
                if rz is None or heading(rz) == h:
                    found.setdefault(goals[here], t)
                continue
            steps = [(to, h, seconds, swept) for to, seconds, swept in self.moves[here]]
            if spot:
                steps += [(here, (h + d) % len(HEADINGS), self.quarter, self.cells[here]) for d in (1, -1)]
            for to, turned, seconds, swept in steps:
                if to in goals:
                    swept &= ~self.cells[to]
                elif g.places[to].kind in ("dock", "queue"):
                    continue
                when = t + seconds
                if not swept & others and when < best.get((to, turned), INF):
                    best[(to, turned)] = when
                    heapq.heappush(heap, (when, to, turned))
        return found


def _mm(place) -> list:
    return [round(place.x * 1000, 3), round(place.y * 1000, 3)]


# For a person -------------------------------------------------------------------------------------------------

def picture(graph: RouteGraph) -> str:
    """The layout as text, top row first, a character per 60 mm: a dock by its station's first letter, the queue by
    its numbers, ``w`` a waiting place, ``+`` the place for service, ``.`` free, a space where there is no flyway."""
    lay = graph.layout if graph.fine else graph.layout.fine()
    marks = {}
    for p in graph.places.values():
        letter = {"dock": (p.station or "?")[0], "queue": str(p.rank % 10)}.get(p.kind, "w" if p.name in graph.buffers else "+" if p.name == graph.service else None)
        if letter:
            marks.update({c: letter for c in lay.cells_in(lay.square(p.x, p.y))})
    n = lay.per_flyway
    return "\n".join("".join(marks.get((i, j), "." if (i, j) in lay.cells else " ") + " " for i in range(lay.cols * n)).rstrip()
                     for j in reversed(range(lay.rows * n)))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("file", help="the stations (JSON), or with --check a route layout")
    parser.add_argument("--check", action="store_true", help="say whether this route layout is a good one")
    parser.add_argument("--shuttles", type=int, default=3)
    parser.add_argument("--out", help="write the route layout here")
    args = parser.parse_args(argv)
    given = load_spec(args.file)
    try:
        if args.check:
            done = LaidOut(given, {}, assess(RouteGraph(layout_of(given), given), args.shuttles))
        else:
            done = lay_out(layout_of(given), given["stations"], args.shuttles, service=given.get("service"))
    except LineError as e:
        print(f"no layout: {e}")
        return 1
    print(picture(RouteGraph(layout_of(done.spec), done.spec)))
    for name, why in done.left_out.items():
        print(f"left out: {name}: {why}")
    print("\n".join(f"not good: {p}" for p in done.problems) or "good: every station can be reached with every other place taken")
    if args.out:
        with open(args.out, "w", encoding="utf-8", newline="\n") as f:
            f.write(json.dumps(done.spec, indent=1) + "\n")
    return 2 if done.problems else 0


if __name__ == "__main__":
    sys.exit(main())
