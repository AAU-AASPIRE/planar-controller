"""Planned mode: the table plans every shuttle's route in space and time from the plans the product
agents negotiated. Geometry in metres and seconds here; the route layout is given in mm and degrees.

In the reactive mode (the coordinator) a product agent sends its shuttle to a position when its step is
due, and the table finds paths for the goals it has at that moment. In the planned mode the transport
agent hands the table each unit's plan: the stations it visits in order, when each is booked and for how
long, and the unit's priority. The table routes all of them ahead:

* **The route graph** (``RouteGraph``) is directed, in XY: the lanes (one-way or both ways), each
  station's dock and queue, and the turn spots. A shuttle moves only along it: on a lane in its
  direction; into a station's queue only at the queue's tail and only to visit that station; forward in
  the queue to the dock; out of the dock onto a lane or straight into the next station's queue.
* **Turns** happen only on a turn spot, a flyway's centre. A turn takes the whole flyway (its four
  slots) while it lasts, so it is planned and reserved like a move; put turn spots off the lanes where
  the table allows, and the planner keeps a turn on a lane short of the traffic it would block.
* **Queues** grow from a station along fixed places: first come first served, no overtaking, no turning
  in a queue (a shuttle turns to the station's orientation before it joins), only shuttles that visit
  the station. Waiting is for docks, queues and plain slots: on a lane slot a plan waits at most
  ``WAIT_LIMIT_S['lane']``, on a turn spot at most ``WAIT_LIMIT_S['spot']``.
* **Plans in time** (``Planner``): the plans are routed one at a time in priority order (prioritized
  planning with safe intervals, SIPP). A route is a list of timed steps, each holding the slots it
  sweeps; a plan of lower priority is routed around the reservations of the ones above it.
  ``conflicts`` compares two routes in time: the slots both hold at overlapping times.
* **Executed by dependencies** (``Executor``): the times are estimates. A shuttle takes a step once every
  shuttle planned to hold the step's slots before it has left them (an action dependency graph), so a
  late step delays the steps behind it but never makes a collision. At a station a shuttle waits for the
  product agent's ``go`` (its step there done) before it leaves.
* **Re-planned** (``PlannedTable``): a new or changed plan, a reroute (a step failed: to the Outfeed or a
  reject place) or a shuttle late by more than ``replan_late_s`` at a station routes every plan again
  from where the shuttles are; a move in flight finishes first.
"""

import heapq
import itertools
import json
import logging
import math
from collections import defaultdict
from dataclasses import dataclass, field, replace

from .layout import POSITION_TOLERANCE_M, hull, overlap, wrap_angle
from .rounded_path import RoundedPath
from .lines import LineError, Lines, LineSpec, Lane, _points
from .mapf import Motion
from .statemachines import ErrorID

log = logging.getLogger(__name__)

INF = math.inf
MARGIN_S = 0.15            # reservations of two shuttles on a slot are kept this far apart in time
TURN_SETTLE_S = 0.1        # added to a turn's time
WAIT_LIMIT_S = {"spot": 1.0}   # the longest a plan keeps a shuttle waiting there (a lane slot: as long as it must)
REPLAN_LATE_S = 2.0        # a shuttle this late at a station: every plan routed again
HOLD_EXTRA_S = 2.0         # a station late: its step assumed to take this much longer each time
STATIC_S = 1.5             # a shuttle not yet routed holds where it stands at least this long
COMMIT_S = 8.0             # and, at a re-plan, the next this many seconds of its last route
NODE_LIMIT = 20_000        # states one route's search may expand (a route found takes some thousands)
HOME_NODE_LIMIT = 5_000    # and the way home from the last station (short)
TRAIL_WAIT_S = 0.4         # as the coordinator: not into the trail of a move with longer than this to go
OBSTACLE_AGAIN_S = 0.5     # a move the PMC stopped (an obstacle) is sent again no sooner
WHEN_S = 1.0               # on a place with a wait limit, arrivals this far apart are states of their own
AGAINST_FACTOR = 2.0       # free mode: a move against a lane's way is planned this much slower (a preference)
HEADINGS = (0.0, 90.0, 180.0, -90.0)
_END = object()            # (the search: a route's end with the way on counted)


def heading(rz_deg):
    """The index of the nearest quarter turn (0: 0 deg, 1: 90, 2: 180, 3: -90)."""
    return round(rz_deg / 90.0) % 4


class PlanError(ValueError):
    """A plan the table cannot route (a station it does not know, a shuttle off the route graph)."""


# --- the route graph ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Place:
    """Where a shuttle can be: a slot (on a lane or not), a turn spot, a station's dock or queue place."""
    name: str
    kind: str                  # lane, slot, spot, dock, queue
    x: float
    y: float
    cells: frozenset           # the slots a shuttle there covers
    station: str | None = None  # a dock's or queue place's: only shuttles visiting that station
    rz: float | None = None    # a dock's: the orientation a shuttle has there (degrees; None: any)
    rank: int = 0              # a queue place's: 1 next to the dock, 2 behind it, ...


@dataclass(frozen=True)
class Edge:
    """A move from one place to another along the graph."""
    frm: str
    to: str
    distance: float
    direction: tuple           # unit vector, rounded
    cells: frozenset           # the slots the move sweeps
    against: bool = False      # free mode: along a lane against its way (allowed, planned AGAINST_FACTOR slower)


@dataclass(frozen=True)
class Station:
    name: str
    dock: str                  # its dock's place
    queue: tuple               # its queue's places, the one next to the dock first
    rz: float | None           # degrees; None: any (a point of the line with no module: the Infeed, the Outfeed)


def load_spec(source):
    """A route layout from a file or JSON text: {"lanes", "turnSpots", "stations"} in mm and degrees."""
    text = source
    if not source.lstrip().startswith("{"):
        with open(source, encoding="utf-8-sig") as f:
            text = f.read()
    try:
        return json.loads(text)
    except json.JSONDecodeError as e:
        raise LineError(f"the route layout is not JSON: {e}") from None


def table_of(spec) -> tuple:
    """The table a route layout is for, from its ``table`` (``{"cols", "rows", "holes": [[c, r], ...]}``):
    (columns, rows, the missing flyways)."""
    t = spec["table"]
    return int(t["cols"]), int(t["rows"]), frozenset(tuple(h) for h in t.get("holes", []))


def layout_of(spec):
    """The ``Layout`` a route layout is for."""
    from .layout import Layout
    cols, rows, holes = table_of(spec)
    return Layout(cols=cols, rows=rows, holes=holes)


class RouteGraph:
    """The directed route graph of a table (``Layout``) and a route layout (``spec``)::

        {"lanes": [{"name", "points": [[x, y], ...], "oneWay"}],
         "turnSpots": [[x, y], ...],                         # flyway centres
         "unused": [[c, r], ...],                            # flyways left out (the table has them)
         "stations": {"<name>": {"dock": [x, y, rz], "queue": [[x, y], ...],   # next to the dock first
                                 "entry": [[x, y], ...], "exit": [[x, y], ...]}},
         "buffers": [[x, y], ...],                           # free slots to wait on
         "service": [x, y]}                                  # the free slot where a person takes a shuttle off

    ``unused``: flyways (column, row) the planner leaves out though the table has them (not ``holes``): no
    slot, turn spot or waiting place there, and no station or lane may lie in them; the shuttles go round.
    ``entry``: the places a shuttle joins the queue's tail (or the dock, without a queue) from; ``exit``:
    the places it leaves the dock to. Either may be a lane slot, another station's dock or queue tail, or
    a slot of neither (a link of its own: say, from the Outfeed to the Infeed's queue). LineError if the
    layout does not fit the table or a station cannot be reached from another.
    """

    def __init__(self, layout, spec, check=True):
        if isinstance(spec, str):
            spec = load_spec(spec)
        # fine (free mode): cells half an xbot wide (``layout`` then), so that a dock or a queue place may
        # stand on the half lines (60 mm) and be told apart from its neighbours; the free and lane slots stay
        # xbot-sized (``routing``), each a place of 2 x 2 cells
        self.fine = bool(spec.get("fine", False))
        self.routing = layout
        self.layout = layout.fine() if self.fine and layout.cell_size is None else layout
        self.spec = spec
        self.places = {}
        self.out = defaultdict(list)
        self.stations = {}
        self._by_xy = {}
        self._owner = {}       # slot: the place that has it (lanes, queues, docks)
        self.free = bool(spec.get("free", False))
        unknown = set(spec) - {"lanes", "turnSpots", "stations", "comment", "table", "free", "buffers", "variant",
                               "turnBlocking", "straight", "unused", "fine", "service"}
        # a turn whose square holds another station's dock or queue is planned this much longer (s): the
        # planner turns there only where it clearly pays (that station is blocked meanwhile)
        self.turn_blocking = float(spec.get("turnBlocking", 0.0))
        if unknown:
            raise LineError(f"the route layout: unknown {', '.join(sorted(unknown))}")
        if self.fine and not self.free:
            raise LineError("fine: in free mode only")
        if "table" in spec and table_of(spec) != (layout.cols, layout.rows, frozenset(layout.holes)):
            cols, rows, holes = table_of(spec)
            raise LineError(f"the route layout is for a table of {cols} x {rows} flyways"
                            f"{', ' + str(sorted(holes)) + ' missing' if holes else ', none missing'}; this table is "
                            f"{layout.cols} x {layout.rows}"
                            f"{', ' + str(sorted(layout.holes)) + ' missing' if layout.holes else ', none missing'}")
        unused = spec.get("unused", [])
        if not (isinstance(unused, list) and all(isinstance(f, list) and len(f) == 2 for f in unused)):
            raise LineError("unused: a list of [column, row] flyways")
        self.unused = frozenset(tuple(f) for f in unused)
        if self.unused - set(layout.flyways):
            raise LineError(f"unused: {sorted(self.unused - set(layout.flyways))} not flyways of this table")
        self.unused_cells = frozenset(c for f in self.unused for c in self.layout.flyway_cells(f))
        lanes, strict = [], set()
        for k, lane in enumerate(spec.get("lanes") or []):
            name = str(lane.get("name", f"lane {k + 1}"))
            lanes.append(Lane(name, _points(lane.get("points"), f"{name}: points", 2), bool(lane.get("oneWay", False))))
            if lane.get("strict"):                 # free mode: its way only, never against it
                strict.add(name)
        if not lanes and not self.free:
            raise LineError("the route layout: lanes, at least one")
        self.lines = Lines(LineSpec(tuple(lanes), (), (), json.dumps(spec)), self.routing) if lanes else None
        self.lane_cells = self.lines.lane_cells if lanes else frozenset()      # routing slots
        self.lane_fine = frozenset(f for c in self.lane_cells for f in self._fine_of(c))
        self.strict_cells = frozenset(c for lane, cells in (self.lines.lanes if lanes else ()) if lane.name in strict
                                      for c in cells)
        for _, cells in (self.lines.lanes if lanes else ()):
            for c in cells:
                if self._slot_name(c) not in self.places:
                    self._add(Place(self._slot_name(c), "lane", *self.routing.center(c), self._fine_of(c)))
        for lane, cells in (self.lines.lanes if lanes else ()):
            for a, b in zip(cells, cells[1:]):
                self._link(self._slot_name(a), self._slot_name(b))
                if not lane.one_way:
                    self._link(self._slot_name(b), self._slot_name(a))
        stations = spec.get("stations") or {}
        if not isinstance(stations, dict) or not stations:
            raise LineError("the route layout: stations, at least one")
        if not self.free:
            for x, y in _points(spec.get("turnSpots", []), "turnSpots", 0):
                self._spot(x, y)
        for name, st in stations.items():
            self._station(name, st)
        if self.free:
            self._free_slots()
        for name, st in stations.items():
            self._station_links(name, st)
        if self.free:
            self._free_links()
            spots = spec.get("turnSpots", "all")
            # free: "all" every flyway's centre (as the coordinator turns), "junctions" every point where four
            # flyways meet, "all+junctions" both, or a list of such points (mm)
            if isinstance(spots, str):
                if spots not in ("all", "junctions", "all+junctions"):
                    raise LineError(f"turnSpots: all, junctions, all+junctions or a list of points, not {spots!r}")
                if spots in ("all", "all+junctions"):
                    for fw in sorted(layout.flyways):
                        if self._spot_cells_free(fw) and fw not in self.unused:
                            self._spot(*layout.flyway_center(fw))
                if spots in ("junctions", "all+junctions"):
                    for jx, jy in layout.junctions:
                        if self._spot_cells_free_at((jx, jy)) and not self.layout.spot_cells((jx, jy)) & self.unused_cells:
                            self._spot(jx, jy)
            else:
                for x, y in _points(spots, "turnSpots", 0):
                    self._spot(x, y)
            if spec.get("straight"):
                self._straight_links()
        self.buffers = []
        for x, y in _points(spec.get("buffers", []), "buffers", 0):
            name = self._by_xy.get(self._xy_key(x, y))
            if name is None or self.places[name].kind != "slot":
                raise LineError(f"buffers: {self._mm(x, y)} is not a free slot")
            self.buffers.append(name)
        self.service = None                          # where a person takes a shuttle off the table and puts it back
        for x, y in _points([spec["service"]] if spec.get("service") else [], "service", 0):
            self.service = self._by_xy.get(self._xy_key(x, y))
            if self.service is None or self.places[self.service].kind != "slot" or self.service in self.buffers:
                raise LineError(f"service: {self._mm(x, y)} is not a free slot of its own")
        # each turn spot: the stations whose dock or queue its square holds
        station_of_cell = {c: p.station for p in self.places.values() if p.kind in ("dock", "queue") for c in p.cells}
        self.spot_stations = {p.name: frozenset(station_of_cell[c] for c in p.cells if c in station_of_cell)
                              for p in self.places.values() if p.kind == "spot"}
        # the slots to keep clear (``Planner.keep_clear``): lane and free slots in a flyway with a turn spot
        # (a shuttle turning there needs the whole flyway) or a station's dock (the way in and out)
        fs = self.layout.flyway_size
        flyway = lambda c: tuple(int(v // fs) for v in self.layout.center(c))
        dock_flyways = {flyway(c) for p in self.places.values() if p.kind == "dock" for c in p.cells}
        spot_cells = {c for p in self.places.values() if p.kind == "spot" for c in p.cells}
        self.keep_clear = frozenset(n for n, p in self.places.items() if p.kind in ("slot", "lane")
                                    and any(c in spot_cells or flyway(c) in dock_flyways for c in p.cells))
        self.reverse = defaultdict(list)
        for edges in self.out.values():
            for e in edges:
                self.reverse[e.to].append(e)
        if check:
            self._check_reachable()
        self._dist_cache = {}

    # building

    def _fine_of(self, cell):
        """The cells under a routing slot: itself, or (``fine``) the 2 x 2 under it."""
        if self.layout is self.routing:
            return frozenset([cell])
        return self.layout.cells_in(self.routing.cell_box(cell))

    def _place_cells(self, x, y):
        """The cells of a waiting place centred here: a routing slot's, or (``fine``) the 2 x 2 under a point
        of the half lines; None if it is neither."""
        if not self.fine:
            cell = self.routing.cell_at(x, y)
            return None if cell is None else frozenset([cell])
        lay = self.layout
        n = round(lay.xbot_size / lay.pitch)
        half = lay.xbot_size / 2
        aligned = all(abs((v - half) / lay.pitch - round((v - half) / lay.pitch)) < 1e-6 for v in (x, y))
        cells = lay.cells_in(lay.square(x, y))
        return cells if aligned and lay.on_table(x, y) and len(cells) == n * n else None

    def _slot_name(self, cell):
        return f"{cell[0]},{cell[1]}"

    def _xy_key(self, x, y):
        return (round(x * 1000), round(y * 1000))

    def _add(self, place):
        if place.cells & self.unused_cells:
            raise LineError(f"{place.name}: in an unused flyway")
        for c in place.cells:
            if place.kind != "spot" and c in self._owner:
                raise LineError(f"{place.name}: slot {c} is already {self._owner[c]}'s")
        self.places[place.name] = place
        key = self._xy_key(place.x, place.y)
        # a turn spot on a dock or queue place (a flyway's centre, fine): the point is the dock's, not the spot's
        if place.kind != "spot" or key not in self._by_xy:
            self._by_xy[key] = place.name
        if place.kind != "spot":
            for c in place.cells:
                self._owner[c] = place.name

    def _link(self, a, b, against=False):
        pa, pb = self.places[a], self.places[b]
        lay = self.layout
        dx, dy = pb.x - pa.x, pb.y - pa.y
        d = math.hypot(dx, dy)
        if d < 1e-9:
            return
        swept = lay.cells_in(hull(lay.square(pa.x, pa.y), lay.square(pb.x, pb.y))) | pa.cells | pb.cells
        if not swept <= lay.cells:
            raise LineError(f"from {a} to {b}: leaves the table")
        direction = (round(dx / d, 3), round(dy / d, 3))
        if any(e.to == b for e in self.out[a]):
            return
        self.out[a].append(Edge(a, b, d, direction, frozenset(swept), against))

    def _mm(self, x, y):
        return f"({x * 1000:g}, {y * 1000:g}) mm"

    def _spot(self, x, y):
        lay = self.layout
        spot = lay.spot_at(x, y)                   # a flyway's centre, or (free mode) where four flyways meet
        if spot is None or (not self.free and lay.flyway_at(x, y) is None):
            raise LineError(f"turnSpots: {self._mm(x, y)} is not a flyway's centre"
                            f"{' or where four flyways meet' if self.free else ''} (the only places a shuttle turns)")
        cx, cy = spot
        cells = lay.spot_cells(spot)               # the square one flyway wide around it: a turn sweeps it
        name = f"T:{round(cx * 1000)},{round(cy * 1000)}"
        self._add(Place(name, "spot", cx, cy, cells))
        near = set()
        for c in cells:
            near.add(c)
            near.update(lay.adjacency[c])
        if self.free:
            # free: from and to its own flyway's free slots, lane slots and dock (no turning in a queue)
            lanes = sorted(c for c in cells if c in self._owner and self.places[self._owner[c]].kind in ("slot", "lane",
                                                                                                         "dock"))
        else:
            lanes = sorted(c for c in near if c in self.lane_cells)
        if not lanes:
            raise LineError(f"turnSpots: {self._mm(x, y)}: no {'free' if self.free else 'lane'} slot on or beside its flyway")
        for c in lanes:
            place = self._owner.get(c, self._slot_name(c))      # (a dock: its own name)
            self._link(place, name)
            self._link(name, place)
        if self.free:
            # turned on a station's flyway, straight on into its queue there (no turning in a queue)
            for c in sorted(cells):
                q = self._owner.get(c)
                if q is not None and self.places[q].kind == "queue":
                    self._link(name, q)

    def _station(self, name, st):
        lay = self.layout
        known = {"dock", "queue", "entry", "exit"}
        if not isinstance(st, dict) or set(st) - known:
            raise LineError(f"stations.{name}: an object with dock, queue, entry, exit")
        dock = st.get("dock")
        if not (isinstance(dock, list) and len(dock) == 3):
            raise LineError(f"stations.{name}: dock is [x, y, rz] in mm and degrees (rz null: any orientation)")
        x, y = dock[0] / 1000.0, dock[1] / 1000.0
        rz = None if dock[2] is None else float(dock[2])
        if not lay.on_table(x, y):
            raise LineError(f"stations.{name}: the dock {self._mm(x, y)} is not on the table")
        cells = lay.cells_in(lay.square(x, y))
        if cells & self.lane_fine:
            raise LineError(f"stations.{name}: the dock {self._mm(x, y)} is on a lane (a shuttle held there would block it)")
        flyway = (math.floor(x / lay.flyway_size), math.floor(y / lay.flyway_size))
        other = getattr(self, "_fronts", {}).get(flyway)
        if other is not None:
            raise LineError(f"stations.{name}: its dock is in front of flyway {flyway}, as {other}'s: one station "
                            f"in front of a flyway")
        self._fronts = {**getattr(self, "_fronts", {}), flyway: name}
        self._add(Place(f"D:{name}", "dock", x, y, cells, station=name, rz=rz))
        queue = []
        for k, (qx, qy) in enumerate(_points(st.get("queue", []), f"stations.{name}: queue", 0), start=1):
            cells = self._place_cells(qx, qy)
            if cells is None:
                raise LineError(f"stations.{name}: queue place {self._mm(qx, qy)} is not a slot's centre"
                                f"{' or a point of the 60 mm half lines' if self.fine else ''}")
            if cells & self.lane_fine:
                raise LineError(f"stations.{name}: queue place {self._mm(qx, qy)} is on a lane")
            qname = f"Q:{name}:{k}"
            self._add(Place(qname, "queue", qx, qy, cells, station=name, rank=k))
            queue.append(qname)
        self.stations[name] = Station(name, f"D:{name}", tuple(queue), rz)

    def _resolve(self, x, y, what):
        """The place at this point: one there already, or a slot of no place (a link of its own)."""
        found = self._by_xy.get(self._xy_key(x, y))
        if found is not None:
            return found
        cell = self.routing.cell_at(x, y)
        if cell is None:
            raise LineError(f"{what}: {self._mm(x, y)} is no slot's centre, dock or turn spot")
        cells = self._fine_of(cell)
        taken = sorted(c for c in cells if c in self._owner)
        if taken:
            raise LineError(f"{what}: {self._mm(x, y)} is part of {self._owner[taken[0]]}")
        self._add(Place(self._slot_name(cell), "slot", x, y, cells))
        return self._slot_name(cell)

    def _station_links(self, name, st):
        station = self.stations[name]
        chain = list(reversed(station.queue)) + [station.dock]      # the tail first
        for a, b in zip(chain, chain[1:]):
            self._link(a, b)
        least = 0 if self.free else 1         # free: entered and left from any free neighbour besides
        entries = _points(st.get("entry", []), f"stations.{name}: entry", least)
        exits = _points(st.get("exit", []), f"stations.{name}: exit", least)
        for x, y in entries:
            self._link(self._resolve(x, y, f"stations.{name}: entry"), chain[0])
        for x, y in exits:
            self._link(station.dock, self._resolve(x, y, f"stations.{name}: exit"))

    def _spot_cells_free_at(self, spot):
        """Free mode: has the square round this spot a slot to turn from (a free one, a lane's or a dock's)?"""
        return any(c in self._owner and self.places[self._owner[c]].kind in ("slot", "lane", "dock")
                   for c in self.layout.spot_cells(spot))

    def _spot_cells_free(self, flyway):
        """Free mode: has this flyway a slot to turn from (a free one, a lane's or a dock's)?"""
        return any(c in self._owner and self.places[self._owner[c]].kind in ("slot", "lane", "dock")
                   for c in self.layout.flyway_cells(flyway))

    def _straight_links(self):
        """Free mode, ``straight``: straight moves along the lines through the flyways' centres, from a turn
        spot on a flyway's centre to the next along its row or column (across the table straight, turned where
        it must be, not slot by slot with a step aside onto each centre), and from a dock to the place in line
        beside it (a dock, a queue place or a free slot: along the edge to the next station, not out through
        its turn spot and round the ring; never back into its own queue)."""
        lay = self.layout
        fs = round(lay.flyway_size * 1000)
        centres = {}
        for n, p in self.places.items():
            x, y = round(p.x * 1000), round(p.y * 1000)
            if p.kind == "spot" and x % fs == fs // 2 and y % fs == fs // 2:
                centres[(x, y)] = n
        for (x, y), a in sorted(centres.items()):
            for dx, dy in ((fs, 0), (0, fs)):
                b = centres.get((x + dx, y + dy))
                if b is not None:
                    self._link(a, b)
                    self._link(b, a)
        for d in [p for p in self.places.values() if p.kind == "dock"]:
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                # the place beside: touching it, or (fine) the first across a gap up to a shuttle wide (as on
                # xbot-sized cells, where a dock off the slots covers two and touches the next)
                for k in (range(1, 2 + round(self.layout.xbot_size / self.layout.pitch)) if self.fine else (1,)):
                    beside = {(i + di * k, j + dj * k) for i, j in d.cells} - d.cells
                    owners = sorted({self._owner[c] for c in beside if c in self._owner} - {d.name})
                    if owners:
                        break
                for o in owners:
                    q = self.places[o]
                    if q.kind not in ("slot", "queue", "dock"):
                        continue
                    if not (math.isclose(q.x, d.x) if dj else math.isclose(q.y, d.y)):
                        continue                    # not in line: a step aside, not straight on
                    if not (q.kind == "queue" and q.station == d.station):
                        self._link(d.name, o)
                    self._link(o, d.name)

    def _free_slots(self):
        """Free mode: every slot not a lane's, a dock's or a queue's is a place of its own."""
        lay = self.routing
        for c in sorted(lay.cells):
            cells = self._fine_of(c)
            if not any(f in self._owner for f in cells) and not cells & self.unused_cells:
                self._add(Place(self._slot_name(c), "slot", *lay.center(c), cells))

    def _free_links(self):
        """Free mode: a shuttle moves between any two neighbouring slots, both ways, except back from a
        dock into its own queue and backwards in a queue. A lane is a preferred way (a highway, joined and
        left anywhere): against it a move is planned ``AGAINST_FACTOR`` slower, so that a shuttle waiting on
        a lane cannot wall a corner of the table off. A dock or a queue place is entered from any free
        neighbour (``allowed`` keeps out the shuttles not visiting its station)."""
        lay = self.routing
        single = {}                         # routing slot: the place that is exactly it
        for p in self.places.values():
            if p.kind == "spot":
                continue
            c = lay.cell_at(p.x, p.y)
            if c is not None and p.cells == self._fine_of(c):
                single[c] = p.name
        for c, a in single.items():
            pa = self.places[a]
            for d in lay.adjacency[c]:
                b = single.get(d)
                if b is None:
                    continue
                pb = self.places[b]
                if pa.kind == "lane" and pb.kind == "lane":
                    linked = any(e.to == a for e in self.out[b])
                    if linked and not any(e.to == b for e in self.out[a]):
                        if not (c in self.strict_cells and d in self.strict_cells):
                            self._link(a, b, against=True)     # against the lane's way (a strict lane: never)
                    elif not linked and not any(e.to == b for e in self.out[a]):
                        self._link(a, b)                   # two lanes side by side: across
                    continue
                if pa.station is not None and pa.station == pb.station:
                    continue                    # within a station: its chain (forwards)
                self._link(a, b)

    def _check_reachable(self):
        """Every station can be reached from another and left for another (not every one from every one:
        the Infeed, say, only from the Outfeed)."""
        if len(self.stations) < 2:
            return
        for a in self.stations.values():
            others = [b for b in self.stations.values() if b is not a]
            if all(self.travel(b.dock, a.dock, station=a.name) == INF for b in others):
                raise LineError(f"stations: no way to {a.name}'s dock from any other station (mind the one-way lanes)")
            if all(self.travel(a.dock, b.dock, station=b.name) == INF for b in others):
                raise LineError(f"stations: no way from {a.name}'s dock to any other station (mind the one-way lanes)")

    # using

    def place_at(self, x, y, tolerance=0.002):
        """The place whose centre this is (within tolerance), or None."""
        found = self._by_xy.get(self._xy_key(x, y))
        if found is not None:
            return found
        best = min(self.places.values(), key=lambda p: math.hypot(p.x - x, p.y - y))
        return best.name if math.hypot(best.x - x, best.y - y) <= tolerance else None

    def allowed(self, place, station, end=None):
        """May a shuttle on its way to station (end: and ending at) enter this place?"""
        owner = self.places[place].station
        return owner is None or owner == station or (station is None and owner == end)

    def distances_to(self, target, speed):
        """{place: the least cruise time to target} along the graph (a lower bound: no stops, no turns)."""
        key = (target, speed)
        if key not in self._dist_cache:
            dist = {target: 0.0}
            heap = [(0.0, target)]
            while heap:
                d, v = heapq.heappop(heap)
                if d > dist[v]:
                    continue
                for e in self.reverse[v]:
                    nd = d + e.distance / speed
                    if nd < dist.get(e.frm, INF):
                        dist[e.frm] = nd
                        heapq.heappush(heap, (nd, e.frm))
            self._dist_cache[key] = dist
        return self._dist_cache[key]

    def travel(self, a, b, station=None, speed=0.5):
        """The least cruise time from a to b, entering only places open to a shuttle going to station."""
        dist = {a: 0.0}
        heap = [(0.0, a)]
        while heap:
            d, v = heapq.heappop(heap)
            if v == b:
                return d
            if d > dist[v]:
                continue
            for e in self.out[v]:
                if not self.allowed(e.to, station):
                    continue
                nd = d + e.distance / speed
                if nd < dist.get(e.to, INF):
                    dist[e.to] = nd
                    heapq.heappush(heap, (nd, e.to))
        return INF

    def describe(self):
        """The graph as text, top row first: lane arrows, D a dock, digits a queue, T a turn spot's flyway,
        s a linking slot, # an unused slot, . a hole."""
        lay = self.layout
        marks = {}
        arrows = {(1, 0): ">", (-1, 0): "<", (0, 1): "^", (0, -1): "v"}
        for p in self.places.values():
            if p.kind == "lane":
                outs = {(round(e.direction[0]), round(e.direction[1])) for e in self.out[p.name]
                        if self.places[e.to].kind == "lane" and not e.against}
                for c in p.cells:
                    marks[c] = arrows.get(next(iter(outs)), "+") if len(outs) == 1 else "+"
        for p in self.places.values():
            for c in p.cells:
                if p.kind == "dock":
                    marks[c] = "D"
                elif p.kind == "queue":
                    marks[c] = str(p.rank % 10)
                elif p.kind == "slot":
                    marks[c] = "s"
                elif p.kind == "spot":
                    marks.setdefault(c, "T")
        rows = []
        for j in reversed(range(lay.rows * lay.per_flyway)):
            rows.append("".join(marks.get((i, j), "#") if (i, j) in lay.cells else "."
                                for i in range(lay.cols * lay.per_flyway)))
        return "\n".join(rows)


# --- plans and routes --------------------------------------------------------------------------

@dataclass(frozen=True)
class Timing:
    """How fast shuttles move and turn: m/s, m/s^2, rad/s, rad/s^2 (the coordinator's defaults)."""
    speed: float = 0.5
    accel: float = 2.0
    turn_speed: float = 3.0
    turn_accel: float = 10.0

    def move(self, distance, from_rest=True):
        """A move's time: from rest (and to rest), or carrying on in the same direction at speed."""
        if from_rest:
            return Motion(speed=self.speed, accel=self.accel).travel_time(distance)
        return distance / self.speed

    def turn(self, angle_rad):
        return Motion(speed=self.turn_speed, accel=self.turn_accel).travel_time(abs(angle_rad)) + TURN_SETTLE_S


_visit_ids = itertools.count(1)


@dataclass(eq=False)
class Visit:
    """One station of a plan: its booked start (the table's clock, s) and how long its step should take.
    hold: the shuttle leaves only on the product agent's go."""
    station: str
    duration: float
    earliest: float = 0.0
    hold: bool = True
    id: int = field(default_factory=lambda: next(_visit_ids))


@dataclass
class Step:
    """One timed step of a route; it holds its cells from t0 to t1."""
    kind: str                  # move, turn, wait, dwell, stay
    frm: str
    to: str
    t0: float
    t1: float
    rz: float                  # degrees, after it
    cells: frozenset
    visit: Visit | None = None
    direction: tuple | None = None
    sent: bool = False         # a move in flight when the route was made


@dataclass
class Timeline:
    """A shuttle's route in time."""
    xid: int
    priority: object
    steps: list

    def visits(self):
        """[(visit, arrived, started, ended)] as planned."""
        out = []
        for k, s in enumerate(self.steps):
            if s.kind == "dwell":
                arrived = s.t0
                j = k - 1
                while j >= 0 and self.steps[j].kind == "wait" and self.steps[j].frm == s.frm:
                    arrived = self.steps[j].t0
                    j -= 1
                out.append((s.visit, arrived, s.t0, s.t1))
        return out

    @property
    def end(self):
        """When it reaches the place it stays on."""
        return self.steps[-1].t0 if self.steps else 0.0


@dataclass
class Request:
    """What the planner routes: a shuttle from start (place, rz deg, at t0) through its visits, ending in
    the end station's dock or queue (as far forward as is free) or, without one, at its last visit.
    first: steps already under way (a move in flight), put before its route."""
    xid: int
    priority: object
    start: str
    rz: float
    visits: list
    end: str | None = None
    t0: float = 0.0
    first: list = field(default_factory=list)
    goal_rz: float | None = None   # deg: turned so at its goal (where the place itself says nothing)
    then: tuple = ()               # the stations after its goal, in order: each way it may stand turned
    #                                at its goal costed by the way on through them alone (the whole trip)


@dataclass(frozen=True)
class Conflict:
    """Two routes holding the same slots at overlapping times."""
    a: int
    b: int
    cells: frozenset
    t0: float
    t1: float


class Reservations:
    """Who holds which slot when: {cell: [(t0, t1, xid, static)]}."""

    def __init__(self, margin=MARGIN_S):
        self.margin = margin
        self.by_cell = defaultdict(list)

    def add(self, xid, cells, t0, t1, static=False):
        for c in cells:
            self.by_cell[c].append((t0, t1, xid, static))

    def add_timeline(self, timeline):
        for s in timeline.steps:
            self.add(timeline.xid, s.cells, s.t0, s.t1)

    def drop_static(self, xid=None, keep=()):
        """Drop the statics of xid (None: of every shuttle but those in keep)."""
        for c, held in self.by_cell.items():
            self.by_cell[c] = [h for h in held if not h[3] or (h[2] != xid if xid is not None else h[2] in keep)]

    def copy(self):
        other = Reservations(self.margin)
        for c, held in self.by_cell.items():
            other.by_cell[c] = list(held)
        return other

    def blocked(self, cells, t0, t1, xid):
        """The latest end (plus the margin) of another's hold on these cells overlapping [t0, t1], or None."""
        m = self.margin
        latest = None
        for c in cells:
            for a, b, x, _ in self.by_cell.get(c, ()):
                if x != xid and a - m < t1 and t0 < b + m:
                    latest = b + m if latest is None else max(latest, b + m)
        return latest

    def safe_intervals(self, cells, xid, start=0.0):
        """The times these cells are free of others: [(from, to)], from start on."""
        m = self.margin
        held = sorted((a - m, b + m) for c in cells for a, b, x, _ in self.by_cell.get(c, ()) if x != xid)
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


def conflicts(a, b, margin=0.0):
    """Where two routes hold the same slots at overlapping times (each pair of steps once)."""
    out = []
    for sa in a.steps:
        for sb in b.steps:
            common = sa.cells & sb.cells
            if common and sa.t0 < sb.t1 + margin and sb.t0 < sa.t1 + margin:
                out.append(Conflict(a.xid, b.xid, common, max(sa.t0, sb.t0), min(sa.t1, sb.t1)))
    return out


class Planner:
    """Routes plans in priority order, each around the routes above it (SIPP)."""

    def __init__(self, graph, timing=Timing(), margin=MARGIN_S, node_limit=NODE_LIMIT):
        self.graph = graph
        self.timing = timing
        self.margin = margin
        self.node_limit = node_limit
        self.expanded = 0
        # Ties between routes about as quick (arrival times in the same ``quantum`` of seconds; 0: exactly
        # as quick) go to the one that keeps more of the route it had (``prefer``: its moves and turns) and,
        # with ``simple``, to the one with fewer changes of direction: a route is kept unless another is
        # clearly quicker, and of the quick ones the straightest is taken.
        self.quantum = 0.0
        self.simple = False
        self.no_turn = set()        # turn spots the table would not turn a shuttle on (found driving)
        # keep_clear: no waiting on a slot the graph keeps clear (a turn spot's flyway, a station's way in):
        # a shuttle goes through such a flyway without stopping, or waits before it (where it is);
        # keep_s: each move or turn off the route it had to the same goal ranks this many seconds worse
        # (the route kept, only re-timed, unless another is that much quicker)
        self.keep_clear = False
        self.keep_s = 0.0
        self._onwards = {}

    def onwards(self, place, then):
        """From ``place``, turned each of the four ways, on through the docks of the stations ``then`` in
        order, alone on the table: [s] by heading (INF: no way). Cached (the table's routes do not change)."""
        key = (place, tuple(then), frozenset(self.no_turn))
        if key not in self._onwards:
            furthest, expanded = getattr(self, "_furthest", 0), self.expanded
            costs = []
            for k in range(4):
                req = Request(0, 0, place, HEADINGS[k], [Visit(s, 0.0, hold=False) for s in then])
                tl = self._route(req, Reservations(self.margin), None)
                costs.append(INF if tl is None else max(b for _, _, b, _ in tl.visits()))
            self._furthest, self.expanded = furthest, expanded
            self._onwards[key] = costs
        return self._onwards[key]

    def plan(self, requests, fixed=(), alone=False, previous=None):
        """({xid: Timeline}, [requests not routed]). fixed: [(xid, cells, t0, t1)] held whatever (moves in
        flight). alone: each routed as if the others were not there (to compare: ``conflicts``).

        Shuttles standing in the same station's queue (or dock) are routed front first, whatever their
        priority: one behind cannot get past one ahead, so it must not be routed through it (first come,
        first served).

        One that cannot be routed around those above it (boxed in where it stands, say, or on its way into
        a place they were routed through) is routed first, and all again: its priority is raised for this
        plan. The routes with the fewest left unrouted are kept.

        previous: {xid: [(cells, t0, t1)]}, each shuttle's last route on its way to its next station, at most
        ``COMMIT_S`` ahead (not its way back to the end station: the end places are decided at each plan).
        Until a shuttle is routed again, that much of its last route is held for it: the ones above it are routed
        around what it was committed to, not through it (on a one-way lane one cannot let another pass
        but by going all the way round), and a re-plan changes as little as it must. A commitment is a
        preference: one that has gone stale (the shuttle ahead is late) can leave shuttles without a route,
        and then the plan is made again without them; the one routing more shuttles is kept."""
        order = self._queue_first(sorted(requests, key=lambda r: (r.priority, r.xid)))
        self._parked = self._parked_in(requests)
        if alone:
            self._previous = {}
            return self._plan(order, fixed, alone=True)
        best = self._attempts(order, fixed, previous or {})
        if best[1] and previous:
            loose = self._attempts(order, fixed, {})
            if len(loose[1]) < len(best[1]):
                best = loose
        return best

    def _attempts(self, order, fixed, previous):
        """The routes in this order, the one left unrouted first and all again while that helps."""
        self._previous = previous
        best = None
        for _ in range(2 * len(order)):
            out, failed = self._plan(order, fixed)
            if best is None or len(failed) < len(best[1]):
                best = (out, failed)
            if not failed or failed[0] is order[0]:
                break
            order = self._queue_first([failed[0]] + [r for r in order if r is not failed[0]])
        return best

    def _queue_first(self, order):
        """``order`` with each shuttle standing in a station's queue or dock after those ahead of it there."""
        where = {}
        for st in self.graph.stations.values():
            for rank, name in enumerate((st.dock,) + st.queue):
                where[name] = (st.name, rank)
        at = {r.xid: where[r.start] for r in order if r.start in where}
        out, placed = [], set()

        def place(r):
            if r.xid in placed:
                return
            placed.add(r.xid)
            if r.xid in at:
                station, rank = at[r.xid]
                for o in sorted((o for o in order if o.xid in at and at[o.xid][0] == station and at[o.xid][1] < rank),
                                key=lambda o: at[o.xid][1]):
                    place(o)
            out.append(r)
        for r in order:
            place(r)
        return out

    def _held(self, r):
        """Until when a shuttle not yet routed holds where it stands: its step there if it is at the
        station of its next visit, and then STATIC_S to get out. The ones above it may use the place after:
        routed later, it is made to leave in time."""
        if r.visits and self.graph.stations[r.visits[0].station].dock == r.start:
            v = r.visits[0]
            return max(r.t0, v.earliest) + v.duration + STATIC_S
        return r.t0 + STATIC_S

    def _plan(self, order, fixed, alone=False):
        """Two passes. First every shuttle through its stations, in ``order``, holding its last station only
        until it can leave. Then home to its end station's queue, in the order the shuttles finish: the
        first back stops furthest forward, the ones after it behind (first come, first served; routed in
        ``order`` instead, one routed early but back late would take a place ahead, and the ones back before
        it could only wait for it to pass, going round). A shuttle with nothing to do goes home at once."""
        if alone:
            out, failed = {}, []
            for r in order:
                tl = self.route(r, Reservations(self.margin))
                (failed.append(r) if tl is None else out.__setitem__(r.xid, tl))
            return out, failed
        res = Reservations(self.margin)
        for xid, cells, t0, t1 in fixed:
            res.add(xid, cells, t0, t1)
        for r in order:
            idle = r.end is not None and not r.visits          # stands where it is until routed home
            res.add(r.xid, self.graph.places[r.start].cells, r.t0, INF if idle else self._held(r), static=True)
            for cells, t0, t1 in self._previous.get(r.xid, ()):
                if t1 > r.t0:
                    res.add(r.xid, cells, max(t0, r.t0), t1, static=True)
        out, failed, finished = {}, [], []
        for r in order:
            if r.end is not None and not r.visits:
                finished.append((r.t0, r, None))
                continue
            res.drop_static(r.xid)
            tl = self.route(r, res, open_end=r.end is not None)
            if tl is None:
                failed.append(r)
                res.add(r.xid, self.graph.places[r.start].cells, r.t0, INF, static=True)
                continue
            out[r.xid] = tl
            res.add_timeline(tl)
            if r.end is not None:
                finished.append((tl.steps[-1].t0, r, tl))
        for when, r, tl in sorted(finished, key=lambda f: (f[0], f[1].priority, f[1].xid)):
            res.drop_static(r.xid)
            last = tl.steps[-1] if tl is not None else None
            leg = replace(r, start=last.to if last else r.start, rz=last.rz if last else r.rz, visits=[], t0=when,
                          first=[] if last else r.first)
            limit, self.node_limit = self.node_limit, min(self.node_limit, HOME_NODE_LIMIT)
            try:
                home = self.route(leg, res)
            finally:
                self.node_limit = limit
            if home is None:
                # No way home now: it stays at its last station (routed again at the next plan).
                log.warning("xbot %d: no way home to %s", r.xid, r.end)
                where = leg.start
                stay = Step("stay", where, where, when, INF, leg.rz, self.graph.places[where].cells)
                out[r.xid] = Timeline(r.xid, r.priority, (tl.steps[:-1] if tl else list(r.first)) + [stay])
                res.add(r.xid, stay.cells, when, INF, static=True)
                continue
            out[r.xid] = Timeline(r.xid, r.priority, (tl.steps[:-1] if tl else []) + home.steps)
            res.add_timeline(Timeline(r.xid, r.priority, home.steps))
        return out, failed

    def _parked_in(self, requests):
        """{xid: (station, rank)}: the shuttles with nothing to do standing in their end station's dock (rank
        0) or queue (rank k: its k-th place)."""
        parked = {}
        for r in requests:
            st = self.graph.stations.get(r.end) if r.end else None
            if st is None or r.visits:
                continue
            chain = (st.dock,) + st.queue
            if r.start in chain:
                parked[r.xid] = (r.end, chain.index(r.start))
        return parked

    def _end_places(self, req, res):
        """The end station's places free for ever from some time on, as far forward as can be first (its
        dock, then its queue from the front): where it may stop. First come, first served: not ahead of a
        shuttle parked there already (one coming back joins behind them; a parked one moves up only to the
        one parked ahead of it)."""
        st = self.graph.stations.get(req.end)
        if st is None:
            raise PlanError(f"xbot {req.xid}: no station {req.end}")
        parked = getattr(self, "_parked", {})
        mine = parked.get(req.xid)
        ahead = [rank for xid, (station, rank) in parked.items()
                 if xid != req.xid and station == req.end and (mine is None or rank < mine[1])]
        behind = max(ahead, default=-1)
        found = []
        for rank, name in enumerate((st.dock,) + st.queue):
            if rank <= behind:
                continue
            iv = res.safe_intervals(self.graph.places[name].cells, req.xid, req.t0)
            if iv and iv[-1][1] == INF:
                found.append(name)
        return found

    def route(self, req, res, open_end=False):
        """The request's Timeline around the reservations, or None. With an end station: to its place as
        far forward as it can get to (the ones ahead may be taken by then: the next one back)."""
        g = self.graph
        if req.start not in g.places:
            raise PlanError(f"xbot {req.xid}: {req.start} is not on the route graph")
        for v in req.visits:
            if v.station not in g.stations:
                raise PlanError(f"xbot {req.xid}: no station {v.station}")
        if req.end is None or open_end:
            return self._route(req, res, None, open_end)
        for goal in self._end_places(req, res):
            tl = self._route(req, res, goal)
            if tl is not None:
                return tl
            if self._furthest < len(req.visits):
                break                       # it did not get through its stations: another end will not help
        return None

    def _left(self, req, goal):
        """The dock it stands on and leaves for another station, or None: no route comes back through it. Out into a
        corner of the table that has no other way out and back over the dock, it is routed again on the way, no longer
        of that station, and is shut in there."""
        g = self.graph
        p = g.places[req.start]
        return req.start if p.kind == "dock" and goal != req.start and req.end != p.station and \
            all(v.station != p.station for v in req.visits) else None

    def _shut_off(self, req, res, goal):
        """Is the goal out of reach for good: every way there across a slot another holds from now on for
        ever (a shuttle standing), or through a station it has no business at? Then no search: it would expand its
        whole limit to find nothing (each such search some tenths of a second, which a live tick waits on)."""
        closed = {c for c, held in res.by_cell.items()
                  if any(x != req.xid and b == INF and a <= req.t0 + 1e-9 for a, b, x, _ in held)}
        g = self.graph
        its = {None, req.end, g.places[req.start].station, g.places[goal].station, *(v.station for v in req.visits)}
        first = (req.start, heading(req.rz))
        left = self._left(req, goal)
        seen, todo = {first}, [first]
        while todo:                         # (place, heading): turned only on a turn spot, as the search
            place, hd = todo.pop()
            if place == goal:
                return False
            p = g.places[place]
            nxt = []
            if p.kind == "spot" and place not in self.no_turn:
                nxt += [(place, k) for k in range(4) if k != hd]
            for e in g.out[place]:
                q = g.places[e.to]
                if q.station not in its or e.to == left or e.cells & closed:
                    continue
                if q.kind in ("queue", "dock") and q.station != p.station and                         g.stations[q.station].rz is not None and hd != heading(g.stations[q.station].rz):
                    continue                # into a queue already turned to its station
                nxt.append((e.to, hd))
            for s in nxt:
                if s not in seen:
                    seen.add(s)
                    todo.append(s)
        return True

    def _route(self, req, res, goal, open_end=False, prefer=frozenset()):
        g, timing = self.graph, self.timing
        if goal is not None and not open_end and goal != req.start and self._shut_off(req, res, goal):
            self._furthest = 0
            return None
        visits = list(req.visits)
        n = len(visits)
        docks = [g.stations[v.station].dock for v in visits]
        speed = timing.speed
        to_dock = [g.distances_to(d, speed) for d in docks]
        to_goal = g.distances_to(goal, speed) if goal else None
        rest = [0.0] * (n + 1)          # from leg k's dock: its step and everything after
        tail = to_goal.get(docks[-1], INF) if (goal and n) else 0.0
        rest[n] = 0.0
        for k in reversed(range(n)):
            nxt = to_dock[k + 1].get(docks[k], INF) if k + 1 < n else tail
            rest[k] = visits[k].duration + nxt + rest[k + 1]

        def h(place, leg):
            if leg < n:
                return to_dock[leg].get(place, INF) + rest[leg] + least
            return (to_goal.get(place, INF) if goal else 0.0) + least

        def station_of(leg):
            return visits[leg].station if leg < n else None

        intervals = {}

        def ivs(place):
            if place not in intervals:
                intervals[place] = res.safe_intervals(g.places[place].cells, req.xid, req.t0)
            return intervals[place]

        # the whole trip: arriving turned each way costed by the way on (each heading's own end state)
        onward = None
        if req.then and goal is not None and not open_end and req.goal_rz is None and \
                g.places[goal].rz is None:
            onward = self.onwards(goal, req.then)
            if min(onward) == INF:
                onward = None
        least = min(onward) if onward else 0.0
        self._furthest = 0                  # the furthest leg the search got to
        own = g.places[req.start].station   # the station it stands in (its queue or dock), if any
        left = self._left(req, goal)
        # in its station's queue, bound further up it (a place ahead, the dock): only up the queue, or it
        # waits; never out and back in with a run-up (driving costs the search nothing, so a loop round the
        # middle that arrives no later would do)
        # (unless a shuttle stands for good on a place on the way up, one with nowhere to go: round it)
        up_only = (n == 0 and own is not None and goal is not None and g.places[req.start].kind == "queue"
                   and g.places[goal].station == own)
        if up_only:
            lo, hi = _rank(g.places[goal]), _rank(g.places[req.start])
            ahead = {c for pl in g.places.values() if pl.station == own and pl.kind in ("queue", "dock")
                     and lo <= _rank(pl) < hi for c in pl.cells}
            up_only = not any(x != req.xid and b == INF and a <= req.t0 + 1e-9
                              for c in ahead for a, b, x, _ in res.by_cell.get(c, ()))
        start_iv = next((iv for iv in ivs(req.start) if iv[0] <= req.t0 + 1e-9 < iv[1]), None)
        if start_iv is None:
            return None
        def when(place, t):
            """On a place with a wait limit the time it is reached is part of the state: reached later,
            it may also leave later (a shuttle circling for a busy station needs that)."""
            return round(t / WHEN_S) if g.places[place].kind in WAIT_LIMIT_S else None

        start = (req.start, heading(req.rz), 0, None, start_iv, when(req.start, req.t0))
        tie = itertools.count()
        quantum, simple = self.quantum, self.simple
        keep_s = self.keep_s
        goal_hd = heading(req.goal_rz) if req.goal_rz is not None and goal is not None and \
            g.places[goal].rz is None else None   # (a dock turned its station's way: that way)
        clear = g.keep_clear if self.keep_clear else frozenset()

        def key(f):
            return math.floor(f / quantum) if quantum and f < INF else f

        f0 = h(req.start, 0)
        heap = [(key(f0), 0, f0, next(tie), req.t0, start)]
        best = {start: req.t0}
        parent = {start: None}
        extra = {start: 0}                  # moves off the route it had, changes of direction (``simple``)
        expanded = 0
        while heap:
            _, _, f, _, t, state = heapq.heappop(heap)
            if state[0] is _END:            # at its goal, the way on counted: the best end
                self.expanded += expanded
                return self._timeline(req, state[1], parent, best, visits, open_end)
            if t > best.get(state, INF) or f == INF:
                continue
            place, hd, leg, direction, iv, _ = state
            self._furthest = max(self._furthest, leg)
            if leg == n and (open_end or ((goal is None or place == goal) and iv[1] == INF
                                          and (goal_hd is None or hd == goal_hd))):
                if onward is not None:
                    if onward[hd] < INF:    # to be taken once nothing else could end better
                        fe = t + onward[hd]
                        heapq.heappush(heap, (key(fe), 0, fe, next(tie), t, (_END, state)))
                    continue
                self.expanded += expanded
                return self._timeline(req, state, parent, best, visits, open_end)
            expanded += 1
            if expanded > self.node_limit:
                log.warning("xbot %d: no route in %d states", req.xid, expanded)
                self.expanded += expanded
                return None
            p = g.places[place]

            def push(nstate, nt, action):
                nstate = nstate + (when(nstate[0], nt),)
                if nt < best.get(nstate, INF):
                    best[nstate] = nt
                    parent[nstate] = (state, action)
                    cost = extra[state]
                    if action[0] == "move":
                        e = action[4]
                        if prefer and (e.frm, e.to) not in prefer:
                            cost += 1               # off the route it had
                        if simple and direction is not None and e.direction != direction:
                            cost += 1               # a change of direction
                    elif action[0] == "turn" and prefer and ("turn", place) not in prefer:
                        cost += 1
                    extra[nstate] = cost
                    fn = nt + h(nstate[0], nstate[2]) + (keep_s * cost if prefer else 0.0)
                    heapq.heappush(heap, (key(fn), cost, fn, next(tie), nt, nstate))

            # its step at the station
            if leg < n and place == docks[leg]:
                if p.rz is None or hd == heading(p.rz):
                    begin = max(t, visits[leg].earliest)
                    end = begin + visits[leg].duration
                    if end <= iv[1]:
                        push((place, hd, leg + 1, None, iv), end, ("dwell", t, begin, end, leg))
                continue  # in a dock: its step, nothing else (it cannot turn there)
            # a turn, on a turn spot
            if p.kind == "spot" and place not in self.no_turn:
                going = station_of(leg) or req.end            # where it is going: its own station's places
                blocking = g.turn_blocking if g.turn_blocking and g.spot_stations.get(place, frozenset()) - {going} else 0.0
                for k in range(4):
                    if k == hd:
                        continue
                    t1 = t + timing.turn(wrap_angle(math.radians(HEADINGS[k] - HEADINGS[hd]))) + blocking
                    if t1 <= iv[1]:
                        push((place, k, leg, None, iv), t1, ("turn", t, t1, hd, k))
            # moves along the graph
            limit = WAIT_LIMIT_S.get(p.kind, INF) if state != start else INF
            if place in clear and state != start and place != goal:
                limit = 0.0                 # kept clear: through without stopping
            for e in g.out[place]:
                if not g.allowed(e.to, station_of(leg), req.end if leg == n else None) and                         not (own is not None and g.places[e.to].station == own):
                    continue                # (out of the station it stands in: on through its places)
                if e.to == left:
                    continue
                q = g.places[e.to]
                if up_only and not (q.station == own and _rank(q) < _rank(p)):
                    continue
                if leg < n and q.kind == "dock" and e.to != docks[leg]:
                    continue
                if q.kind in ("queue", "dock") and q.station != p.station and \
                        g.stations[q.station].rz is not None and hd != heading(g.stations[q.station].rz):
                    continue                # into a queue already turned to its station (no turning there)
                if leg == n and goal is not None and g.places[e.to].station == req.end and \
                        g.places[e.to].kind in ("dock", "queue") and _beyond(g, e.to, goal):
                    continue
                d_cont = timing.move(e.distance, from_rest=False)
                d_rest = timing.move(e.distance, from_rest=True)
                if e.against:
                    d_cont, d_rest = d_cont * AGAINST_FACTOR, d_rest * AGAINST_FACTOR
                for qs, qe in ivs(e.to):
                    if qe <= t:
                        continue
                    td = max(t, qs - d_rest)
                    while True:
                        # carrying on at speed only if it leaves now and is not there too soon
                        cont = direction == e.direction and td <= t + 1e-9 and t + d_cont >= qs
                        d = d_cont if cont else d_rest
                        if td > iv[1] or td - t > limit:
                            td = None
                            break
                        if td + d < qs - 1e-9:          # (a tolerance: qs - d + d may fall short of qs)
                            td = qs - d
                            continue
                        if td + d > qe:
                            td = None
                            break
                        later = res.blocked(e.cells, td, td + d, req.xid)
                        if later is not None:
                            if later == INF:           # held there for good: never
                                td = None
                                break
                            td = later
                            continue
                        break
                    if td is not None:      # each safe interval of the next place is a state of its own
                        push((e.to, hd, leg, e.direction, (qs, qe)), td + d, ("move", t, td, td + d, e))
        self.expanded += expanded
        return None

    def _timeline(self, req, state, parent, best, visits, open_end=False):
        actions = []
        s = state
        while parent[s] is not None:
            prev, action = parent[s]
            actions.append((prev, action, s))
            s = prev
        actions.reverse()
        g = self.graph
        steps = list(req.first)
        rz = HEADINGS[heading(req.rz)]
        for prev, action, nstate in actions:
            kind = action[0]
            place = prev[0]
            cells = g.places[place].cells
            if kind == "move":
                _, t, td, ta, e = action
                if td > t + 1e-9:
                    steps.append(Step("wait", place, place, t, td, rz, cells))
                steps.append(Step("move", e.frm, e.to, td, ta, rz, e.cells, direction=e.direction))
            elif kind == "turn":
                _, t, t1, _, k = action
                rz = HEADINGS[k]
                steps.append(Step("turn", place, place, t, t1, rz, cells))
            elif kind == "dwell":
                _, t, begin, end, leg = action
                if begin > t + 1e-9:
                    steps.append(Step("wait", place, place, t, begin, rz, cells))
                steps.append(Step("dwell", place, place, begin, end, rz, cells, visit=visits[leg]))
        last = state[0]
        # open end: held only until it leaves (its way home is routed after)
        until = best[state] + self.margin if open_end else INF
        steps.append(Step("stay", last, last, best[state], until, rz, g.places[last].cells))
        return Timeline(req.xid, req.priority, steps)


def _rank(place):
    """A station's place's rank: its dock 0, its queue's places 1, 2, ... from the dock."""
    return 0 if place.kind == "dock" else place.rank


def _beyond(graph, place, goal):
    """In the end station, is place past goal (nearer the dock than the place it is to stop on)?"""
    return _rank(graph.places[place]) < _rank(graph.places[goal])


# --- executing ---------------------------------------------------------------------------------

@dataclass
class Track:
    """A shuttle's route being executed."""
    timeline: Timeline
    k: int = 0                 # the step it is at
    running: list = None       # the steps of the motion in flight (merged moves, or a turn)
    target: tuple = None       # (x, y) or (rz rad,)
    sent: float = 0.0
    expected: float = 0.0
    origin: tuple = None
    trail: tuple = None
    dwell_since: float = None
    go: bool = False           # the product agent's go, for the dwell it is at (or about to be)
    late_noted: float = 0.0    # the last time it was found late at a station
    again_at: float = None     # its move was stopped (an obstacle): sent again from then, the way clear
    faulted: str = ""          # the fault said (once)
    blend: tuple = None        # a rounded corner in flight: (its path, the steps of its first leg)
    extra: frozenset = frozenset()   # and the slots it sweeps beyond its steps' (inside the corner)
    refused: bool = False      # its next step refused by the PMC for where it is: not sent again


class Executor:
    """Drives the shuttles through their routes by dependencies (see the module's description)."""

    def __init__(self, graph, driver, timing=Timing(), on_event=None, late_s=REPLAN_LATE_S, blend=True):
        self.graph = graph
        self.late_s = late_s
        # corners rounded where the driver can (a line, a quarter circle, a line, not stopping between)
        self.blend = blend and getattr(driver, "supports_blended_moves", False)
        self.layout = graph.layout
        self.driver = driver
        self.timing = timing
        self.tracks = {}
        self.deps = {}
        self.done = set()
        self.on_event = on_event or (lambda *a: None)
        self.late = set()          # shuttles late at a station: re-plan
        self.refused = {}          # xid: the turn spot the PMC would not turn it on (the planner avoids it)

    def load(self, timelines, now):
        """Take these routes (a re-plan keeps a motion in flight and a step at a station under way)."""
        tracks = {}
        for xid, tl in timelines.items():
            old = self.tracks.get(xid)
            track = Track(tl)
            if old is not None and old.running and tl.steps and tl.steps[0].sent:
                track.running = [tl.steps[0]]
                track.target, track.sent, track.expected = old.target, old.sent, old.expected
                track.origin, track.trail = old.origin, old.trail
                track.again_at, track.faulted = old.again_at, old.faulted   # (a move stopped: still to send again)
                track.blend, track.extra = old.blend, old.extra
            if old is not None and old.dwell_since is not None:
                first = next((s for s in tl.steps if s.kind != "wait"), None)
                cur = old.timeline.steps[old.k] if old.k < len(old.timeline.steps) else None
                if first is not None and first.kind == "dwell" and cur is not None and cur.visit is first.visit:
                    track.k = tl.steps.index(first)
                    track.dwell_since, track.go = old.dwell_since, old.go
            tracks[xid] = track
        self.tracks = tracks
        self.done = {(xid, k) for xid, t in tracks.items() for k in range(t.k)}
        self._dependencies()

    def _dependencies(self):
        """(xid, k): {(other, j)} that must be done first: on each slot, everybody who holds it before."""
        runs = defaultdict(list)       # cell: [(t0, xid, first, last)]
        for xid, track in self.tracks.items():
            open_runs = {}
            for k, s in enumerate(track.timeline.steps):
                for c in s.cells:
                    if c in open_runs and open_runs[c][3] == k - 1:
                        open_runs[c][3] = k
                    else:
                        if c in open_runs:
                            runs[c].append(tuple(open_runs[c]))
                        open_runs[c] = [s.t0, xid, k, k]
                for c in list(open_runs):
                    if open_runs[c][3] != k:
                        runs[c].append(tuple(open_runs.pop(c)))
            for c, r in open_runs.items():
                runs[c].append(tuple(r))
        deps = defaultdict(set)
        for c, rs in runs.items():
            rs.sort()
            last = {}                  # every other's last hold before, not only the one just before: that can be its
            for _, xid, first, until in rs:       # own move in flight, which waits for nobody (it had passed the slot, another
                deps[(xid, first)] |= {(x, k) for x, k in last.items() if x != xid}      # came in behind it, it turned back)
                last[xid] = until
        self.deps = deps

    def ready(self, xid, k):
        return all(d in self.done for d in self.deps.get((xid, k), ()))

    def go(self, xid):
        """The product agent: its step at the station is done, the shuttle may leave."""
        track = self.tracks.get(xid)
        if track is not None:
            track.go = True

    def current(self, xid):
        track = self.tracks[xid]
        steps = track.timeline.steps
        return steps[track.k] if track.k < len(steps) else None

    def tick(self, now):
        readings = self.readings = self.driver.read()
        here, just = [], set()     # the ones that waited are sent before the ones that arrive now: a shuttle's next
        for xid, track in self.tracks.items():       # long run would keep the one behind it waiting for all of it
            r = readings.get(xid)
            if r is None:
                continue
            if track.running:
                if r.state == "fault":
                    if "OBSTACLE" in r.detail and track.again_at is None:
                        # The PMC stopped the move: something in its way, a shuttle slower than planned. The
                        # stop cleared, the same move is sent again once the way is clear.
                        self.on_event(now, xid, "stopped", r.detail)
                        try:
                            self.driver.stop(xid)
                        except Exception as e:  # noqa: BLE001
                            self.on_event(now, xid, "fault", f"{r.detail}; not cleared: {e}")
                        track.again_at = now + OBSTACLE_AGAIN_S
                    elif "OBSTACLE" not in r.detail and track.faulted != r.detail:
                        track.faulted = r.detail
                        self.on_event(now, xid, "fault", r.detail)
                    continue
                track.faulted = ""
                if track.again_at is not None:
                    if now >= track.again_at:
                        self._again(xid, track, r, now)
                    continue
                self._passed(xid, track, r)
                if not self._arrived(track, r):
                    continue
                for s in track.running:
                    self.done.add((xid, track.timeline.steps.index(s)))
                track.k = max(track.timeline.steps.index(s) for s in track.running) + 1
                track.running = None
                track.trail = None
                track.blend, track.extra = None, frozenset()
                just.add(xid)
            here.append(xid)
        for xid in sorted(here, key=lambda x: x in just):
            self._advance(xid, self.tracks[xid], now)

    def _passed(self, xid, track, r):
        """A straight run in flight: each of its steps done as soon as the shuttle is past the step's end
        (it has left the slot the step left), not when the whole run arrives. A shuttle waiting for that
        slot follows at once, not a run of several slots later."""
        run = track.running
        if track.blend is not None or len(run) < 2 or len(track.target) != 2 or run[0].direction is None:
            return
        steps = track.timeline.steps
        u = run[0].direction
        ox, oy = track.origin
        along = (r.x - ox) * u[0] + (r.y - oy) * u[1]
        for st in run[:-1]:
            k = steps.index(st)
            if (xid, k) in self.done:
                continue
            p = self.graph.places[st.to]
            if along >= (p.x - ox) * u[0] + (p.y - oy) * u[1] - POSITION_TOLERANCE_M:
                self.done.add((xid, k))
            else:
                break

    def _arrived(self, track, r):
        if r.state != "idle":
            return False
        if len(track.target) == 1:
            return abs(wrap_angle(r.rz - track.target[0])) < 0.01
        return math.hypot(r.x - track.target[0], r.y - track.target[1]) < POSITION_TOLERANCE_M * 2

    def _advance(self, xid, track, now):
        steps = track.timeline.steps
        while track.k < len(steps):
            s = steps[track.k]
            if not self.ready(xid, track.k):
                return
            if s.kind == "wait":
                self.done.add((xid, track.k))
                track.k += 1
                continue
            if s.kind == "stay":
                return
            if s.kind == "dwell":
                if track.dwell_since is None:
                    track.dwell_since = now
                    self.on_event(now, xid, "arrived", s.visit.station)
                finished = track.go if s.visit.hold else now - track.dwell_since >= s.visit.duration
                if not finished:
                    if s.visit.hold and now > s.t1 + self.late_s and now - track.late_noted > self.late_s:
                        track.late_noted = now
                        self.late.add(xid)
                    return
                self.on_event(now, xid, "left", s.visit.station)
                track.dwell_since, track.go = None, False
                self.done.add((xid, track.k))
                track.k += 1
                continue
            if s.kind == "turn":
                if track.refused:
                    return
                try:
                    expected = self.driver.rotate(xid, math.radians(s.rz))
                except Exception as e:  # noqa: BLE001 (the driver's error: said, tried again)
                    if getattr(e, "code", None) == ErrorID.ANGLE_NOT_ALLOWED:
                        # it cannot turn here, ever: said once, the spot given to the planner to avoid
                        track.refused = True
                        self.refused[xid] = s.frm
                        self.on_event(now, xid, "refused", f"no turn on {s.frm}: {e}")
                        return
                    self.on_event(now, xid, "refused", str(e))
                    return
                track.running = [s]
                track.target, track.sent, track.expected = (math.radians(s.rz),), now, expected
                return
            # a move, and the moves after it straight on that are ready too
            run = [s]
            j = track.k + 1
            while j < len(steps) and self.graph.places[run[-1].to].kind in ("lane", "slot", "queue"):
                n = steps[j]
                if n.kind == "wait" and self.ready(xid, j):
                    j += 1
                    continue
                if n.kind != "move" or n.direction != s.direction or not self.ready(xid, j):
                    break
                run.append(n)
                j += 1
            src = self.graph.places[s.frm]
            corner = self._corner(xid, steps, run, j, now) if self.blend else None
            if corner is not None:
                run2, j2, path, extra = corner
                try:
                    expected = self.driver.move_blended(xid, path, self.timing.speed, self.timing.accel)
                except Exception as e:  # noqa: BLE001 (refused: straight on, as without)
                    self.on_event(now, xid, "refused", f"rounded corner: {e}")
                else:
                    for k in range(track.k, j2):
                        if steps[k].kind == "wait":
                            self.done.add((xid, k))
                    track.running = run + run2
                    track.target, track.sent, track.expected = path.end, now, expected
                    track.origin = path.start
                    track.trail = hull(self.layout.trail(path.start, path.corner),
                                       self.layout.trail(path.corner, path.end))
                    track.blend, track.extra = (path, run), extra
                    return
            dst = self.graph.places[run[-1].to]
            ahead = self.layout.ahead((src.x, src.y), (dst.x, dst.y))
            if self._in_trail(xid, ahead, now):
                return
            try:
                expected = self.driver.move(xid, dst.x, dst.y, self.timing.speed, self.timing.accel)
            except Exception as e:  # noqa: BLE001
                self.on_event(now, xid, "refused", str(e))
                return
            for k in range(track.k, j):
                if steps[k].kind == "wait":
                    self.done.add((xid, k))
            track.running = run
            track.target, track.sent, track.expected = (dst.x, dst.y), now, expected
            track.origin = (src.x, src.y)
            track.trail = self.layout.trail((src.x, src.y), (dst.x, dst.y))
            return

    def _corner(self, xid, steps, run, j, now):
        """The straight run ``run`` and the one after it at a right angle as one rounded move, if every step
        of both is ready and the slots it sweeps beyond theirs (inside the corner) are no one else's: (the
        second run, the step after it, the path, those slots), or None."""
        g, lay = self.graph, self.layout
        if j >= len(steps) or g.places[run[-1].to].kind not in ("lane", "slot"):
            return None
        d1, n = run[0].direction, steps[j]
        if n.kind != "move" or not self.ready(xid, j) or d1 is None or n.direction is None:
            return None
        d2 = n.direction
        if sorted(map(abs, d1)) != [0, 1] or sorted(map(abs, d2)) != [0, 1] or d1[0] * d2[0] + d1[1] * d2[1] != 0:
            return None                            # axis-aligned legs at a right angle only
        run2, k = [n], j + 1
        while k < len(steps) and g.places[run2[-1].to].kind in ("lane", "slot"):
            m = steps[k]
            if m.kind != "move" or m.direction != d2 or not self.ready(xid, k):
                break
            run2.append(m)
            k += 1
        a, c, b = g.places[run[0].frm], g.places[run[-1].to], g.places[run2[-1].to]
        radius = lay.xbot_size / 4
        if radius > min(math.dist((a.x, a.y), (c.x, c.y)), math.dist((c.x, c.y), (b.x, b.y))) / 2:
            return None
        path = RoundedPath((a.x, a.y), (c.x, c.y), (b.x, b.y), radius)
        boxes = path.boxes(lay, math.radians(run[0].rz))
        cells = frozenset().union(*(lay.footprint_of(box) for box in boxes))
        if not cells <= lay.cells:
            return None
        extra = cells - frozenset().union(*(m.cells for m in run + run2))
        if extra and self._others_hold(xid, extra):
            return None
        if any(self._in_trail(xid, box, now) for box in boxes):
            return None
        return run2, k, path, extra

    def _others_hold(self, xid, cells):
        """Does another shuttle stand on, move through, or mean to use any of these slots?"""
        for other, t in self.tracks.items():
            if other == xid:
                continue
            if t.extra & cells or any(st.cells & cells for st in (t.running or [])):
                return True
            if any(st.cells & cells for st in t.timeline.steps[t.k:]):
                return True
        for other, r in getattr(self, "readings", {}).items():
            if other != xid and self.layout.cells_in(self.layout.square(r.x, r.y)) & cells:
                return True
        return False

    def _in_trail(self, xid, box, now):
        """Is ``box`` in the trail of another's move with longer than ``TRAIL_WAIT_S`` to go: by the time its
        driver said, or by where it is (a shuttle may be slower than said)."""
        readings = getattr(self, "readings", {})
        for other, t in self.tracks.items():
            if other == xid or t.trail is None or not overlap(box, t.trail):
                continue
            if t.expected - (now - t.sent) > TRAIL_WAIT_S:
                return True
            r = readings.get(other)
            if r is not None and len(t.target) == 2 and r.state != "idle":
                left = math.hypot(r.x - t.target[0], r.y - t.target[1])
                if left / self.timing.speed > TRAIL_WAIT_S:
                    return True
        return False

    def _again(self, xid, track, r, now):
        """A stopped move sent again (or a stopped turn), once the way is clear. A rounded corner is sent
        again straight: to its corner first if it stopped before the arc, else on to its end."""
        if track.blend is not None:
            path, first = track.blend
            u = path.directions[0]
            along = (r.x - path.start[0]) * u[0] + (r.y - path.start[1]) * u[1]
            if along < path.leg_lengths[0] - path.radius:          # before the arc: the corner first
                track.running, track.target = list(first), path.corner
            track.blend = None
        if len(track.target) == 1:
            try:
                track.expected = self.driver.rotate(xid, track.target[0])
            except Exception as e:  # noqa: BLE001
                self.on_event(now, xid, "refused", str(e))
                track.again_at = now + OBSTACLE_AGAIN_S
                return
        else:
            box = self.layout.ahead((r.x, r.y), track.target)
            if self._in_trail(xid, box, now):
                track.again_at = now + 0.1
                return
            try:
                track.expected = self.driver.move(xid, track.target[0], track.target[1], self.timing.speed,
                                                  self.timing.accel)
            except Exception as e:  # noqa: BLE001
                self.on_event(now, xid, "refused", str(e))
                track.again_at = now + OBSTACLE_AGAIN_S
                return
            track.trail = self.layout.trail((r.x, r.y), track.target)
        track.sent, track.again_at = now, None
        self.on_event(now, xid, "again", "")

    def finished(self):
        """Every shuttle at the end of its route."""
        return all(t.k >= len(t.timeline.steps) - 1 and not t.running for t in self.tracks.values())


# --- the table in planned mode -----------------------------------------------------------------

@dataclass
class Order:
    """A unit's plan as the transport agent gave it."""
    xid: int
    priority: object
    visits: list
    end: str | None = None


class PlannedTable:
    """The table in planned mode: plans in (``submit``, ``reroute``), each shuttle's route and its times
    out (``timeline``, ``schedule``), the product agents' ``go``; ``tick`` drives the shuttles."""

    def __init__(self, graph, driver, *, timing=Timing(), margin=MARGIN_S, replan_late_s=REPLAN_LATE_S,
                 on_event=None):
        self.graph = graph
        self.driver = driver
        self.timing = timing
        self.planner = Planner(graph, timing, margin)
        self.events = []
        self._on_event = on_event
        self.executor = Executor(graph, driver, timing, self._event, replan_late_s)
        self.orders = {}
        self.timelines = {}
        self.replan_late_s = replan_late_s
        self.replans = 0
        self.failed = []

    def _event(self, now, xid, what, detail=""):
        self.events.append((now, xid, what, detail))
        if self._on_event:
            self._on_event(now, xid, what, detail)

    def submit(self, xid, priority, visits, end=None, now=0.0):
        """A unit's plan (a new one, or one that replaces its last): routed with every other; its route."""
        self.orders[xid] = Order(xid, priority, list(visits), end)
        self.replan(now)
        return self.timelines.get(xid)

    def reroute(self, xid, visits, now, priority=None, end=None):
        """The unit's plan from here on, changed (a step failed: say, to the Outfeed to be scrapped). A step
        at a station it is held at ends."""
        order = self.orders[xid]
        order.visits = list(visits)
        order.end = end if end is not None else order.end
        if priority is not None:
            order.priority = priority
        track = self.executor.tracks.get(xid)
        if track is not None and track.dwell_since is not None:
            self._event(now, xid, "abandoned", self.executor.current(xid).visit.station)
            track.dwell_since, track.go = None, False
        self.replan(now, dropped=xid)
        return self.timelines.get(xid)

    def go(self, xid, now=None):
        """The product agent: its unit's step at the station is done."""
        self._event(now, xid, "go")
        self.executor.go(xid)

    def schedule(self, xid):
        """[(station, arrive, start, end)]: the times the table expects, for the transport agent to give back."""
        tl = self.timelines.get(xid)
        return [] if tl is None else [(v.station, a, b, c) for v, a, b, c in tl.visits()]

    def _requests(self, now, dropped=None):
        """Every shuttle as it stands now: from where it is (or will be, a move in flight done), through
        what is left of its order (none: it stays, or makes way)."""
        g = self.graph
        readings = self.driver.read()
        requests, fixed = [], []
        for xid, r in sorted(readings.items()):
            order = self.orders.get(xid) or Order(xid, INF, [])
            track = self.executor.tracks.get(xid)
            visits = list(order.visits)
            first = []
            t0 = now
            rz = math.degrees(r.rz)
            if track is not None and track.running:
                s = track.running[-1]
                place, rz = s.to, s.rz
                t0 = now + max(0.0, track.expected - (now - track.sent))
                cells = frozenset().union(*[m.cells for m in track.running]) | track.extra
                first = [Step(s.kind, track.running[0].frm, place, now, t0, rz, cells, direction=s.direction, sent=True)]
                fixed.append((xid, cells, now, t0))
            elif track is not None:
                steps = track.timeline.steps
                cur = steps[min(track.k, len(steps) - 1)]
                place = cur.frm
                if cur.kind == "dwell" and track.dwell_since is not None and xid != dropped and cur.visit in visits:
                    # at a station, its step under way: the rest of it as planned, or longer if late
                    cur.visit.duration = max(HOLD_EXTRA_S if now > cur.t1 else 0.5, cur.t1 - now)
                    cur.visit.earliest = 0.0
            else:
                place = g.place_at(r.x, r.y)
                if place is None:
                    raise PlanError(f"xbot {xid} at ({r.x * 1000:.0f}, {r.y * 1000:.0f}) mm is on no place of the route graph")
            if track is not None:
                gone = {s.visit for s in track.timeline.steps[:track.k] if s.kind == "dwell"}
                visits = [v for v in visits if v not in gone]
                order.visits = [v for v in order.visits if v not in gone]
            requests.append(Request(xid, (self._due(xid, place, visits), order.priority), place, rz, visits, order.end,
                                    t0, first))
        return requests, fixed

    def _due(self, xid, place, visits):
        """How far the shuttle is from its next station along the route graph (s; 0: docked there): the
        order the table routes the shuttles in. On a one-way lane one cannot go before the one ahead of it
        but by sending that one all the way round, so the one ahead is routed first; the units' priority
        orders the stations' bookings, and decides between shuttles as far."""
        if not visits:
            return INF
        dock = self.graph.stations[visits[0].station].dock
        return 0.0 if place == dock else self.graph.distances_to(dock, self.timing.speed).get(place, INF)

    def replan(self, now, dropped=None):
        requests, fixed = self._requests(now, dropped)
        previous = {}
        for xid, tl in self.timelines.items():
            track = self.executor.tracks.get(xid)
            if track is not None and xid != dropped:
                held = []
                for st in tl.steps[track.k:]:          # on its way to its next station, no further
                    if st.kind in ("dwell", "stay") or st.t0 >= now + COMMIT_S:
                        break
                    if not st.sent:
                        held.append((st.cells, st.t0, min(st.t1, now + COMMIT_S)))
                previous[xid] = held
        timelines, failed = self.planner.plan(requests, fixed, previous=previous)
        self.failed = failed
        for r in failed:
            # No route: it stays where it is (or will be: a move in flight finishes), held there for ever.
            log.warning("xbot %d: no route for its plan", r.xid)
            self._event(now, r.xid, "unplanned")
            cells = self.graph.places[r.start].cells
            timelines[r.xid] = Timeline(r.xid, r.priority, list(r.first) + [Step("stay", r.start, r.start, r.t0, INF,
                                                                              r.rz, cells)])
        self.timelines = timelines
        self.executor.load(timelines, now)
        self.replans += 1
        self._event(now, None, "planned", f"{len(timelines)} routes, {len(failed)} not")

    def tick(self, now):
        self.executor.tick(now)
        if self.executor.late:
            late = sorted(self.executor.late)
            self.executor.late.clear()
            self._event(now, late[0], "late", ",".join(map(str, late)))
            self.replan(now)
