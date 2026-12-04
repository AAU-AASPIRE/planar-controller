"""Model flyways, xbot footprints and routing cells using metres and radians."""

import math
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass, replace
from functools import cached_property

Cell = tuple[int, int]

# Touching is not overlapping: a footprint edge that lies within this distance of a slot border
# does not count the slot beyond it (position noise, rounding).
EDGE_TOLERANCE_M = 0.0002
# An xbot this close to a slot centre is on that slot and covers it alone. The same as the edge
# tolerance, so that an xbot a little off a slot centre covers the slot it reaches into.
SLOT_TOLERANCE_M = EDGE_TOLERANCE_M
# A requested pose is a slot or flyway centre only if it is exactly one (but for rounding).
EXACT_M = 1e-6
# How close a move has to end to its target to have arrived, and an xbot to a spot to turn.
POSITION_TOLERANCE_M = 0.0005
ANGLE_TOLERANCE_RAD = 0.005
# A move's trail (Layout.trail) reaches this far beyond the box it sweeps: the PMC stops another
# xbot sent to touch it, even at a corner.
TRAIL_MARGIN_M = 0.001


def wrap_angle(rz):
    """The angle in (-pi, pi]."""
    rz = math.fmod(rz, 2 * math.pi)
    if rz <= -math.pi:
        rz += 2 * math.pi
    elif rz > math.pi:
        rz -= 2 * math.pi
    return rz


def angle_difference(a, b):
    """Return the absolute shortest angular separation in radians."""
    return abs(wrap_angle(a - b))


def overlap(a, b):
    """Whether two boxes overlap by more than touching."""
    return (a[0] < b[2] - EDGE_TOLERANCE_M and b[0] < a[2] - EDGE_TOLERANCE_M
            and a[1] < b[3] - EDGE_TOLERANCE_M and b[1] < a[3] - EDGE_TOLERANCE_M)


def hull(*boxes):
    """The smallest box around boxes: what a straight move from one to another sweeps, and more."""
    return (min(b[0] for b in boxes), min(b[1] for b in boxes), max(b[2] for b in boxes), max(b[3] for b in boxes))


def steps_from(graph, origin, passable=None):
    """{slot: steps from origin} for every slot reachable along graph ({slot: [slots]}), entering only
    passable ones (None: any); in the order they are reached.
    """
    steps = {origin: 0}
    queue = deque([origin])
    while queue:
        v = queue.popleft()
        for u in graph[v]:
            if u not in steps and (passable is None or u in passable):
                steps[u] = steps[v] + 1
                queue.append(u)
    return steps


def is_square_aligned(rz, tolerance=ANGLE_TOLERANCE_RAD):
    """True when the xbot's sides lie along the axes (rz a multiple of 90 degrees)."""
    quarter = math.pi / 2
    return abs(rz - round(rz / quarter) * quarter) < tolerance


@dataclass(frozen=True)
class Layout:
    """A flyway grid with missing tiles and square routing cells: xbot-sized, or (``cell_size``) a whole
    fraction of an xbot, so that a place can stand on the half lines (``fine``)."""
    cols: int
    rows: int
    holes: frozenset = frozenset()
    flyway_size: float = 0.24
    xbot_size: float = 0.12
    cell_size: float | None = None     # None: xbot-sized (an xbot is one cell)

    def __post_init__(self):
        """Require a whole number of xbot widths per flyway, and of cells per xbot width."""
        per = self.flyway_size / self.xbot_size
        if abs(per - round(per)) > 1e-9:
            raise ValueError("the flyway size must be a whole number of xbot widths")
        sub = self.xbot_size / self.pitch
        if abs(sub - round(sub)) > 1e-9 or round(sub) < 1:
            raise ValueError("the cell size must be a whole fraction of the xbot's width")

    def fine(self):
        """The same table with cells half an xbot wide: an xbot covers 2 x 2 of them, so places may stand on
        the half lines (60 mm) and still be told apart from their neighbours."""
        return replace(self, cell_size=self.xbot_size / 2)

    # --- the lattice -----------------------------------------------------------------------

    @property
    def pitch(self):
        """Return the routing-cell spacing in metres."""
        return self.cell_size or self.xbot_size

    @property
    def per_flyway(self):
        """Return the number of routing cells along one flyway edge."""
        return round(self.flyway_size / self.pitch)

    @property
    def width(self):
        """Return the table's bounding width in metres."""
        return self.cols * self.flyway_size

    @property
    def height(self):
        """Return the table's bounding height in metres."""
        return self.rows * self.flyway_size

    @cached_property
    def cells(self):
        """Return all usable routing cells, excluding missing flyways."""
        n = self.per_flyway
        return frozenset(
            (i, j)
            for i in range(self.cols * n)
            for j in range(self.rows * n)
            if (i // n, j // n) not in self.holes
        )

    @cached_property
    def adjacency(self):
        """Map each usable cell to its usable orthogonal neighbours."""
        return {c: [d for d in self._four(c) if d in self.cells] for c in self.cells}

    @staticmethod
    def _four(c):
        """Return the four orthogonal neighbours of a cell, including out-of-table cells."""
        i, j = c
        return [(i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)]

    def center(self, cell):
        """Return a cell centre in metres."""
        return ((cell[0] + 0.5) * self.pitch, (cell[1] + 0.5) * self.pitch)

    def cell_at(self, x, y, rz=0.0, tolerance=SLOT_TOLERANCE_M):
        """The slot an xbot at this pose is parked on, or None if it is not on one."""
        if not is_square_aligned(rz):
            return None
        cell = (math.floor(x / self.pitch), math.floor(y / self.pitch))
        cx, cy = self.center(cell)
        if cell in self.cells and abs(x - cx) < tolerance and abs(y - cy) < tolerance:
            return cell
        return None

    def footprint(self, x, y, rz=0.0):
        """Every slot the xbot's square overlaps at this pose (some may not exist)."""
        half = self.xbot_size / 2 * (abs(math.cos(rz)) + abs(math.sin(rz)))
        i0 = math.floor((x - half + EDGE_TOLERANCE_M) / self.pitch)
        i1 = math.floor((x + half - EDGE_TOLERANCE_M) / self.pitch)
        j0 = math.floor((y - half + EDGE_TOLERANCE_M) / self.pitch)
        j1 = math.floor((y + half - EDGE_TOLERANCE_M) / self.pitch)
        return frozenset((i, j) for i in range(i0, i1 + 1) for j in range(j0, j1 + 1))

    def on_table(self, x, y, rz=0.0):
        """Whether the xbot's entire footprint lies on usable flyways."""
        return self.footprint(x, y, rz) <= self.cells

    # --- boxes: (x0, y0, x1, y1), what an xbot covers or a move sweeps -----------------------

    def square(self, x, y, rz=0.0):
        """The axis-aligned box around the xbot at this pose."""
        half = self.xbot_size / 2 * (abs(math.cos(rz)) + abs(math.sin(rz)))
        return (x - half, y - half, x + half, y + half)

    def cell_box(self, cell):
        """Return the square footprint of an xbot centred on a cell."""
        x, y = self.center(cell)
        return self.square(x, y)

    def trail(self, start, target):
        """Return a move's protected sweep, extended one cell behind its start and by TRAIL_MARGIN_M. This
        models the simulator's obstacle check.
        """
        (sx, sy), (tx, ty) = start, target
        d = math.hypot(tx - sx, ty - sy)
        k = self.xbot_size / d if d > EXACT_M else 0.0
        x0, y0, x1, y1 = hull(self.square(sx - (tx - sx) * k, sy - (ty - sy) * k), self.square(tx, ty))
        m = TRAIL_MARGIN_M
        return (x0 - m, y0 - m, x1 + m, y1 + m)

    def ahead(self, start, target):
        """The box a straight move from start to target sweeps beyond the slot it starts on."""
        (sx, sy), (tx, ty) = start, target
        d = math.hypot(tx - sx, ty - sy)
        k = min(1.0, self.xbot_size / d) if d > EXACT_M else 1.0
        return hull(self.square(sx + (tx - sx) * k, sy + (ty - sy) * k), self.square(tx, ty))

    def flyway_box(self, flyway):
        """Return a flyway's bounding box in metres."""
        c, r = flyway
        s = self.flyway_size
        return (c * s, r * s, (c + 1) * s, (r + 1) * s)

    def footprint_of(self, box):
        """Every slot a box overlaps, whether it exists or not (on_table for boxes)."""
        x0, y0, x1, y1 = box
        i0, i1 = math.floor((x0 + EDGE_TOLERANCE_M) / self.pitch), math.floor((x1 - EDGE_TOLERANCE_M) / self.pitch)
        j0, j1 = math.floor((y0 + EDGE_TOLERANCE_M) / self.pitch), math.floor((y1 - EDGE_TOLERANCE_M) / self.pitch)
        return frozenset((i, j) for i in range(i0, i1 + 1) for j in range(j0, j1 + 1))

    def cells_in(self, box):
        """The existing slots a box overlaps (by more than touching)."""
        return self.footprint_of(box) & self.cells

    # --- flyways ---------------------------------------------------------------------------

    @cached_property
    def flyways(self):
        """Iterate the existing flyway coordinates."""
        return [(c, r) for c in range(self.cols) for r in range(self.rows) if (c, r) not in self.holes]

    def flyway_cells(self, flyway):
        """Return the routing cells within a flyway."""
        n = self.per_flyway
        c, r = flyway
        return frozenset((c * n + a, r * n + b) for a in range(n) for b in range(n))

    def flyway_center(self, flyway):
        """Return a flyway's centre in metres."""
        return ((flyway[0] + 0.5) * self.flyway_size, (flyway[1] + 0.5) * self.flyway_size)

    def flyway_at(self, x, y, tolerance=POSITION_TOLERANCE_M):
        """The flyway whose centre this position is on (where the PMC allows rotation), or None."""
        flyway = (math.floor(x / self.flyway_size), math.floor(y / self.flyway_size))
        if flyway not in self.flyways:
            return None
        cx, cy = self.flyway_center(flyway)
        if abs(x - cx) < tolerance and abs(y - cy) < tolerance:
            return flyway
        return None

    # --- spots: the points an xbot turns on, (x, y) --------------------------------------------
    # A turn sweeps the square one flyway wide around the spot. The PMC turns an xbot only on a flyway
    # centre: where four flyways meet it refuses (WRONGXBOTPOSITION; probed on the PMC simulator, 2 Dec
    # 2026), so a junction is a spot only where a driver says it can turn there.

    @cached_property
    def junctions(self):
        """The points where four flyways meet."""
        s = self.flyway_size
        present = set(self.flyways)
        return [(c * s, r * s) for c in range(1, self.cols) for r in range(1, self.rows)
                if {(c - 1, r - 1), (c, r - 1), (c - 1, r), (c, r)} <= present]

    def spot_box(self, spot):
        """Return the bounding box reserved for rotation at a spot."""
        half = self.flyway_size / 2
        return (spot[0] - half, spot[1] - half, spot[0] + half, spot[1] + half)

    def spot_cells(self, spot):
        """Return existing cells covered by a rotation spot's reservation."""
        return self.cells_in(self.spot_box(spot))

    def spot_at(self, x, y, tolerance=POSITION_TOLERANCE_M):
        """The spot this position is on (a flyway centre, or where four flyways meet), or None."""
        flyway = self.flyway_at(x, y, tolerance)
        if flyway is not None:
            return self.flyway_center(flyway)
        for spot in self.junctions:
            if abs(x - spot[0]) < tolerance and abs(y - spot[1]) < tolerance:
                return spot
        return None

    def describe(self):
        """The table as text, top row first: '#' a slot, '.' a hole."""
        n = self.per_flyway
        lines = []
        for j in reversed(range(self.rows * n)):
            lines.append("".join("#" if (i, j) in self.cells else "." for i in range(self.cols * n)))
        return "\n".join(lines)


def _pmc_flyways(path):
    """Parse flyway dimensions and mapped coordinates from a PMC configuration XML file."""
    with open(path, "rb") as f:
        content = f.read().replace(b"\x00", b"").decode("ISO-8859-1").strip()
    root = ET.fromstring(content)
    layout = root.find(".//flw/layout")
    if layout is None:
        raise ValueError(f"no flyway layout in {path}")
    cols = int(layout.findtext("mcol"))
    rows = int(layout.findtext("mrow"))
    mapping = layout.find("mapping")
    order = []
    if mapping is not None:
        col_values = [int(v.text) for v in mapping.find("col").findall("value")]
        row_values = [int(v.text) for v in mapping.find("row").findall("value")]
        order = list(zip(col_values, row_values))
    return cols, rows, order


def parse_pmc_config(path):
    """The table layout from a configuration the PMC saved (save_pmc_config_xml_file)."""
    cols, rows, order = _pmc_flyways(path)
    present = set(order)
    holes = frozenset((c, r) for c in range(cols) for r in range(rows) if (c, r) not in present)
    return Layout(cols=cols, rows=rows, holes=holes)


def pmc_flyway_ids(path):
    """{(column, row): the PMC's flyway id}: the flyways numbered from 1 in the order of the
    configuration's mapping.
    """
    return {flyway: k for k, flyway in enumerate(_pmc_flyways(path)[2], start=1)}
