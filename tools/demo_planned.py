"""Planned mode, shown: units' plans routed on the table in space and time, executed, plotted.

    python tools/demo_planned.py                          # the lab's table, the simulated driver
    python tools/demo_planned.py --slow 1.3 --reroute 3   # stoppering slower than booked; unit 3 rejected there
    python tools/demo_planned.py --driver pmc --table sim # Planar Motor's simulator (tools/pmc-sim.ps1 start)
    python tools/demo_planned.py --driver pmc --table sim --shuttles 3 --tour --rounds 2 --live

Each shuttle carries one unit: Infeed, Filling, a stoppering station (alternately Stoppering and Stoppering2,
as the product agents would choose; the slowest step, so the line has two), Capping, Inspection, Outfeed, back to the Infeed's queue. --tour: every station instead,
clockwise round the table from the Infeed. --rounds: that many units per shuttle, one after the other (a
new plan submitted each time a shuttle is back in the Infeed's queue). The stations send go after their
step's time (a stoppering station: its booked time times --slow, give or take 10 %). --live: a window shows the run as
it goes (the lanes in green, each shuttle with the route it still has to go in its colour, the stations'
timeline, and the run's log), and --gif saves it. Writes into --out run-log.txt (each unit's plan and the
times the table gave it, every re-plan: why, and whose times it moved) and:

    route-graph.png   the table's directed route graph: lanes, docks, queues, turn spots
    space-time.png    the routes in (x, y, t): made alone (where they would collide) and made together
    timeline.png      each unit's stations, planned and as executed, and the re-plans
    trajectories.png  where each shuttle went, as executed
"""

import argparse
import itertools
import json
import math
import random
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import matplotlib  # noqa: E402

matplotlib.use("TkAgg" if "--live" in sys.argv else "Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, Polygon, Rectangle  # noqa: E402

from planar.layout import Layout  # noqa: E402
from planar.planned import Order, PlannedTable, Planner, Request, RouteGraph, Visit, conflicts  # noqa: E402

def _table(name):
    """A route layout and the table it says it is for."""
    from planar.planned import layout_of
    path = ROOT / "config" / "routes" / f"{name}.json"
    return layout_of(json.loads(path.read_text(encoding="utf-8"))), path


TABLES = {name: _table(name) for name in ("lab", "sim", "sim-full")}
# the reference categorical palette, in its fixed order (one hue per shuttle)
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
INK, INK2, GRID, FLYWAY = "#191919", "#666666", "#d9d9d9", "#f2f2f2"
LANE = "#008a17"           # the lanes in the live view
STOPPERS = ["Stoppering", "Stoppering2"]      # the slowest step, so two stations (since 11 Dec)
SHORT = {"Infeed": "In", "Filling": "Fill", "Stoppering": "Stop", "Stoppering2": "Stop2", "Capping": "Cap", "Inspection": "Insp",
         "Outfeed": "Out"}


TIMES = {"Infeed": 2.0, "Filling": 8.0, "Capping": 3.0, "Inspection": 2.0, "Outfeed": 2.0}


def vial(k, stop_s, holds=True):
    return [Visit("Infeed", 2.0), Visit("Filling", 8.0), Visit(STOPPERS[k % 2], stop_s), Visit("Capping", 3.0),
            Visit("Inspection", 2.0), Visit("Outfeed", 2.0, hold=False)]


def clockwise(g):
    """The stations clockwise round the table's centre, from the Infeed."""
    cx, cy = g.layout.width / 2, g.layout.height / 2
    angle = {n: math.atan2(g.places[s.dock].y - cy, g.places[s.dock].x - cx) for n, s in g.stations.items()}
    first = angle["Infeed"]
    return sorted(g.stations, key=lambda n: (first - angle[n]) % (2 * math.pi))


def tour(g, stop_s):
    return [Visit(n, stop_s if n in STOPPERS else TIMES.get(n, 3.0), hold=n != "Outfeed") for n in clockwise(g)]


# --- drawing -----------------------------------------------------------------------------------

def draw_table(ax, layout):
    s = layout.flyway_size * 1000
    for c, r in layout.flyways:
        ax.add_patch(Rectangle((c * s, r * s), s, s, facecolor=FLYWAY, edgecolor=GRID, lw=1.0, zorder=0))
    ax.set_xlim(-30, layout.cols * s + 30)
    ax.set_ylim(-30, layout.rows * s + 30)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for side in ax.spines.values():
        side.set_visible(False)


def xy(g, name):
    p = g.places[name]
    return p.x * 1000, p.y * 1000


def draw_graph(ax, g, faint=False):
    draw_table(ax, g.layout)
    free = getattr(g, "free", False)
    for p in g.places.values():
        if p.kind == "spot":
            if free:                          # free: every flyway's centre, a small mark each
                ax.plot(p.x * 1000, p.y * 1000, marker="o", ms=5, mfc="white", mec="#b3b3b3", mew=1.0, zorder=4)
                continue
            c = min(p.cells)
            pitch = g.layout.pitch * 1000
            ax.add_patch(Rectangle((c[0] * pitch, c[1] * pitch), 2 * pitch, 2 * pitch, facecolor="none",
                                   edgecolor=INK2, lw=1.0, ls=(0, (3, 3)), zorder=1))
            ax.plot(p.x * 1000, p.y * 1000, marker="o", ms=9, mfc="white", mec=INK2, mew=1.5, zorder=4)
    for name in getattr(g, "buffers", ()):        # where a shuttle waits out of the way
        bx, by = xy(g, name)
        ax.add_patch(Rectangle((bx - 40, by - 40), 80, 80, facecolor="none", edgecolor="#b3b3b3", lw=0.9,
                               ls=(0, (1, 2)), zorder=1))
    for edges in g.out.values():
        for e in edges:
            a, b = xy(g, e.frm), xy(g, e.to)
            kinds = {g.places[e.frm].kind, g.places[e.to].kind}
            lane = kinds == {"lane"}
            spot = "spot" in kinds
            if free and (not lane or getattr(e, "against", False)):
                continue                      # free: a shuttle goes between any neighbours; the lanes' way shown
            ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=9 if lane else 7,
                                         color=(LANE if faint else INK) if lane else INK2,
                                         lw=(3.2 if faint else 1.6) if lane else 0.9,
                                         alpha=(0.55 if lane else 0.3) if faint else 1.0,
                                         ls="-" if not spot else (0, (2, 2)), shrinkA=6, shrinkB=6, zorder=2))
    for name, st in g.stations.items():
        x, y = xy(g, st.dock)
        ax.add_patch(Rectangle((x - 50, y - 50), 100, 100, facecolor="white", edgecolor=INK, lw=1.4, zorder=3))
        if st.rz is not None:                 # an arrow: the side of the shuttle that faces the module
            a = math.radians(st.rz + 90)
            ax.annotate("", (x + 34 * math.cos(a), y + 34 * math.sin(a)), (x, y),
                        arrowprops=dict(arrowstyle="-|>", color=INK, lw=1.4), zorder=4)
        for q in st.queue:
            qx, qy = xy(g, q)
            ax.add_patch(Rectangle((qx - 40, qy - 40), 80, 80, facecolor="white", edgecolor=INK2, lw=0.9,
                                   ls=(0, (2, 2)), zorder=3))
            ax.text(qx, qy, str(g.places[q].rank), ha="center", va="center", fontsize=7, color=INK2, zorder=4)
        ax.text(x, y - 70 if y > 100 else y + 62, name, ha="center", va="center", fontsize=8, color=INK, zorder=5,
                bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.85))


def sample(timeline, g, t):
    """Where a route has the shuttle at time t (mm)."""
    for s in timeline.steps:
        if s.t0 <= t <= s.t1:
            if s.kind == "move" and s.t1 > s.t0:
                (ax_, ay), (bx, by) = xy(g, s.frm), xy(g, s.to)
                f = (t - s.t0) / (s.t1 - s.t0)
                return ax_ + f * (bx - ax_), ay + f * (by - ay)
            return xy(g, s.to)
    return xy(g, timeline.steps[-1].to)


def draw_space_time(ax, g, timelines, title, marks=()):
    end = max(tl.end for tl in timelines.values()) + 2
    for xid, tl in sorted(timelines.items()):
        ts = [k * 0.1 for k in range(int(end / 0.1))]
        pts = [sample(tl, g, t) for t in ts]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], ts, color=SERIES[(xid - 1) % 8], lw=1.6, label=f"shuttle {xid}")
    for x, y, t in marks:
        ax.scatter([x], [y], [t], s=5, color=INK, depthshade=False, zorder=5)
    ax.set_xlabel("x (mm)", color=INK2, fontsize=8)
    ax.set_ylabel("y (mm)", color=INK2, fontsize=8)
    ax.set_zlabel("time (s)", color=INK2, fontsize=8)
    ax.tick_params(labelsize=7, colors=INK2)
    ax.set_title(title, fontsize=10, color=INK)
    ax.view_init(elev=18, azim=-60)
    for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
        pane.set_facecolor("white")
        pane.set_edgecolor(GRID)


# --- running -----------------------------------------------------------------------------------

def driver_for(args, layout, starts):
    if args.driver == "sim":
        from planar.sim_driver import SimDriver
        return SimDriver(layout, {k + 1: (x / 1000, y / 1000, 0.0) for k, (x, y) in enumerate(starts)}), None
    from planar.pmc_driver import PmcDriver
    d = PmcDriver(args.pmc_ip)
    d.connect()
    return d, d


def bring_to(driver, starts, timeout=60):
    """Put the PMC's xbots on the start places (its own auto routing), turned to 0."""
    ids = sorted(driver.read())[:len(starts)]
    targets = [(x / 1000, y / 1000) for x, y in starts]
    driver.auto_drive(ids, targets, 0.5, 2.0)
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        r = driver.read()
        if all(r[i].state == "idle" for i in ids):
            break
        time.sleep(0.2)
    r = driver.read()
    return {i: min(range(len(targets)), key=lambda k: math.dist((r[i].x, r[i].y), targets[k])) for i in ids}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--table", choices=sorted(TABLES), default="lab")
    p.add_argument("--driver", choices=("sim", "pmc"), default="sim")
    p.add_argument("--pmc-ip", default="127.0.0.1")
    p.add_argument("--shuttles", type=int, default=5)
    p.add_argument("--stop", type=float, default=16.0, help="the stoppering stations' booked time, s")
    p.add_argument("--slow", type=float, default=1.0, help="the stoppering stations' actual time over the booked")
    p.add_argument("--reroute", type=int, metavar="XID", help="reject this unit at its stoppering station: on to the Outfeed")
    p.add_argument("--tour", action="store_true", help="every station, clockwise from the Infeed")
    p.add_argument("--rounds", type=int, default=1, help="units per shuttle, one after the other")
    p.add_argument("--live", action="store_true", help="show the run in a window as it goes")
    p.add_argument("--gif", action="store_true", help="with --live: save the window as live.gif")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--out", type=Path, default=Path("demo-planned"))
    args = p.parse_args()
    layout, spec = TABLES[args.table]
    g = RouteGraph(layout, json.loads(spec.read_text(encoding="utf-8")))
    args.recipe = (lambda k: tour(g, args.stop)) if args.tour else (lambda k: vial(k, args.stop))
    infeed = g.stations["Infeed"]
    starts = [xy(g, n) for n in (infeed.dock,) + infeed.queue][:args.shuttles]
    args.out.mkdir(parents=True, exist_ok=True)

    # the plans, routed alone and together
    def requests():
        return [Request(k + 1, k, g.place_at(x / 1000, y / 1000), 0.0, args.recipe(k), end="Infeed")
                for k, (x, y) in enumerate(starts)]
    planner = Planner(g)
    alone, _ = planner.plan(requests(), alone=True)
    t = time.perf_counter()
    together, failed = planner.plan(requests())
    took = (time.perf_counter() - t) * 1000
    clashes = [c for a, b in itertools.combinations(alone.values(), 2) for c in conflicts(a, b)]
    left = [c for a, b in itertools.combinations(together.values(), 2) for c in conflicts(a, b)]
    print(f"{len(starts)} plans: alone {len(clashes)} slot-time overlaps between {len({(c.a, c.b) for c in clashes})} pairs; "
          f"together {len(left)}, {len(failed)} not routed, in {took:.0f} ms")

    # executed
    driver, pmc = driver_for(args, layout, starts)
    try:
        table, xids, now, track_xy, replans, view = execute(args, g, driver, pmc, starts)
    finally:
        if pmc is not None:
            driver.close()          # every pmclib program must (see tools/pmc-sim.ps1)
    figures(args, g, layout, table, xids, now, track_xy, replans, alone, together, clashes)
    (args.out / "run-log.txt").write_text("\n".join(table.log.lines) + "\n", encoding="utf-8")
    print(f"figures and run-log.txt in {args.out.resolve()}", flush=True)
    if view is not None:
        view.finish(args.out)


def execute(args, g, driver, pmc, starts):
    xids = {k + 1: k + 1 for k in range(len(starts))}
    if pmc is not None:
        found = bring_to(driver, starts)
        xids = {xid: k + 1 for xid, k in found.items()}           # PMC xbot id -> shuttle number
    table = PlannedTable(g, driver)
    table.outlines = {xid: [] for xid in xids}                     # (station, start, end) as each order was first routed

    def outline(xid, order):
        table.outlines[xid] += [(v.station, b, c) for v, a, b, c in table.timelines[xid].visits() if v in order.visits]

    priority = itertools.count()
    for xid, k in sorted(xids.items(), key=lambda i: i[1]):
        table.orders[xid] = Order(xid, next(priority), args.recipe(k - 1), "Infeed")
    log = table.log = RunLog(xids)
    for xid, k in sorted(xids.items(), key=lambda i: i[1]):
        log.note(0.0, f"{log.name(xid)}: unit 1's plan in: " + " > ".join(SHORT[v.station] for v in table.orders[xid].visits)
                 + f" (priority {table.orders[xid].priority})")
    table.replan(0.0)
    log.follow(table, 0.0)
    for xid in xids:
        outline(xid, table.orders[xid])
    rounds = {xid: 1 for xid in xids}
    view = LiveView(g, xids, args) if args.live else None
    rng = random.Random(args.seed)
    need, track_xy, replans = {}, {xid: [] for xid in xids}, []
    now, t0 = 0.0, time.monotonic()
    rerouted = False
    while now < 60 + 120 * args.rounds:
        if pmc is None:
            now += 0.02
            driver.advance(now)
            if view is not None:
                view.wait(0.02)
        else:
            if view is not None:
                view.wait(0.02)
            else:
                time.sleep(0.02)
            now = time.monotonic() - t0
        before = table.replans
        table.tick(now)
        if table.replans != before:
            replans.append(now)
        for xid, track in table.executor.tracks.items():
            s = table.executor.current(xid)
            if s is not None and s.kind == "stay" and not track.running and rounds.get(xid, args.rounds) < args.rounds:
                # back in the Infeed's queue: its next unit's plan
                rounds[xid] += 1
                order = Order(xid, next(priority), args.recipe(xids[xid] - 1), "Infeed")
                log.note(now, f"{log.name(xid)}: unit {rounds[xid]}'s plan in: "
                         + " > ".join(SHORT[v.station] for v in order.visits) + f" (priority {order.priority})")
                table.submit(xid, order.priority, order.visits, "Infeed", now)
                outline(xid, table.orders[xid])
                replans.append(now)
                print(f"{now:6.1f} s  shuttle {xids[xid]}: unit {rounds[xid]} of {args.rounds}, its plan submitted", flush=True)
                continue
            if s is None or s.kind != "dwell" or track.dwell_since is None or not s.visit.hold or track.go:
                continue
            slow = args.slow if s.visit.station in STOPPERS else 1.0
            took_s = need.setdefault(s.visit.id, s.visit.duration * slow * rng.uniform(0.9, 1.1))
            if args.reroute == xids.get(xid) and s.visit.station in STOPPERS and not rerouted and now - track.dwell_since > 2:
                rerouted = True
                print(f"{now:6.1f} s  unit {args.reroute}: its stoppering failed, rejected: on to the Outfeed", flush=True)
                table.reroute(xid, [Visit("Outfeed", 2.0, hold=False)], now)
                replans.append(now)
                continue
            if now - track.dwell_since >= took_s:
                table.go(xid, now)
        log.follow(table, now)
        r = driver.read()
        for xid in xids:
            track_xy[xid].append((now, r[xid].x * 1000, r[xid].y * 1000))
        if view is not None:
            view.update(now, table, r, track_xy, replans)
        if table.executor.finished() and all(n >= args.rounds for n in rounds.values()):
            break
        faults = [x for x, rd in r.items() if rd.state == "fault"]
        if faults:
            raise SystemExit(f"{now:.1f} s: xbots {faults} in a fault: {[r[x].detail for x in faults]}")
    collisions = getattr(driver, "collisions", None)
    print(f"done in {now:.1f} s; {table.replans} plans made; "
          + (f"collisions: {len(collisions)}" if collisions is not None else "on the PMC, no xbot faulted"), flush=True)
    if view is not None:
        view.update(now, table, driver.read(), track_xy, replans, force=True)
    return table, xids, now, track_xy, replans, view


class RunLog:
    """What happened, in words: each unit's plan and the times the table gave it, every re-plan (why, and
    whose times it moved), each arrival, go and departure. Written to run-log.txt; shown with --live."""

    def __init__(self, xids):
        self.xids = xids
        self.lines = []
        self.seen = 0
        self.times = {}            # visit id: (xid, station, planned start, planned end)

    def note(self, t, text):
        self.lines.append(f"{t:6.1f} s  {text}")

    def name(self, xid):
        return f"shuttle {self.xids.get(xid, xid)}"

    def follow(self, table, now):
        for t, x, w, d in table.events[self.seen:]:
            t = now if t is None else t
            if w == "planned":
                self._planned(table, t, d)
            elif w == "late":
                late = [int(v) for v in d.split(",")]
                where = ", ".join(f"{self.name(v)} at {table.executor.current(v).visit.station}" for v in late
                                  if table.executor.current(v) is not None and table.executor.current(v).visit)
                self.note(t, f"LATE: {where} (behind its plan there: docked late or its step overran): every route made again")
            elif w == "go":
                s = table.executor.current(x)
                station = s.visit.station if s is not None and s.visit is not None else "its station"
                self.note(t, f"{station}: step done, go for {self.name(x)}")
            elif w == "arrived":
                self.note(t, f"{self.name(x)} docked at {d}")
            elif w == "abandoned":
                self.note(t, f"{self.name(x)}: its step at {d} failed, the unit is rerouted")
            elif w in ("unplanned", "refused", "fault"):
                self.note(t, f"{self.name(x)}: {w} {d}")
        self.seen = len(table.events)

    def _planned(self, table, t, detail):
        now = {v.id: (xid, v.station, b, c) for xid, tl in table.timelines.items() for v, a, b, c in tl.visits()}
        new = {}
        for vid, (xid, station, b, c) in now.items():
            if vid not in self.times:
                new.setdefault(xid, []).append((b, station))
        moved = sorted(((c - self.times[vid][3], xid, station, self.times[vid][3], c)
                        for vid, (xid, station, b, c) in now.items() if vid in self.times
                        and abs(c - self.times[vid][3]) >= 0.5), key=lambda m: -abs(m[0]))
        self.note(t, f"PLAN {table.replans}: {detail}")
        for xid, visits in sorted(new.items(), key=lambda i: self.xids.get(i[0], 0)):
            self.note(t, f"   {self.name(xid)}'s times: " + ", ".join(f"{SHORT[st]} {b:.0f}" for b, st in sorted(visits)))
        per = {}
        for m in sorted(moved, key=lambda m: m[3]):           # each shuttle's first step that moved
            per.setdefault(m[1], []).append(m)
        for xid, ms in sorted(per.items(), key=lambda i: self.xids.get(i[0], 0)):
            dt, _, station, before, after = ms[0]
            more = f", and {len(ms) - 1} later step{'s' if len(ms) > 2 else ''}" if len(ms) > 1 else ""
            self.note(t, f"   {self.name(xid)}: done at {station} {before:.1f} -> {after:.1f} s ({dt:+.1f}){more}")
        if not new and not moved:
            self.note(t, "   no one's times moved")
        self.times = now


class LiveView:
    """The run in a window as it goes: on the table, each shuttle (turned as it is), the route it still has
    to go (dashed) and where it has been; beside it, the stations' timeline: as executed (filled) and as
    the current plan has it (outline), and now."""

    def __init__(self, g, xids, args):
        self.g, self.xids, self.args = g, xids, args
        plt.ion()
        wide = g.layout.cols >= g.layout.rows
        self.fig = plt.figure(figsize=(14, 6.4) if wide else (13, 7.5))
        grid = self.fig.add_gridspec(2, 2, width_ratios=[1.15, 1] if wide else [0.8, 1], height_ratios=[1, 1.1],
                                     wspace=0.08, hspace=0.25)
        self.ax = self.fig.add_subplot(grid[:, 0])
        self.tl = self.fig.add_subplot(grid[0, 1])
        self.lg = self.fig.add_subplot(grid[1, 1])
        self.lg.axis("off")
        self.log_text = self.lg.text(0, 1, "", va="top", ha="left", family="monospace", fontsize=7.5, color=INK,
                                     transform=self.lg.transAxes)
        draw_graph(self.ax, g, faint=True)
        self.body, self.trail, self.route, self.label, self.sticker, self.arrow = {}, {}, {}, {}, {}, {}
        self.pending = {}
        for xid, k in xids.items():
            c = SERIES[(k - 1) % 8]
            self.route[xid], = self.ax.plot([], [], color=c, lw=2.6, zorder=6, solid_capstyle="round",
                                            solid_joinstyle="round")
            # where it is sent but not routed yet (waiting its turn, or the next re-plan): thin, dotted
            self.pending[xid], = self.ax.plot([], [], color=c, lw=1.0, ls=(0, (1, 2.5)), zorder=5.5)
            self.trail[xid], = self.ax.plot([], [], color=c, lw=1.0, alpha=0.5, zorder=5)
            # As Planar Motor's tool draws a shuttle: white, a black edge; its colour on a sticker with its number.
            self.body[xid] = Polygon([[0, 0]] * 4, closed=True, facecolor="white", edgecolor="black", lw=2.0,
                                     joinstyle="round", zorder=8)
            self.ax.add_patch(self.body[xid])
            self.sticker[xid] = Circle((0, 0), g.layout.xbot_size * 1000 * 0.22, facecolor=c, edgecolor="none",
                                       zorder=8.5)
            self.ax.add_patch(self.sticker[xid])
            # Which way it is turned: as the stations' arrows, the side that faces a module when docked there.
            self.arrow[xid] = Polygon([[0, 0]] * 3, closed=True, facecolor="black", edgecolor="none", zorder=8.6)
            self.ax.add_patch(self.arrow[xid])
            self.label[xid] =self.ax.text(0, 0, str(k), ha="center", va="center", color="white", fontsize=10,
                                           fontweight="bold", zorder=9)
        self.title = self.ax.set_title("", fontsize=10, color=INK, loc="left")
        self.last_timeline = -1.0
        self.frames, self.last_frame = [], -1.0
        self.fig.canvas.manager.set_window_title("Planned mode: the table routing the units' plans")
        self.fig.show()

    def wait(self, seconds):
        self.fig.canvas.flush_events()
        time.sleep(seconds)

    def update(self, now, table, readings, track_xy, replans, force=False):
        g = self.g
        half = g.layout.xbot_size * 1000 / 2
        for xid, k in self.xids.items():
            r = readings[xid]
            x, y, rz = r.x * 1000, r.y * 1000, r.rz
            corners = [(x + half * (dx * math.cos(rz) - dy * math.sin(rz)), y + half * (dx * math.sin(rz) + dy * math.cos(rz)))
                       for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            self.body[xid].set_xy(corners)
            self.label[xid].set_position((x, y))
            self.sticker[xid].set_center((x, y))
            a = rz + math.pi / 2
            u, v = (math.cos(a), math.sin(a)), (-math.sin(a), math.cos(a))
            tip, base, w = half * 0.9, half * 0.55, half * 0.2
            self.arrow[xid].set_xy([(x + tip * u[0], y + tip * u[1]),
                                    (x + base * u[0] + w * v[0], y + base * u[1] + w * v[1]),
                                    (x + base * u[0] - w * v[0], y + base * u[1] - w * v[1])])
            pts =track_xy[xid][-100:]                 # the last two seconds or so
            self.trail[xid].set_data([p[1] for p in pts], [p[2] for p in pts])
            track = table.executor.tracks.get(xid)
            line = [(x, y)]
            ways = getattr(table, "ways", None)       # a table that is not planned mode's: its own way ahead
            if ways is not None:
                line += ways.get(xid, [])
            elif track is not None:
                for s in track.timeline.steps[track.k:]:
                    if s.kind == "move":
                        line.append(xy(g, s.to))
            shift = (k - (len(self.xids) + 1) / 2) * 9          # side by side where routes share a lane
            self.route[xid].set_data([p[0] + shift for p in line], [p[1] + shift for p in line])
            goal = (getattr(table, "goals", None) or {}).get(xid)
            rest = [line[-1], goal] if goal is not None and math.dist(line[-1], goal) > 1.0 else []
            self.pending[xid].set_data([p[0] + shift for p in rest], [p[1] + shift for p in rest])
        said = [e for e in table.events if e[2] not in ("planned", "go")]
        last = said[-1] if said else None
        text = f"t = {now:5.1f} s     plans made: {table.replans}"
        if last is not None:
            who = f"shuttle {self.xids.get(last[1], last[1])}" if last[1] is not None else ""
            text += f"     {last[0]:5.1f} s: {who} {last[2]} {last[3]}"
        self.title.set_text(text)
        log = getattr(table, "log", None)
        if log is not None:
            self.log_text.set_text("\n".join(line[:95] for line in log.lines[-26:]))
        if force or now - self.last_timeline >= 0.5:
            self.last_timeline = now
            self._timeline(now, table, replans)
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
        if self.args.gif and (force or now - self.last_frame >= 0.5):
            self.last_frame = now
            self.fig.canvas.draw()
            from PIL import Image
            img = Image.frombuffer("RGBA", self.fig.canvas.get_width_height(), bytes(self.fig.canvas.buffer_rgba()))
            self.frames.append(img.convert("RGB").resize((img.width * 3 // 5, img.height * 3 // 5)))

    def _timeline(self, now, table, replans):
        ax = self.tl
        ax.cla()
        horizon = now + 5
        for xid, k in self.xids.items():
            color = SERIES[(k - 1) % 8]
            tl = table.timelines.get(xid)
            track = table.executor.tracks.get(xid)
            if tl is not None and track is not None:
                for s in tl.steps[track.k:]:
                    if s.kind == "dwell":
                        ax.add_patch(Rectangle((s.t0, k - 0.36), s.t1 - s.t0, 0.3, facecolor="none", edgecolor=INK2, lw=0.9))
                        ax.text((s.t0 + s.t1) / 2, k - 0.21, SHORT[s.visit.station], ha="center", va="center", fontsize=6.5,
                                color=INK2)
                        horizon = max(horizon, s.t1 + 2)
            arrived = {}
            for t, x, w, d in table.events:
                if x != xid:
                    continue
                if w == "arrived":
                    arrived[d] = t
                elif w in ("left", "abandoned") and d in arrived:
                    ax.add_patch(Rectangle((arrived[d], k + 0.02), t - arrived[d], 0.34, facecolor=color, edgecolor="white"))
                    ax.text((arrived[d] + t) / 2, k + 0.19, SHORT[d], ha="center", va="center", fontsize=6.5, color="white")
                    del arrived[d]
            for d, t in arrived.items():          # there now
                ax.add_patch(Rectangle((t, k + 0.02), max(0.05, now - t), 0.34, facecolor=color, edgecolor="white", alpha=0.6))
        for t in replans:
            ax.axvline(t, color=GRID, lw=0.8, zorder=0)
        ax.axvline(now, color=INK, lw=1.2)
        ax.set_xlim(0, horizon)
        ax.set_ylim(len(self.xids) + 0.7, 0.3)
        ax.set_yticks(sorted(self.xids.values()))
        ax.set_yticklabels([f"shuttle {k}" for k in sorted(self.xids.values())], fontsize=8, color=INK)
        ax.set_xlabel("time (s)", fontsize=8, color=INK2)
        ax.tick_params(axis="x", labelsize=8, colors=INK2)
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.spines["bottom"].set_color(GRID)
        ax.set_title("At the stations: done (filled), planned (outline); lines: re-plans", fontsize=9, color=INK, loc="left")

    def finish(self, out, hold_s=900, outcome=None):
        """The run over: says so in the window (``outcome``: how it ended), saves it, and keeps it open until
        it is closed (``hold_s`` at most). The table is no longer driven by then."""
        if outcome:
            self.title.set_text(outcome)
            self.title.set_fontweight("bold")
            self.fig.canvas.manager.set_window_title(f"Planned mode: {outcome}")
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()
        self.fig.savefig(out / "live-final.png", dpi=150, bbox_inches="tight")
        if self.frames:
            self.frames[0].save(out / "live.gif", save_all=True, append_images=self.frames[1:], duration=500, loop=0,
                                optimize=True)
            print(f"live.gif: {len(self.frames)} frames", flush=True)
        print("the run is over; the window stays open until it is closed", flush=True)
        t0 = time.monotonic()
        while plt.fignum_exists(self.fig.number) and time.monotonic() - t0 < hold_s:
            plt.pause(0.2)


def figures(args, g, layout, table, xids, now, track_xy, replans, alone, together, clashes):
    shuttle = lambda xid: xids[xid]
    fig, ax = plt.subplots(figsize=(4.6, 6) if layout.rows > layout.cols else (6.4, 4.8))
    draw_graph(ax, g)
    fig.savefig(args.out / "route-graph.png", dpi=180, bbox_inches="tight")
    plt.close(fig)

    fig = plt.figure(figsize=(11, 5.2))
    marks = []
    for c in clashes:
        cell = min(c.cells)
        cx, cy = layout.center(cell)
        marks.append((cx * 1000, cy * 1000, c.t0))
    a1 = fig.add_subplot(1, 2, 1, projection="3d")
    draw_space_time(a1, g, alone, f"Routed alone: {len(clashes)} overlaps", marks)
    a2 = fig.add_subplot(1, 2, 2, projection="3d")
    draw_space_time(a2, g, together, "Routed together, by priority: none")
    a2.legend(loc="upper left", fontsize=7, frameon=False)
    fig.savefig(args.out / "space-time.png", dpi=180, bbox_inches="tight")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 0.6 * len(xids) + 1.4))
    events = table.events
    for xid in xids:
        row = shuttle(xid)
        for station, b, c in table.outlines[xid]:
            ax.add_patch(Rectangle((b, row - 0.42), c - b, 0.3, facecolor="none", edgecolor=INK2, lw=0.9))
        arrived = {}
        for t, x, w, d in events:
            if x != xid:
                continue
            if w == "arrived":
                arrived[d] = t
            elif w in ("left", "abandoned") and d in arrived:
                color = SERIES[(row - 1) % 8]
                ax.add_patch(Rectangle((arrived[d], row - 0.05), t - arrived[d], 0.36, edgecolor=color if w != "left" else "white",
                                       facecolor=color if w == "left" else "white", hatch="////" if w != "left" else None,
                                       lw=1.0))
                ax.text(arrived[d] + (t - arrived[d]) / 2, row + 0.13, SHORT[d] + (" ✗" if w != "left" else ""),
                        ha="center", va="center", fontsize=6.5, color="white" if w == "left" else INK,
                        bbox=None if w == "left" else dict(boxstyle="round,pad=0.1", fc="white", ec="none"))
                del arrived[d]
    for t in replans:
        ax.axvline(t, color=GRID, lw=1.0, zorder=0)
    ax.set_yticks(sorted(shuttle(x) for x in xids))
    ax.set_yticklabels([f"shuttle {shuttle(x)}" for x in sorted(xids, key=shuttle)], fontsize=8, color=INK)
    ax.set_ylim(len(xids) + 0.7, 0.3)
    ax.set_xlim(0, now + 1)
    ax.set_xlabel("time (s)", fontsize=8, color=INK2)
    ax.tick_params(axis="x", labelsize=8, colors=INK2)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.set_title("At the stations: as executed (filled; hatched: failed), as each unit's plan was first routed (outline); grey lines: re-plans",
                 fontsize=9, color=INK, loc="left")
    fig.savefig(args.out / "timeline.png", dpi=180, bbox_inches="tight")
    plt.close(fig)

    n = len(xids)
    fig, axes = plt.subplots(1, n, figsize=(2.3 * n, 3.4) if layout.rows > layout.cols else (2.8 * n, 2.4))
    for ax, xid in zip(axes if n > 1 else [axes], sorted(xids, key=shuttle)):
        draw_table(ax, layout)
        pts = track_xy[xid]
        ax.plot([p[1] for p in pts], [p[2] for p in pts], color=SERIES[(shuttle(xid) - 1) % 8], lw=1.6)
        ax.plot(pts[0][1], pts[0][2], "o", ms=5, color=SERIES[(shuttle(xid) - 1) % 8])
        ax.set_title(f"shuttle {shuttle(xid)}", fontsize=9, color=INK)
    fig.savefig(args.out / "trajectories.png", dpi=180, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    main()
