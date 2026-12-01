"""Planned mode, shown: units' plans routed on the table in space and time, executed, plotted.

    python tools/demo_planned.py                          # the lab's table, the simulated driver
    python tools/demo_planned.py --slow 1.8 --reroute 3   # fillers slower than booked; unit 3 scrapped at its filler
    python tools/demo_planned.py --driver pmc --table sim # Planar Motor's simulator (tools/pmc-sim.ps1 start)

Each shuttle carries one unit: Infeed, a filler (alternately Filling and Filling2, as the product agents
would choose), Stoppering, Capping, Outfeed, back to the Infeed's queue. The stations send go after their
step's time (a filler: its booked time times --slow, give or take 10 %). Writes into --out:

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

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Rectangle  # noqa: E402

from planar.layout import Layout  # noqa: E402
from planar.planned import Order, PlannedTable, Planner, Request, RouteGraph, Visit, conflicts  # noqa: E402

TABLES = {
    "lab": (Layout(cols=3, rows=4, holes=frozenset({(2, 3)})), ROOT / "config" / "routes" / "lab.json"),
    "sim": (Layout(cols=4, rows=3, holes=frozenset({(2, 1)})), ROOT / "config" / "routes" / "sim.json"),
}
# the reference categorical palette, in its fixed order (one hue per shuttle)
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
INK, INK2, GRID, FLYWAY = "#191919", "#666666", "#d9d9d9", "#f2f2f2"
FILLERS = ["Filling", "Filling2"]
SHORT = {"Infeed": "In", "Filling": "Fill", "Filling2": "Fill2", "Stoppering": "Stop", "Capping": "Cap", "Outfeed": "Out"}


def vial(k, fill_s, holds=True):
    return [Visit("Infeed", 2.0), Visit(FILLERS[k % 2], fill_s), Visit("Stoppering", 3.0), Visit("Capping", 3.0),
            Visit("Outfeed", 2.0, hold=False)]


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


def draw_graph(ax, g):
    draw_table(ax, g.layout)
    for p in g.places.values():
        if p.kind == "spot":
            c = min(p.cells)
            pitch = g.layout.pitch * 1000
            ax.add_patch(Rectangle((c[0] * pitch, c[1] * pitch), 2 * pitch, 2 * pitch, facecolor="none",
                                   edgecolor=INK2, lw=1.0, ls=(0, (3, 3)), zorder=1))
            ax.plot(p.x * 1000, p.y * 1000, marker="o", ms=9, mfc="white", mec=INK2, mew=1.5, zorder=4)
    for edges in g.out.values():
        for e in edges:
            a, b = xy(g, e.frm), xy(g, e.to)
            kinds = {g.places[e.frm].kind, g.places[e.to].kind}
            lane = kinds == {"lane"}
            spot = "spot" in kinds
            ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=9 if lane else 7,
                                         color=INK if lane else INK2, lw=1.6 if lane else 0.9,
                                         ls="-" if not spot else (0, (2, 2)), shrinkA=6, shrinkB=6, zorder=2))
    for name, st in g.stations.items():
        x, y = xy(g, st.dock)
        ax.add_patch(Rectangle((x - 50, y - 50), 100, 100, facecolor="white", edgecolor=INK, lw=1.4, zorder=3))
        a = math.radians(st.rz + 90)        # the side of the shuttle that faces the module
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
    p.add_argument("--fill", type=float, default=8.0, help="the fillers' booked time, s")
    p.add_argument("--slow", type=float, default=1.0, help="the fillers' actual time over the booked")
    p.add_argument("--reroute", type=int, metavar="XID", help="scrap this unit at its filler: on to the Outfeed")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--out", type=Path, default=Path("demo-planned"))
    args = p.parse_args()
    layout, spec = TABLES[args.table]
    g = RouteGraph(layout, json.loads(spec.read_text(encoding="utf-8")))
    infeed = g.stations["Infeed"]
    starts = [xy(g, n) for n in (infeed.dock,) + infeed.queue][:args.shuttles]
    args.out.mkdir(parents=True, exist_ok=True)

    # the plans, routed alone and together
    def requests():
        return [Request(k + 1, k, g.place_at(x / 1000, y / 1000), 0.0, vial(k, args.fill), end="Infeed")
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
        table, xids, now, track_xy, replans = execute(args, g, driver, pmc, starts)
    finally:
        if pmc is not None:
            driver.close()          # every pmclib program must (see tools/pmc-sim.ps1)
    figures(args, g, layout, table, xids, now, track_xy, replans, alone, together, clashes)
    print(f"figures in {args.out.resolve()}")


def execute(args, g, driver, pmc, starts):
    xids = {k + 1: k + 1 for k in range(len(starts))}
    if pmc is not None:
        found = bring_to(driver, starts)
        xids = {xid: k + 1 for xid, k in found.items()}           # PMC xbot id -> shuttle number
    table = PlannedTable(g, driver)
    for xid, k in xids.items():
        table.orders[xid] = Order(xid, k - 1, vial(k - 1, args.fill), "Infeed")
    table.replan(0.0)
    planned = {xid: table.timelines[xid] for xid in xids}
    rng = random.Random(args.seed)
    need, track_xy, replans = {}, {xid: [] for xid in xids}, []
    now, t0 = 0.0, time.monotonic()
    rerouted = False
    while now < 300:
        if pmc is None:
            now += 0.02
            driver.advance(now)
        else:
            time.sleep(0.02)
            now = time.monotonic() - t0
        before = table.replans
        table.tick(now)
        if table.replans != before:
            replans.append(now)
        for xid, track in table.executor.tracks.items():
            s = table.executor.current(xid)
            if s is None or s.kind != "dwell" or track.dwell_since is None or not s.visit.hold or track.go:
                continue
            slow = args.slow if s.visit.station in FILLERS else 1.0
            took_s = need.setdefault(s.visit.id, s.visit.duration * slow * rng.uniform(0.9, 1.1))
            if args.reroute == xids.get(xid) and s.visit.station in FILLERS and not rerouted and now - track.dwell_since > 2:
                rerouted = True
                print(f"{now:6.1f} s  unit {args.reroute}: its filling failed, scrapped: on to the Outfeed")
                table.reroute(xid, [Visit("Outfeed", 2.0, hold=False)], now)
                replans.append(now)
                continue
            if now - track.dwell_since >= took_s:
                table.go(xid, now)
        r = driver.read()
        for xid in xids:
            track_xy[xid].append((now, r[xid].x * 1000, r[xid].y * 1000))
        if table.executor.finished():
            break
        faults = [x for x, rd in r.items() if rd.state == "fault"]
        if faults:
            raise SystemExit(f"{now:.1f} s: xbots {faults} in a fault: {[r[x].detail for x in faults]}")
    collisions = getattr(driver, "collisions", None)
    print(f"done in {now:.1f} s; {table.replans} plans made; "
          + (f"collisions: {len(collisions)}" if collisions is not None else "on the PMC, no xbot faulted"))
    table.first = planned
    return table, xids, now, track_xy, replans


def figures(args, g, layout, table, xids, now, track_xy, replans, alone, together, clashes):
    shuttle = lambda xid: xids[xid]
    planned = table.first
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
        for v, a, b, c in planned[xid].visits():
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
    ax.set_title("At the stations: as executed (filled; hatched: failed), as first planned (outline); grey lines: re-plans",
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
