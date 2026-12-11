# Planned mode

The table has two modes:

- **Reactive** (what the coordinator does, in free or [line mode](line-mode.md)): a product agent sends
  its shuttle somewhere when its step is due (`MoveToPosition`). The table plans paths only for the goals
  it has at that moment.
- **Planned** (`planar/planned.py`): the transport agent gives the table each unit's plan, as the product
  agents negotiated it: the stations it visits in order, when each is booked and for how long, and the
  unit's priority. The table routes every shuttle's whole way in space and time. It tells the transport
  agent when each shuttle should reach each station. While running, a shuttle leaves a station only when
  its product agent says go.

Planned mode is a library with a demo so far. It is not yet behind the OPC UA interface, and
`python -m planar` does not run it.

**Status (1 Dec 2026): the space-time planning below is experimental.** With the product agents in
the loop (aaspire-mas's transport agent) on Planar Motor's simulator, it got stuck. Each plan routes
every shuttle through all its remaining stations and home, against times that are always somewhat off.
When one of those long routes cannot be found, that shuttle is held where it stands, and nothing
guarantees it ever moves again.

The line therefore runs the other way (aaspire-mas `planar_port.CoordinatedTablePort`):

- The agents decide who goes where and in which order (their bookings).
- The transport agent only sequences the shuttles: to a station's dock when it is free and the shuttle
  is next there, else into its queue, else wait.
- This controller's reactive coordinator (LaCAM with PIBT) finds every path.

On the simulator that ran six units on three shuttles in 88 s, every shuttle back in the Infeed's queue.
The route graph below is still what the stations, queues and travel times come from.

The space-time search runs in that setting too, with a short horizon (`planar/windowed.py`, see
[Windowed paths](#windowed-paths)): the port sends it the same goals it sends the coordinator. It is the
line's default where the route layout is free (all three of `config/routes/`); on a layout of lanes only,
the coordinator finds the paths.

## The route graph

A directed graph in XY (`RouteGraph`), read from a route layout (`config/routes/*.json`, mm and degrees):

```json
{"lanes": [{"name": "ring", "points": [[180, 180], [180, 780], ...], "oneWay": true}],
 "turnSpots": [[360, 360], [360, 600]],
 "stations": {"Inspection": {"dock": [660, 420, -90], "queue": [[660, 540], [660, 660]],
                             "entry": [[540, 660]], "exit": [[540, 420]]}, ...}}
```

| | Rule |
| --- | --- |
| Lanes | A shuttle moves along a lane only in its direction (both ways if not `oneWay`), from slot to slot. It leaves a lane only into a station's queue (at an `entry`), onto a turn spot, or from a dock (`exit`). |
| Turn spots | Only at a flyway's centre, where the PMC turns a shuttle. A turn takes the whole flyway (its four slots) while it lasts, and is reserved like a move. Put turn spots off the lanes where the table allows: then a turn blocks no through traffic. The lab's layout has both inside its ring. A turn spot may also be crossed without turning (a shortcut through the middle). |
| Docks | A station's transfer point (`[x, y, rz]`), never on a lane: a shuttle held there would block it. A shuttle has the station's orientation there. |
| Queues | Fixed places before a dock, the one next to it first. Only shuttles visiting that station enter them. They are joined only at the tail and move only forward: first come, first served, no overtaking, no turning (a shuttle turns before it joins). |
| Waiting | Unlimited at docks, in queues, on plain slots and on lane slots: a shuttle waits where it is rather than go round the ring (the others are routed around it). On a turn spot at most 1 s (`WAIT_LIMIT_S`). A station with no queue (the fillers side by side) is waited for at the station before, or on the lane. |
| Links | An `entry` or `exit` point that is not a lane slot, dock or queue becomes a slot of its own. The lab's Outfeed exits to one, which leads into the Infeed's queue. |

**One station in front of a flyway.** A layout with two docks in front of one flyway is refused.

`RouteGraph.describe()` prints it. Example: the lab's table as a layout of lanes only (`tests/lab-lanes.json`,
the lane rules' tests; the lab's own layout, `config/routes/lab.json`, is free): arrows are lane
directions, D a dock, digits a queue, T a turn spot's flyway, s a link slot, # an unused slot, `.` the
missing flyway. The stations, in the order a unit visits them: the Infeed (bottom left), the two fillers
side by side on the left edge (a flyway each; a unit takes either), Stoppering and Capping (top),
Inspection (right), the Outfeed (bottom right).

```
1D1D..
2>>v..
3^T>v2
D^TTv1
#^TTvD
D^TTv2
D^<<<1
1234sD
```

### Free mode

With `"free": true` the graph is the table's grid of slots, as the coordinator's free mode sees it:

- Every slot that is no dock, queue place or lane slot is a place (s). A shuttle moves between any two
  neighbours, both ways.
- A lane is a preferred way, a highway joined and left at any slot: against it a move is planned twice as
  slow (`AGAINST_FACTOR`), so that a shuttle waiting on a lane never walls a corner off.
- A dock or queue place is entered from any free neighbour, by the shuttles visiting its station; a
  shuttle standing in a station's places leaves through them, forwards.
- A shuttle turns on any flyway's centre with the whole flyway free (`turnSpots` may list fewer). Turned on
  a station's flyway, it goes from the centre straight into the station's dock or queue there.
- `buffers` names the slots where a shuttle waits out of the way.
- No `entry` or `exit` needed.

The simulation tool's full table (`config/routes/sim-full.json`): one station per edge flyway,
visited clockwise, each queue along the edge before its station, the Infeed's along the bottom, the
middle for buffers:

```
Ds1D1Ds2
1++++++1
D+ssss+D
1+ssss+2
D++++++1
123456sD
```

## Routing plans in time

`Planner.plan(requests)` routes the plans one at a time, in priority order (prioritized planning with
safe intervals, SIPP):

- A route is a list of timed steps: move, turn, wait, dwell (the station's step), and stay (at the end).
  Each step holds the slots it sweeps from its start to its end.
- A plan of lower priority is routed around the reservations of the ones above it, with `MARGIN_S`
  (0.15 s) between two shuttles on a slot.
- A shuttle not yet routed holds where it stands only as long as it must. That is its step there, if it is
  at its next station, then 1.5 s to get out. The ones above it may plan to use the place after that.
- One that then cannot be routed is moved to the front and all are routed again. Its priority is raised for
  that plan only; the routes with the fewest left unrouted are kept.
- Shuttles standing in the same station's queue or dock are routed front first, whatever their priority.
  One behind cannot get past one ahead, so routing it first would route it through the one ahead.
- After its last station a shuttle ends in its `end` station's queue, as far forward as it can get to. On
  the lab table that is the Infeed's. First come, first served there too: a shuttle coming back ends
  behind the shuttles parked there with nothing to do, and a parked one moves up only to behind the one
  parked ahead of it (further at a later plan).
- A route that does not get through its stations is not tried again with another end place.
- The search keeps, for each place, heading and free time window, only the earliest arrival: a later one
  could not do better, since it may wait there as long as it likes. Where waiting is limited (a lane slot,
  a turn spot) that is not so. A later arrival may leave later, as a shuttle going round for a busy
  station must, so there arrivals a second (`WHEN_S`) apart are kept apart.

`conflicts(a, b)` compares two routes in time: the slots both hold at overlapping times. On the lab's table,
five units' plans routed each as if alone overlap 530 times between all 10 pairs. Routed together, they
do not overlap, and planning takes about 0.3 s (40 ms when every station had a queue to wait in).

Times come from the coordinator's motion model: 0.5 m/s, 2 m/s², a turn at 3 rad/s. A straight run costs
one acceleration, not one per slot.

## Executing by dependencies

The times are estimates, so the `Executor` does not run the routes by the clock. It builds an action
dependency graph from them: on each slot, whoever was planned to hold it before. A shuttle takes a step
once every shuttle planned on the step's slots before it has left them. A late shuttle delays the ones
behind it but cannot cause a collision. Straight moves that are ready are merged into one PMC move, along a
queue too. As in the coordinator, a move does not go into the trail of another's move that has longer than
0.4 s to go.

**Rounded corners.** Where the driver can (the PMC, the simulated driver), two straight runs at a right
angle, every step of both ready, go as one move: a line, a quarter circle (radius a quarter slot, 30 mm),
a line, without stopping at the corner (the PMC's motion buffer, `PmcDriver.move_blended`). The arc cuts
into the slot inside the corner: it is rounded only if no other shuttle stands on that slot, moves through
it or is routed through it, and the slot stays the shuttle's until it arrives (a re-plan routes the others
around it). A rounded corner stopped by an obstacle is sent again straight: to the corner if it stopped
before the arc, else on to its end.

At a station the shuttle waits for the product agent's `go` (`PlannedTable.go`): its step there is done.
A visit with `hold=False` (the Outfeed's unloading) ends after its time.

## Re-planning

`PlannedTable` re-routes every plan from where the shuttles are. A move in flight finishes first, and a
step under way at a station keeps its shuttle there. It does this when:

- a plan is submitted or changed (`submit`);
- a unit is rerouted (`reroute`): its step failed, and it goes on to the Outfeed to be scrapped, say. The
  step it was held at ends;
- a station is more than 2 s late with its go (`REPLAN_LATE_S`). The step is then assumed to take 2 s
  more each time.

`schedule(xid)` gives the expected (station, arrive, start, end) for the transport agent to give back to
the product agent.

## The demo

```sh
python tools/demo_planned.py                          # the lab's table, the simulated driver
python tools/demo_planned.py --slow 1.8 --reroute 3   # fillers slower than booked; unit 3 scrapped
python tools/demo_planned.py --driver pmc --table sim --shuttles 3   # Planar Motor's simulator
python tools/demo_planned.py --driver pmc --table sim --shuttles 3 --tour --rounds 2 --live --gif
```

`--tour` sends each unit to every station, clockwise from the Infeed. `--rounds` gives each shuttle that
many units one after the other: a new plan is submitted each time a shuttle is back in the Infeed's queue.

`--live` opens a window while the run goes. It shows:

- the lanes in green;
- each shuttle, turned as it is, with the route it still has to go in its own colour;
- the stations' timeline: done and planned;
- the run's log.

`run-log.txt` keeps that log. It has each unit's plan and the times the table gave it, and every re-plan:
why (which shuttle is late at which station), and whose finish times it moved and by how much. The plans
in the demo are fixed; no agents negotiate them yet.

Each shuttle carries one unit through Infeed, Filling, a stoppering station (alternately Stoppering and Stoppering2: the slowest step),
Capping, Inspection and Outfeed, then goes back to the Infeed's queue. The demo plays the stations: each sends go
after its step's time. It writes four figures: the route graph, the routes in (x, y, t) made alone and
together, a timeline of each unit's stations (planned and as executed, with the re-plans), and each
shuttle's trajectory. On the PMC (`--driver pmc`) it first brings the xbots to the Infeed's queue with
the PMC's auto routing. `config/routes/sim.json` lays the stations out on the simulation tool's table
(4 × 3, flyway (2, 1) missing).

## Windowed paths

`planar/windowed.py` (`WindowedTable`) finds the paths for goals sent one at a time, with
the coordinator's calls (`connect`, `submit`, `pin`, `tick`). aaspire-mas's `CoordinatedTablePort` uses it
with `paths="windowed"` (`planned_line --paths windowed`): the agents still decide who goes where.

- **A window.** Each shuttle is routed around the others' routes only for the next 5 s (`window_s`);
  beyond that the table counts as free (windowed cooperative A*). Shuttles standing still count for
  ever. A route is found whenever a shuttle is not walled in, and quickly.
- **Routed again** every second (`replan_s`), when a shuttle gets a goal and when one reaches it; the part
  being driven is always inside a window planned without conflicts.
- **Executed by dependencies**, as above; a stopped move is sent again.
- A goal with no route for 15 s is given back failed: the port decides again.

Measured against the coordinator (aaspire-mas `baby/planned_bench.py`, simulated time): see the design log
(1 Dec 2026).

## Not yet

- **Behind the OPC UA interface.** A mode switch, methods to submit a plan, reroute it and say go, and the
  schedule as a variable. The transport agent then uses them.
- **Booking times from the table.** The product agents' estimates of travel time do not come from the
  table yet, so a plan's booked start (`Visit.earliest`) may not match the route. The transport agent then
  gives the expected times back, and the product agent renews its bookings if they moved.
- **Faults.** A shuttle in a fault stops; its route stays, and the ones that depend on it wait. A fault
  should take it out of the plan, and the others should be routed around it.
- **One graph per layout,** written by hand. The AAS Web UI's Configurator draws lanes, turn spots and the
  idle area for line mode, but not yet docks and queues.
