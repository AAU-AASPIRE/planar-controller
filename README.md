<img src=".github/icon.png" alt="" width="96" align="right">

# planar-controller

Controls a Planar Motor table (PMC) and offers it over OPC UA, built like the lab's generated
IEC 61499 modules: the table and each xbot are modules with an occupation, a PackML module state
manager and skills. An orchestrator occupies a shuttle, runs its `MoveToPosition` skill as often
as it likes, and releases it. All xbots on the table move as one plan, so they get past each
other in narrow passages, and requests for the same place are served in the order they were made.

## Install

On a Linux machine that can reach the PMC (it installs Docker if it is missing, builds the image
and starts the controller; it restarts with the machine):

```bash
curl -fsSL https://raw.githubusercontent.com/AAU-AASPIRE/planar-controller/main/install.sh \
  | bash -s -- --pmc-ip 192.168.10.100 --autostart
```

or from a clone:

```bash
git clone https://github.com/AAU-AASPIRE/planar-controller.git
cd planar-controller
./install.sh --pmc-ip 192.168.10.100 --autostart
```

| Option | |
| --- | --- |
| `--pmc-ip IP` | the PMC's address (empty: search the local network) |
| `--port N` | the OPC UA port (4840) |
| `--shuttles LIST` | the xbot ids to offer, e.g. `1,2,3` (empty: the ones the PMC knows) |
| `--autostart` / `--no-autostart` | Reset and Start the table when the controller starts, or leave it Stopped (the default) |
| `--dir DIR` | where to clone it when not run from a clone (`~/planar-controller`) |
| `--branch NAME` | the branch to install (`main`) |
| `--no-start` | install and build only |

Run it again to update: it pulls, rebuilds and restarts, and keeps `.env` (options change it).

## Run

The controller runs with Docker Compose from the repository folder; its settings are in `.env`
(`install.sh` makes it from `.env.example`):

```bash
docker compose up -d --build     # build and start
docker compose logs -f           # follow the log
docker compose up -d             # after changing .env
docker compose down              # stop
```

| `.env` | Default | |
| --- | --- | --- |
| `PMC_IP` | empty: search | the PMC (the simulation tool: `127.0.0.1`) |
| `OPCUA_PORT` | `4840` | the server is `opc.tcp://<this machine>:<port>/` |
| `SHUTTLES` | the ids the PMC knows | e.g. `1,2,3` |
| `AUTOSTART` | `0` | `1`: Reset and Start the table at start-up, and keep trying while the PMC is not there yet |
| `CASCADE` | `1` | `0`: the table's Reset, Start and Clear do not reach the shuttles; each is commanded on its own, as the line plans it (Stop and Abort always reach them) |
| `DISPLACE_HELD` | `0` | `1`: the planner may push occupied shuttles that are not moving |
| `BLOCKED_TIMEOUT_S` | `0` | seconds a move may wait without getting closer before it fails with Blocked (20); `0`: it waits until the way is free or it is stopped |
| `XBOT_SPEED`, `XBOT_ACCEL` | `0.5`, `2.0` | m/s, m/s² |
| `MQTT_URL`, `MQTT_TOPIC`, `MQTT_PERIOD` | empty, `aaspire/lab/table`, `0.1` | Publish the table's live state for dashboards: one retained JSON message (the table's state; each shuttle's pose in mm and degrees, its module's and its xbot's state) when it changes, at most every `MQTT_PERIOD` s and at least every 5 s, and the table's layout on `<topic>/layout`. Read-only; empty: not published |
| `LOG_LEVEL` | `INFO` | |

The container uses host networking (the PMC's auto search needs it, and the OPC UA port is this
machine's). Docker Desktop on Windows and macOS needs host networking switched on; see the comment
in `docker-compose.yml` for the alternative. The image is healthy while its OPC UA server takes
connections.

Without Docker (Python 3.11, and mono on Linux for pmclib):

```bash
pip install -r requirements.txt dependencies/pmclib-117.9.1-py3-none-any.whl
PMC_IP=127.0.0.1 AUTOSTART=1 python -m planar     # see --help
```

On a Windows PC with OPC UA tools installed, port 4840 is often taken by the OPC UA Local
Discovery Server and 4841 by UaExpert: set `OPCUA_ENDPOINT=opc.tcp://127.0.0.1:4850/`.

## Modules and their OPC UA interface

Namespace `urn:aau:smartproductionlab:planar`. Modules: `PlanarTable` and `PlanarShuttle<N>`
(one per xbot).

| Browse path below `/Objects/<Module>` | |
| --- | --- |
| `Occupation/Occupy(Session)`, `Release(Session)`, `Occupied` | the session is a UUID the client picks |
| `Module/Reset`, `Start`, `Stop`, `Abort`, `Clear` `(Session)`, `ChangeMode` `(Session, Mode)`; `State`, `UnitMode`, `ErrorID` | |
| `Skills/MoveToPosition/Start(Session, X, Y, Rz)`, `Stop`, `Abort`, `Reset` `(Session)` | shuttles only; mm and degrees |
| `Skills/MoveToPosition/State`, `ErrorID`, `Parameters/X,Y,Rz`, `Results/X,Y,Rz` | results: where it ended |
| `Equipment/Xbot/X`, `Y`, `Rz`, `XbotState` | shuttles: the live pose |
| `Equipment/PMC/Connected`, `Columns`, `Rows`, `FlywaySize`, `Holes` | the table: the PMC's connection and the layout it reports (flyways of `FlywaySize` mm in `Columns` by `Rows`, without the `Holes`, given as `"<column>,<row>"` apart by spaces; 0 and empty until connected) |

Every method answers `[Accepted, ErrorID]` at once. An accepted `MoveToPosition` finishes when
the xbot has arrived: its `State` turns Succeeded (3), and Failed (4) with an `ErrorID` if it
cannot get there.

**The skill** (as SKILL_Core): Idle 0, Running 1, Stopping 2, Succeeded 3, Failed 4, Aborted 5.
Start from Idle, Succeeded or Failed; Succeeded returns to Idle after 1.5 s; Stop → Stopping →
Failed with Interrupted (the xbot finishes the slot it is crossing); Abort → Aborted at once (the
xbot stops where it is); Reset only from Aborted. The gate, in order: the caller holds the
occupation (5), the shuttle and the table are in Execute (4), the skill is not running (6), the
parameters are in range (8), then the PMC, the xbot and the target (21, 25 to 29 below).

**The modules** (PackML numbers): Stopped 2 -Reset-> Resetting 15 -> Idle 4 -Start-> Execute 6;
Stop → Stopping 7 → Stopped; Abort → Aborted 9 -Clear-> Stopped. The table's Resetting connects
to the PMC, takes mastership and levitates the xbots; a shuttle's checks that its xbot is there.
The table's Stop and Abort reach every shuttle, its Reset, Start and Clear the shuttles in the
matching state, so one Reset and one Start of the table bring everything up (unless `CASCADE=0`:
then a shuttle's Reset needs the table Idle or in Execute, its Start the table in Execute). Only the occupant
may command an occupied module; Abort is taken from anyone. A lost PMC connection aborts the
table with ErrorID 27; Clear, Reset and Start bring it back. Nothing starts by itself unless
`AUTOSTART=1`: after a restart the line brings the table and shuttles up with its own commands.

**Unit mode** (PackML numbers): every module has its own, a shuttle as well as the table, Production
1 at power-up. `ChangeMode` takes Production 1 or Maintenance 2, in Stopped, Idle or Aborted only
(else NotReady 4), and from the occupant only while occupied. Manual 3 is refused (NotPermitted 5):
a mode that relaxes safeguards is selected at the machine, never commanded. The mode gates nothing
in the controller; the line plans by it.

**ErrorID.** A refused method answers `[False, ErrorID]`; a skill or procedure that fails shows
its ErrorID in `ErrorID` next to its `State`.

| ErrorID | Name | When |
| --- | --- | --- |
| 0 | None | |
| 4 | NotReady | the module or skill is not in a state that takes the command (a skill start while the shuttle or the table is not in Execute, a skill Reset that is not Aborted, ...) |
| 5 | NotPermitted | the caller does not hold the occupation: occupying one another session holds, releasing or commanding one it does not hold |
| 6 | Busy | the skill is running, or the xbot is already on its way |
| 7 | Interrupted | stopped (skill Stop, module or table Stop) before it arrived |
| 8 | OutOfRange | a parameter outside its limits (X, Y 0..10000 mm, Rz -180..180 deg), or an empty session |
| 20 | Blocked | no way to the target within `BLOCKED_TIMEOUT_S` (only when that is set) |
| 21 | XbotFault | the PMC reports the xbot in error, obstacle detected or stopped |
| 22 | PmcError | the PMC refused a command |
| 23 | MotionTimeout | a move did not arrive in time |
| 24 | ProcedureFailed | Resetting or Stopping did not complete |
| 25 | NotOnTable | the target pose is not entirely on flyways (off the edge or over a hole) |
| 26 | AngleNotAllowed | an Rz that is not a multiple of 90 deg, away from a flyway centre |
| 27 | PmcNotConnected | no connection to the PMC (never made, or lost) |
| 28 | XbotNotDetected | the PMC does not report this xbot (missing or landed) |
| 29 | XbotCrooked | the xbot is turned off the axes away from a flyway centre and cannot travel |
| 30 | MotionDeviated | a move ended somewhere else than it was sent |

A typical run: `PlanarTable/Module/Reset`, wait for Idle, `Start`; then per product
`PlanarShuttle1/Occupation/Occupy(id)`, `Skills/MoveToPosition/Start(id, x, y, rz)`, wait for
State 3, ... , `Release(id)`.

## How the xbots move

- The planner works on slots one xbot wide (120 mm, 2 × 2 per flyway). An xbot on a slot centre
  covers that slot; anywhere else (a station pose between slots, a flyway centre) it covers every
  slot it overlaps, and others go around.
- A move whose straight line is free (nothing in the box it sweeps, at most 16 slots) is one
  straight move, slots or not.
- Otherwise all xbots move as one plan (`planar/mapf.py`: LaCAM with PIBT). It finds a way
  whenever there is one, including two xbots passing each other in a one-lane passage by way of
  a pocket, and pushes idle xbots out of the way, bringing them back afterwards. Of the shortest
  routes it takes a straight one: a corner where it has to, not a staircase.
- An xbot whose shuttle is occupied and not moving is never pushed (a station may be working on
  it), nor one whose shuttle is not in Idle or Execute. If such xbots wall a target off, the move
  waits until they leave (or fails with Blocked after `BLOCKED_TIMEOUT_S`, if that is set).
- Requests for the same place are served in the order they were made: a younger one waits, on a
  slot where the planner can move it aside, until the older one has arrived there and left again.
- Plans are executed by dependencies, not by time: an xbot starts into a slot only once the xbot
  that was there has fully left it, so a slow or late xbot cannot cause a collision.
- The PMC rotates an xbot only on a flyway centre. A turn claims a whole flyway, waits until the
  others have left it, drives to its centre, turns and drives out. An xbot travels only square to
  the axes; another angle is possible only as the final pose on a flyway centre.
- Two xbots off the slots may stand side by side and touch (sharing slots): a final move, a turn
  or a step back onto a slot is checked against the other xbots' real squares. Into a gap between
  two xbots it touches on both sides it comes from one xbot width beside the gap, straight in,
  and leaves the same way.
- An unoccupied xbot left off the slots steps back onto the nearest one.

## Development

| | |
| --- | --- |
| `planar/statemachines.py` | occupation, module state manager, skill core |
| `planar/modules.py` | the table and shuttle modules on the coordinator |
| `planar/coordinator.py` | turns tasks into plans and plans into motions |
| `planar/mapf.py` | the multi-xbot planner |
| `planar/layout.py` | the table: flyways, holes, slots, footprints, boxes |
| `planar/pmc_driver.py`, `planar/sim_driver.py` | pmclib, and a kinematic stand-in for tests |
| `planar/opcua_server.py` | the OPC UA address space |
| `planar/__main__.py` | settings, start-up, autostart |

```bash
pip install -r requirements.txt dependencies/pmclib-117.9.1-py3-none-any.whl pytest
python -m pytest tests                    # no PMC needed; about 90 s
python tests/stress_contention.py 40      # 480 runs: many xbots, one place, in order, no collisions
```

`tests/line_scenario.py` is a production line driven through OPC UA only: product agents, each
with its own client and session, occupy whichever shuttle is free, take it clockwise through
Infeed, Filling, Stoppering, Capping and Outfeed (stations at or near the edge of the 4 x 3
simulation table), send the product straight to the Outfeed when a step fails, and release the
shuttle there. `tests/test_line.py` runs it on the simulated driver; against a running
controller and the PMC (or its simulation tool):

```bash
python tests/line_scenario.py --endpoint opc.tcp://127.0.0.1:4840/ --agents 3 --products 3 --fail 0.2
```

pmclib is Planar Motor's and not on PyPI; the wheel is in `dependencies/`. 117.9.1 works with PMC
firmware 117.17.35 and later. 117.15.01 (May 2026) needs firmware 117.26.45 and adds nothing this
controller uses (zone and sector activation options, failed flyway recovery, xbot weighing).
