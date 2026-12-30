"""Weigh what the shuttles carry with the table itself, learn the loads and name them again.

    python tools/weigh.py look                                  # where the shuttles are; takes no mastership
    python tools/weigh.py bring --shuttles 1 --to ne            # MOVES it to a corner of its flyway and turns it to 0
    python tools/weigh.py noise --shuttles 1 --seconds 0.2 1    # how alike readings are, and what each costs in time
    python tools/weigh.py learn bare=1,3,4                      # every shuttle without a holder: always first
    python tools/weigh.py learn syringe=1 cartridge=3 vial-18=4 # a holder on each
    python tools/weigh.py learn syringe+syringe=1               # and with a product in it
    python tools/weigh.py table                                 # what was learned, and what cannot be told apart
    python tools/weigh.py identify --shuttles 1 3 4 --holder syringe   # exit code 1 unless each surely has it
    python tools/weigh.py bring --shuttles 1 --to centre --rz 90       # back to where the robots expect it

Planar Motor (docs.planarmotor.com, "Weigh XBot"): resolution 0.1 g, repeatability about 0.2 g; at a height of 1 mm,
unturned, two edges of the shuttle on two edges of a flyway (a corner of it), and always at the same place, since the
weight depends on it. So a shuttle elsewhere or turned is refused, unless --anywhere; its height is changed for the
weighing (--height) and put back. A shuttle without a holder shakes at 1 mm (28 Dec 2026: 7 g between two weighings):
then learn a holder on every shuttle first and give it as --reference.

It takes the table's mastership: the planar controller must not run, and nothing may reach over the table. Only bring
moves shuttles in X, Y and Rz, each within its own flyway and only with no other near. Shuttles that lie on the table
are refused, unless --levitate says they may be lifted.

A load learned by mistake is taken out of the file (--file), one line for each weighing.
"""

import argparse
import math
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from planar.driver import WEIGH_S, DriverError
from planar.weighing import BARE, Weighing, Weights, summary

PMC = "172.20.100.230"
FILE = Path(__file__).resolve().parents[1] / "config" / "weights.json"
MOVED_MM = 0.05       # more than this between before and after a weighing is said
FLYWAY_MM = 240.0
CORNER_MM = 60.0      # a shuttle's centre from the flyway's edges when two of its own lie on them
CORNERS = {"sw": (-1, -1), "se": (1, -1), "nw": (-1, 1), "ne": (1, 1), "centre": (0, 0)}
PLACE_MM, TURN_DEG = 0.5, 0.2    # how well it has to stand there
ROOM_MM = 172.0       # to every other shuttle's centre while one is brought: both may be turned any way
SPEED, ACCEL = 0.1, 0.5
TURN = dict(turn_speed=0.6, turn_accel=2.0)      # slow: a tall pedestal with a product turns with it
SETTLE_S = 0.5        # at the height, before it weighs
WAIT_S = 15.0


def line(xid, r):
    """A shuttle's reading in mm and degrees."""
    return (f"shuttle {xid}: X {r.x * 1e3:.1f} Y {r.y * 1e3:.1f} Rz {math.degrees(r.rz):.1f} height {r.z * 1e3:.2f}, "
            f"{r.state} {r.detail}{', landed' if r.landed else ''}")


def look(ip):
    """Print each shuttle's place and state as the PMC has them, without mastership; True if all float at rest."""
    from planar.pmc_driver import PmcDriver, xbot_cmd, pm
    driver = PmcDriver(ip)
    try:
        driver.detect()
        infos = xbot_cmd.get_all_xbot_info(pm.ALLXBOTSFEEDBACKOPTION(0))
        for i in infos:
            print(f"shuttle {i.xbot_id}: X {i.x_pos * 1e3:.1f} Y {i.y_pos * 1e3:.1f} Rz {math.degrees(i.rz_pos):.1f} "
                  f"height {i.z_pos * 1e3:.2f}, {i.xbot_state.name}")
        return bool(infos) and all(i.xbot_state == pm.XBOTSTATE.XBOT_IDLE for i in infos)
    finally:
        driver.close()


def look_or_exit(ip):
    """look(), a PMC that does not answer said in one line."""
    try:
        return look(ip)
    except DriverError as e:
        sys.exit(f"stopped: {e}")


def flyway_centre(r):
    """The middle (mm) of the flyway under a shuttle."""
    return tuple((math.floor(v * 1e3 / FLYWAY_MM) + 0.5) * FLYWAY_MM for v in (r.x, r.y))


def turned(r, degrees=0.0):
    """How far (degrees) a shuttle is from that turn."""
    return abs((math.degrees(r.rz) - degrees + 180) % 360 - 180)


def why_not_here(r):
    """What is wrong with a shuttle's place for weighing, or None."""
    x, y = flyway_centre(r)
    off = max(abs(abs(r.x * 1e3 - x) - CORNER_MM), abs(abs(r.y * 1e3 - y) - CORNER_MM))
    wrong = [f"{off:.1f} mm from a corner of its flyway"] if off > PLACE_MM else []
    if turned(r) > TURN_DEG:
        wrong.append(f"turned by {math.degrees(r.rz):.1f} degrees")
    return " and ".join(wrong) or None


def at_rest(driver, xid):
    """The shuttle's Reading; DriverError unless it floats at rest."""
    r = driver.read().get(xid)
    if r is None or r.state != "idle" or r.landed:
        raise DriverError(f"shuttle {xid} does not float at rest: {r and (r.detail or r.state)}")
    return r


def settle(driver, xid, there):
    """Wait until the shuttle rests and there(its Reading) is true."""
    end = time.monotonic() + WAIT_S
    while True:
        time.sleep(0.05)
        r = driver.read()[xid]
        if r.state in ("fault", "off"):
            raise DriverError(f"shuttle {xid}: {r.state} {r.detail}")
        if r.state == "idle" and there(r):
            return r
        if time.monotonic() > end:
            raise DriverError(f"shuttle {xid} did not get there: {line(xid, r)}")


def to_height(driver, xid, mm):
    """Bring a floating shuttle to a height and let it settle."""
    driver.levitate(xid, mm / 1e3)
    settle(driver, xid, lambda r: abs(r.z * 1e3 - mm) < 0.1)
    time.sleep(SETTLE_S)


def bring(driver, args):
    """Take shuttles to a corner (or the centre) of their own flyway, one after the other, turned to --rz."""
    for xid in args.shuttles:
        r = at_rest(driver, xid)
        (x, y), here = flyway_centre(r), (r.x * 1e3, r.y * 1e3)
        to = tuple(c + side * CORNER_MM for c, side in zip((x, y), CORNERS[args.to]))
        turn = turned(r, args.rz) > TURN_DEG
        path = [here, (x, y), to] if turn else [here, to]         # it turns only on the flyway's middle
        for other, o in driver.read().items():
            near = min(_distance((o.x * 1e3, o.y * 1e3), a, b) for a, b in zip(path, path[1:]))
            if other != xid and near < ROOM_MM:
                raise DriverError(f"shuttle {other} is {near:.0f} mm from shuttle {xid}'s way: move it off first")
        for i, (px, py) in enumerate(path[1:]):
            driver.move(xid, px / 1e3, py / 1e3, SPEED, ACCEL)
            settle(driver, xid, lambda q: math.hypot(q.x * 1e3 - px, q.y * 1e3 - py) < PLACE_MM)
            if turn and i == 0:
                driver.rotate(xid, math.radians(args.rz))
                settle(driver, xid, lambda q: turned(q, args.rz) < TURN_DEG)
        print(line(xid, driver.read()[xid]), flush=True)
    return 0


def _distance(p, a, b):
    """From a point to the line between a and b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    f = 0.0 if length == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length))
    return math.hypot(a[0] + f * dx - p[0], a[1] + f * dy - p[1])


def weigh(driver, xid, count, seconds, args):
    """Weigh a shuttle count times at --height, then back to its own; (grams of each, seconds each took, its Reading
    while it weighed). Says if it moved meanwhile."""
    r = at_rest(driver, xid)
    if (why := why_not_here(r)) and not args.anywhere:
        raise DriverError(f"shuttle {xid} is {why}: bring it to one, or --anywhere")
    change = abs(r.z * 1e3 - args.height) > 0.1
    try:
        if change:
            to_height(driver, xid, args.height)
        before = at_rest(driver, xid)
        grams, took = [], []
        for _ in range(count):
            start = time.monotonic()
            grams.append(driver.weigh(xid, seconds) * 1000)
            took.append(time.monotonic() - start)
        after = driver.read()[xid]
    finally:
        if change:
            driver.levitate(xid, r.z)
    if change:
        settle(driver, xid, lambda q: abs(q.z - r.z) < 1e-4)
    moved = [(b - a) * 1e3 for a, b in ((before.x, after.x), (before.y, after.y), (before.z, after.z))]
    if any(abs(m) > MOVED_MM for m in moved):
        print(f"  shuttle {xid} moved while it weighed: X {moved[0]:+.2f} Y {moved[1]:+.2f} Z {moved[2]:+.2f} mm")
    return grams, took, before


def noise(driver, args):
    """Repeat weighings for each shuttle and time given: their spread, and how long one takes."""
    for xid in args.shuttles:
        for seconds in args.seconds:
            grams, took, _ = weigh(driver, xid, args.count, seconds, args)
            mean, spread = summary(grams)
            print(f"shuttle {xid}, {seconds:g} s: {mean:.2f} g, "
                  f"standard deviation {spread:.2f}, from {min(grams):.2f} to {max(grams):.2f}, "
                  f"last less first {grams[-1] - grams[0]:+.2f}; one takes {sum(took) / len(took):.2f} s", flush=True)
    return 0


def learn(driver, args, weights):
    """Weigh each load on its shuttles and keep it in the file at once."""
    for load, shuttles in args.loads:
        for xid in shuttles:
            grams, _, at = weigh(driver, xid, args.count, args.duration, args)
            mean, spread = summary(grams)
            weights.weighings.append(Weighing(
                load, xid, round(mean, 3), round(spread, 3), len(grams), args.duration,
                datetime.now().isoformat(timespec="seconds"), round(at.x * 1e3, 2), round(at.y * 1e3, 2),
                round(math.degrees(at.rz), 2), round(at.z * 1e3, 3)))
            weights.save(args.file)
            zero, ref = weights.zero(xid), weights.reference
            over = f", {mean - zero:+.2f} g over {ref}" if zero is not None and load != ref else ""
            print(f"shuttle {xid} {load}: {mean:.2f} g (standard deviation {spread:.2f}){over}", flush=True)
            if zero is None:
                print(f"  shuttle {xid} was never weighed {ref}: this counts only once it was")
            _say_elsewhere(weights, xid, at)
    return 0


def _say_elsewhere(weights, xid, at):
    """Say if the shuttle was weighed with the reference at another place, turn or height."""
    for w in weights.references(xid)[-1:]:
        if math.hypot(at.x * 1e3 - w.x, at.y * 1e3 - w.y) > 1 or abs(at.z * 1e3 - w.z) > 0.2 or turned(at, w.rz) > 1:
            print(f"  the {weights.reference} weight is from X {w.x:.0f} Y {w.y:.0f} Rz {w.rz:.0f} height {w.z:.1f}: "
                  f"not the same place, the difference may be wrong")


def table(weights):
    """Print the loads learned and the pairs that one weighing cannot tell apart."""
    means = weights.means()
    if not means:
        print(f"nothing learned yet, or no shuttle weighed {weights.reference}")
        return 1
    found = weights.over_zero()
    for load, grams in means.items():
        print(f"{load:28} {grams:8.2f} g   weighed {len(found[load])} times")
    print(f"a weighing may be {weights.tolerance():.2f} g off" +
          ("" if weights.repeated() else "; more in truth: no load was weighed twice, take one off, on and weigh again"))
    pairs = weights.confused()
    for a, b, apart in pairs:
        print(f"NOT told apart: {a} and {b}, {apart:.2f} g")
    if not pairs:
        print("every load is told from every other")
    return 0


def identify(driver, args, weights):
    """Weigh the shuttles and name their loads; 1 if one is unknown, not clear, or not the holder asked for."""
    result = 0
    for xid in args.shuttles:
        grams, _, at = weigh(driver, xid, args.count, args.duration, args)
        answer = weights.identify(xid, summary(grams)[0])
        what = " or ".join(answer.loads) or "nothing it knows"
        verdict = ""
        if args.holder:
            fits = answer.fits(args.holder)
            verdict = {True: f": has the {args.holder} holder", False: f": NOT the {args.holder} holder",
                       None: f": may or may not be the {args.holder} holder"}[fits]
            result |= fits is not True
        else:
            result |= len(answer.loads) != 1
        print(f"shuttle {xid}: {answer.grams:.2f} g over {weights.reference} (within {answer.tolerance:.2f}), {what}{verdict}",
              flush=True)
        _say_elsewhere(weights, xid, at)
    return int(result)


def load_on(text):
    """``load=1,3`` as (load, [1, 3])."""
    load, _, shuttles = text.partition("=")
    try:
        found = load.strip(), [int(s) for s in shuttles.split(",")]
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r}: write a load and its shuttles, syringe=1,3") from None
    if not found[0]:
        raise argparse.ArgumentTypeError(f"{text!r} names no load")
    return found


def parser():
    """The command line."""
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--ip", default=PMC)
    p.add_argument("--file", type=Path, default=FILE, help="the loads learned")
    p.add_argument("--reference", default=BARE, metavar="LOAD", help="the load every weight counts from")
    p.add_argument("--levitate", action="store_true", help="lift shuttles that lie on the table")
    sub = p.add_subparsers(dest="command", required=True)
    sub.add_parser("look")
    sub.add_parser("table")
    n = sub.add_parser("noise")
    n.add_argument("--seconds", type=float, nargs="+", default=[WEIGH_S], help="times to weigh over")
    br = sub.add_parser("bring")
    br.add_argument("--to", choices=CORNERS, required=True, help="which corner of its flyway, or its centre")
    br.add_argument("--rz", type=float, choices=(0, 90, 180, -90), default=0, help="the turn it gets, degrees")
    le = sub.add_parser("learn")
    le.add_argument("loads", type=load_on, nargs="+", metavar="LOAD=SHUTTLES")
    i = sub.add_parser("identify")
    i.add_argument("--holder", help="the holder each should have")
    for c in (n, i, br):
        c.add_argument("--shuttles", type=int, nargs="+", required=True)
    for c in (le, i):
        c.add_argument("--duration", type=float, default=WEIGH_S, help="seconds to weigh over")
    for c in (n, le, i):
        c.add_argument("--height", type=float, default=1.0, help="mm, while it weighs")
        c.add_argument("--anywhere", action="store_true", help="weigh where it stands, however it is turned")
    for c, count in ((n, 10), (le, 5), (i, 5)):
        c.add_argument("-n", "--count", type=int, default=count, help="readings of each shuttle")
    return p


def main(argv=None, driver=None):
    """Run a command; a driver given (a test's) stands for the table."""
    args = parser().parse_args(argv)
    if getattr(args, "count", 1) < 1:
        sys.exit("weigh at least once")
    if args.command == "table":
        return table(Weights.load(args.file, args.reference))
    if args.command == "look":
        return 0 if look_or_exit(args.ip) else 1
    weights = Weights.load(args.file, args.reference)
    if args.command == "identify" and (never := [x for x in args.shuttles if weights.zero(x) is None]):
        sys.exit(f"shuttles {never} were never weighed {args.reference}: learn that first")
    if driver is None:
        if not look_or_exit(args.ip) and not args.levitate:
            sys.exit("not every shuttle floats at rest: nothing done (--levitate lifts them)")
        from planar.pmc_driver import PmcDriver
        driver = PmcDriver(args.ip, **TURN)
    try:
        driver.connect()
        if args.command == "bring":
            return bring(driver, args)
        if args.command == "noise":
            return noise(driver, args)
        return learn(driver, args, weights) if args.command == "learn" else identify(driver, args, weights)
    except DriverError as e:
        sys.exit(f"stopped: {e}")
    finally:
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
