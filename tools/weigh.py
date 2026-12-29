"""Weigh what the shuttles carry with the table itself, learn the loads and name them again.

    python tools/weigh.py look                                  # where the shuttles are; takes no mastership
    python tools/weigh.py noise --shuttles 1 --seconds 0.5 1 2  # how alike readings are, and what each costs in time
    python tools/weigh.py learn bare=1,3,4                      # every shuttle without a holder: always first
    python tools/weigh.py learn syringe=1 cartridge=3 vial-18=4 # a holder on each
    python tools/weigh.py learn syringe+syringe=1               # and with a product in it
    python tools/weigh.py table                                 # what was learned, and what cannot be told apart
    python tools/weigh.py identify --shuttles 1 3 4 --holder syringe   # exit code 1 unless each surely has it

It moves no shuttle, but it takes the table's mastership: the planar controller must not run, and nothing may reach
over the table. Shuttles that lie on the table are refused, unless --levitate says they may be lifted. While one
shuttle weighs, nothing else is sent to the PMC. Weigh at the same place and height each time: whether the weight
depends on them is not known yet (weigh one load at several places to see).

A load learned by mistake is taken out of the file (--file), one line for each weighing.
"""

import argparse
import math
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from planar.driver import DriverError
from planar.weighing import BARE, Weighing, Weights, summary

PMC = "172.20.100.230"
FILE = Path(__file__).resolve().parents[1] / "config" / "weights.json"
MOVED_MM = 0.05       # more than this between before and after a weighing is said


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


def weigh(driver, xid, count, seconds):
    """Weigh a shuttle count times; (grams of each, seconds each took, its Reading). Says if it moved meanwhile."""
    before = driver.read().get(xid)
    if before is None or before.state != "idle" or before.landed:
        raise DriverError(f"shuttle {xid} does not float at rest: {before and before.detail}")
    grams, took = [], []
    for _ in range(count):
        start = time.monotonic()
        grams.append(driver.weigh(xid, seconds) * 1000)
        took.append(time.monotonic() - start)
    after = driver.read()[xid]
    moved = [(b - a) * 1e3 for a, b in ((before.x, after.x), (before.y, after.y), (before.z, after.z))]
    if any(abs(m) > MOVED_MM for m in moved):
        print(f"  shuttle {xid} moved while it weighed: X {moved[0]:+.2f} Y {moved[1]:+.2f} Z {moved[2]:+.2f} mm")
    return grams, took, before


def noise(driver, args):
    """Repeat weighings for each shuttle and time given: their spread, and how long one takes."""
    for xid in args.shuttles:
        for seconds in args.seconds or [None]:
            grams, took, _ = weigh(driver, xid, args.count, seconds)
            mean, spread = summary(grams)
            print(f"shuttle {xid}, {'the default time' if seconds is None else f'{seconds:g} s'}: {mean:.2f} g, "
                  f"standard deviation {spread:.2f}, from {min(grams):.2f} to {max(grams):.2f}, "
                  f"last less first {grams[-1] - grams[0]:+.2f}; one takes {sum(took) / len(took):.2f} s", flush=True)
    return 0


def learn(driver, args, weights):
    """Weigh each load on its shuttles and keep it in the file at once."""
    for load, shuttles in args.loads:
        for xid in shuttles:
            grams, _, at = weigh(driver, xid, args.count, args.duration)
            mean, spread = summary(grams)
            weights.weighings.append(Weighing(
                load, xid, round(mean, 3), round(spread, 3), len(grams), args.duration,
                datetime.now().isoformat(timespec="seconds"), round(at.x * 1e3, 2), round(at.y * 1e3, 2),
                round(math.degrees(at.rz), 2), round(at.z * 1e3, 3)))
            weights.save(args.file)
            bare = weights.bare(xid)
            over = f", {mean - bare:+.2f} g over bare" if bare is not None and load != BARE else ""
            print(f"shuttle {xid} {load}: {mean:.2f} g (standard deviation {spread:.2f}){over}", flush=True)
            if bare is None:
                print(f"  shuttle {xid} was never weighed {BARE}: this counts only once it was")
    return 0


def table(weights):
    """Print the loads learned and the pairs that one weighing cannot tell apart."""
    means = weights.means()
    if not means:
        print(f"nothing learned yet, or no shuttle weighed {BARE}")
        return 1
    found = weights.over_bare()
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
        grams, _, _ = weigh(driver, xid, args.count, args.duration)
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
        print(f"shuttle {xid}: {answer.grams:.2f} g over bare (within {answer.tolerance:.2f}), {what}{verdict}", flush=True)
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
    p.add_argument("--levitate", action="store_true", help="lift shuttles that lie on the table")
    sub = p.add_subparsers(dest="command", required=True)
    sub.add_parser("look")
    sub.add_parser("table")
    n = sub.add_parser("noise")
    n.add_argument("--seconds", type=float, nargs="+", help="times to weigh over; without: the PMC's own")
    le = sub.add_parser("learn")
    le.add_argument("loads", type=load_on, nargs="+", metavar="LOAD=SHUTTLES")
    i = sub.add_parser("identify")
    i.add_argument("--holder", help="the holder each should have")
    for c in (n, i):
        c.add_argument("--shuttles", type=int, nargs="+", required=True)
    for c in (le, i):
        c.add_argument("--duration", type=float, help="seconds to weigh over; without: the PMC's own")
    for c, count in ((n, 10), (le, 5), (i, 5)):
        c.add_argument("-n", "--count", type=int, default=count, help="readings of each shuttle")
    return p


def main(argv=None, driver=None):
    """Run a command; a driver given (a test's) stands for the table."""
    args = parser().parse_args(argv)
    if getattr(args, "count", 1) < 1:
        sys.exit("weigh at least once")
    if args.command == "table":
        return table(Weights.load(args.file))
    if args.command == "look":
        return 0 if look_or_exit(args.ip) else 1
    weights = Weights.load(args.file)
    if args.command == "identify" and (never := [x for x in args.shuttles if weights.bare(x) is None]):
        sys.exit(f"shuttles {never} were never weighed {BARE}: learn that first")
    if driver is None:
        if not look_or_exit(args.ip) and not args.levitate:
            sys.exit("not every shuttle floats at rest: nothing done (--levitate lifts them)")
        from planar.pmc_driver import PmcDriver
        driver = PmcDriver(args.ip)
    try:
        driver.connect()
        if args.command == "noise":
            return noise(driver, args)
        return learn(driver, args, weights) if args.command == "learn" else identify(driver, args, weights)
    except DriverError as e:
        sys.exit(f"stopped: {e}")
    finally:
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
