"""Name what a shuttle carries by its weight: loads learned on the table, and which of them a weighing can be.

A load is ``holder`` or ``holder+product``; BARE is the shuttle as every shuttle is, without a holder. The PMC's
weight of one bare shuttle need not be another's, so every weighing counts from its own shuttle's bare one.
A weighing is never forced to the nearest load: it can be several (their weights are too close for the spread the
weighings had) or none.
"""

import json
import math
import statistics
from dataclasses import asdict, dataclass
from pathlib import Path

BARE = "bare"
SPREADS = 3.0      # how many standard deviations from a load's weight a weighing may still be that load
LEAST_G = 0.2      # the smallest tolerance (g): a few equal readings do not prove a scale without error


@dataclass
class Weighing:
    """The readings of one shuttle with one load, taken in a row; grams is their mean, spread their standard
    deviation. Its place (mm, degrees) and height (mm) are kept: the weight may depend on them."""
    load: str
    shuttle: int
    grams: float
    spread: float
    readings: int
    seconds: float | None
    at: str
    x: float = 0.0
    y: float = 0.0
    rz: float = 0.0
    z: float = 0.0


@dataclass
class Answer:
    """What a weighing can be. loads: the ones within the tolerance, nearest first; holder: the one they share, or
    None; grams: over the bare shuttle."""
    grams: float
    tolerance: float
    loads: list[str]
    holder: str | None

    def fits(self, holder):
        """True or False where the weight tells whether this is the holder; None where it does not."""
        if self.holder is not None:
            return self.holder == holder
        return None if not self.loads or holder in map(holder_of, self.loads) else False


def holder_of(load):
    """The holder of a load: what stands before its plus."""
    return load.partition("+")[0]


def summary(readings):
    """Mean and standard deviation of readings in grams (0 for a single one)."""
    return statistics.fmean(readings), statistics.stdev(readings) if len(readings) > 1 else 0.0


class Weights:
    """The weighings learned, and what they say about another one."""

    def __init__(self, weighings=()):
        """Start from these weighings."""
        self.weighings = list(weighings)

    @classmethod
    def load(cls, path):
        """The weighings kept in a file; none if there is no file yet."""
        path = Path(path)
        return cls(Weighing(**w) for w in json.loads(path.read_text(encoding="utf-8"))) if path.exists() else cls()

    def save(self, path):
        """Keep the weighings in a file, one per line."""
        lines = ",\n".join(json.dumps(asdict(w)) for w in self.weighings)
        Path(path).write_text(f"[\n{lines}\n]\n", encoding="utf-8")

    def bare(self, shuttle):
        """The shuttle's weight without a holder (g), or None if it was never weighed so."""
        found = [w.grams for w in self.weighings if w.shuttle == shuttle and w.load == BARE]
        return statistics.fmean(found) if found else None

    def over_bare(self):
        """{load: its weighings, in grams over their own shuttle's bare weight}; shuttles without one left out."""
        found = {}
        for w in self.weighings:
            bare = self.bare(w.shuttle)
            if bare is not None:
                found.setdefault(w.load, []).append(w.grams - bare)
        return found

    def means(self):
        """{load: grams over the bare shuttle}, lightest first."""
        return dict(sorted(((k, statistics.fmean(v)) for k, v in self.over_bare().items()), key=lambda i: i[1]))

    def tolerance(self):
        """How far (g) a weighing may be from a load's weight: SPREADS times the larger of how much the weighings of
        one load differed and how much the readings within a weighing did."""
        groups = {}
        for w in self.weighings:         # a bare shuttle's weighings are about its own mean: each shuttle a group
            if (bare := self.bare(w.shuttle)) is not None:
                groups.setdefault((w.load, w.shuttle if w.load == BARE else 0), []).append(w.grams - bare)
        free = sum(len(g) - 1 for g in groups.values())
        between = math.sqrt(sum((v - statistics.fmean(g)) ** 2 for g in groups.values() for v in g) / free) if free else 0.0
        repeated = [w for w in self.weighings if w.readings > 1]
        within = math.sqrt(statistics.fmean(w.spread ** 2 / w.readings for w in repeated)) if repeated else 0.0
        return max(LEAST_G, SPREADS * max(between, within))

    def repeated(self):
        """Whether any load was weighed more than once on a shuttle or on several: else the tolerance only knows the
        readings' own noise, not what changes from one weighing to the next."""
        seen = [(w.load, w.shuttle if w.load == BARE else 0) for w in self.weighings]
        return len(set(seen)) < len(seen)

    def identify(self, shuttle, grams):
        """The Answer for a weighing of this shuttle; ValueError if its bare weight was never learned."""
        bare = self.bare(shuttle)
        if bare is None:
            raise ValueError(f"shuttle {shuttle} was never weighed {BARE}: learn that first")
        over, tolerance = grams - bare, self.tolerance()
        near = sorted((abs(over - g), load) for load, g in self.means().items() if abs(over - g) <= tolerance)
        loads = [load for _, load in near]
        holders = {holder_of(load) for load in loads}
        return Answer(over, tolerance, loads, holders.pop() if len(holders) == 1 else None)

    def confused(self):
        """The pairs of loads that one weighing may both be: closer than twice the tolerance; (load, load, grams)."""
        loads, near = list(self.means().items()), 2 * self.tolerance()
        return [(a, b, gb - ga) for i, (a, ga) in enumerate(loads) for b, gb in loads[i + 1:] if gb - ga <= near]
