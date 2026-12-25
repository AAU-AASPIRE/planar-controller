"""The shuttles' motion over MQTT, as fast as the PMC is read (the coordinator: 50 times a second), for whoever draws it
or learns from it: a digital shadow, or a fit of the simulation's speeds.

On ``<table's topic>/motion``, not retained, while anything moves, in batches of ``every`` seconds:

    {"at": 1798200290.199, "ms": [0, 20, 40, 61, 80], "of": {"1": [x, y, rz, x, y, rz, ...]}}

``at``: this computer's clock at the first sample; ``ms``: each sample's time after it; ``of``: for every shuttle that moved its
pose at each of them (mm, degrees about Z, not wrapped from sample to sample). A shuttle that is not named stands where it
was last. The sample before a move begins is in its first batch and the one it ends with in its last, so a move is whole. The
table's state, retained and at most ten times a second, stays the message of ``mqtt_publisher``: who only needs to know where
things are reads that one.

Nothing is read for this: it looks at the readings that the controller takes anyway.
"""

import json
import logging
import math
import threading
import time

log = logging.getLogger(__name__)
STILL = 0.05          # mm and degrees: less is no motion
APART_S = 0.004       # two readings closer than this are one


class MotionStream:
    """Publishes the readings of a driver (``follow``) through ``client`` (paho's, or any with ``publish``)."""

    def __init__(self, client, topic, every=0.1, clock=time.time):
        self.client, self.topic, self.every, self.clock = client, topic, every, clock
        self._lock = threading.Lock()                 # a driver may be read from two threads
        self._last = None                             # the last sample: (time, {xid: (x, y, rz)})
        self._batch = []
        self._seen = {}                               # each shuttle's pose when it last moved, and when any did
        self._moved_at = None
        self._told = {}                               # and its pose as last published
        self._failed = False

    def follow(self, driver):
        """Sees every reading of ``driver`` from now on; the driver, for chaining."""
        read = driver.read

        def seen():
            found = read()
            try:
                self.sample({xid: (r.x * 1000.0, r.y * 1000.0, math.degrees(r.rz)) for xid, r in found.items()})
                self._failed = False
            except Exception:                         # whoever watches never stops the table; said once
                if not self._failed:
                    log.exception("the shuttles' motion is not published")
                self._failed = True
            return found
        driver.read = seen
        return driver

    def sample(self, poses):
        """One reading of all shuttles, taken now: {xid: (x, y, rz)} in mm and degrees."""
        now = self.clock()
        with self._lock:
            last = self._last
            if last is not None and 0 <= now - last[0] < APART_S:
                return
            if last is not None:                      # 179 and then -179 degrees: 181
                poses = {xid: (x, y, rz + 360.0 * round((last[1][xid][2] - rz) / 360.0) if xid in last[1] else rz)
                         for xid, (x, y, rz) in poses.items()}
            self._last = (now, poses)
            changed = [xid for xid, pose in poses.items() if _apart(self._seen.setdefault(xid, pose), pose)]
            if changed:
                self._seen.update({xid: poses[xid] for xid in changed})
                if self._moved_at is None:
                    self._batch.append(last or self._last)      # where the move begins
                self._moved_at = now
            if self._moved_at is None:
                return
            self._batch.append(self._last)
            over = now - self._moved_at >= self.every           # it has stood for a while: the last one is where it ended
            if over:
                self._moved_at = None
            if over or now - self._batch[0][0] >= self.every:
                batch, self._batch = self._batch, []
                self._publish(batch)

    def _publish(self, batch):
        first = batch[0][0]
        of = {}
        for xid, end in sorted(batch[-1][1].items()):
            path = [poses.get(xid, end) for _, poses in batch]
            told = self._told.setdefault(xid, path[0])          # a step between two batches counts too
            if any(_apart(told, pose) for pose in path):
                of[str(xid)] = [round(value, 2) for pose in path for value in pose]
                self._told[xid] = end
        if of:
            told = {"at": round(first, 4), "ms": [round((t - first) * 1000.0, 1) for t, _ in batch], "of": of}
            self.client.publish(self.topic, json.dumps(told, separators=(",", ":")), qos=0, retain=False)


def _apart(a, b):
    return max(abs(p - q) for p, q in zip(a, b)) > STILL
