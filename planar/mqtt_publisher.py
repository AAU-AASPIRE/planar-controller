"""Publish the table's live state over MQTT, for dashboards (the production web UI's live view).

One JSON message, retained, on ``<topic>`` (default ``aaspire/lab/table``): the table's PackML state and,
for every shuttle, its pose (mm, degrees about Z, counter-clockwise), its module's PackML state and unit mode, the
xbot's state. Sent when anything in it changed, at most every ``period`` seconds, and at least every
``heartbeat`` seconds, so a new subscriber has the latest at once and a silent table is told from a stopped
publisher. Read-only: nothing is commanded over MQTT; the OPC UA server stays the controller's interface.

The table's layout as the PMC reports it goes on ``<topic>/layout``, retained, when it is first known and
whenever it changes (a Reset reads it again): its columns and rows of flyway positions, the flyway's side
in mm, and the positions that hold no flyway (holes), as [column, row] from the base corner.
"""

import asyncio
import json
import logging
import math
import time
from urllib.parse import urlparse

log = logging.getLogger(__name__)


def state_of(ctl) -> dict:
    """The table and its shuttles as published; call with ``ctl.lock`` held."""
    shuttles = []
    for xid, module in sorted(ctl.shuttles.items()):
        snap = ctl.coordinator.snapshot(xid)
        entry = {"id": xid, "name": module.name, "state": module.state.name.title(), "mode": module.mode.name.title()}
        if snap is not None:  # the PMC not read yet (before the first Reset): no pose
            pose, xbot, detail = snap
            entry |= {"x": round(pose.x * 1000.0, 1), "y": round(pose.y * 1000.0, 1),
                      "rz": round(math.degrees(pose.rz), 1), "xbot": detail or xbot}
        shuttles.append(entry)
    return {"table": {"name": ctl.table.name, "state": ctl.table.state.name.title()}, "shuttles": shuttles}


def layout_of(ctl) -> dict | None:
    """The table's layout as published; None before the PMC was read (the first Reset). With ``ctl.lock``."""
    layout = ctl.coordinator.layout
    if layout is None:
        return None
    return {"columns": layout.cols, "rows": layout.rows, "flyway": round(layout.flyway_size * 1000.0, 3),
            "holes": sorted([c, r] for c, r in layout.holes)}


def broker(url: str) -> tuple[str, int]:
    """``mqtt://host[:port]`` (or ``host[:port]``) as (host, port); 1883 by default."""
    parsed = urlparse(url if "://" in url else f"mqtt://{url}")
    if parsed.scheme not in ("mqtt", "tcp") or not parsed.hostname:
        raise ValueError(f"MQTT_URL {url!r}: give mqtt://host[:port]")
    return parsed.hostname, parsed.port or 1883


class MqttPublisher:
    """Publishes ``state_of(ctl)`` on ``topic`` through ``client`` (paho's, or any with ``publish``)."""

    def __init__(self, ctl, client, topic="aaspire/lab/table", period=0.1, heartbeat=5.0, clock=time.monotonic):
        self.ctl = ctl
        self.client = client
        self.topic = topic
        self.period = period
        self.heartbeat = heartbeat
        self.clock = clock
        self._last = None
        self._sent = -math.inf
        self._layout = None

    def _read(self) -> tuple[dict, dict | None]:
        with self.ctl.lock:
            return state_of(self.ctl), layout_of(self.ctl)

    def tick(self) -> bool:
        """Publish if the state changed or the heartbeat is due (and the layout when it changed); whether
        the state was published."""
        state, layout = self._read()
        if layout is not None and layout != self._layout:
            self._layout = layout
            self.client.publish(f"{self.topic}/layout", json.dumps(layout, separators=(",", ":")), qos=1, retain=True)
        now = self.clock()
        if state == self._last and now - self._sent < self.heartbeat:
            return False
        self._last, self._sent = state, now
        self.client.publish(self.topic, json.dumps({"at": time.time(), **state}, separators=(",", ":")),
                            qos=0, retain=True)
        return True

    async def run(self):
        """Publish until cancelled."""
        log.info("MQTT: the table's state on %s every %.2f s at most", self.topic, self.period)
        while True:
            await asyncio.to_thread(self.tick)
            await asyncio.sleep(self.period)


def connect(url: str, client_id: str = "planar-controller"):
    """A paho client connected to the broker at ``url``, its network loop on a thread of its own; it
    reconnects by itself, and messages published while it is away are dropped (the next tick resends)."""
    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        raise SystemExit("MQTT_URL is set but paho-mqtt is not installed (pip install 'paho-mqtt>=2')") from None
    host, port = broker(url)
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    client.reconnect_delay_set(1, 30)
    client.connect_async(host, port, keepalive=30)
    client.loop_start()
    return client
