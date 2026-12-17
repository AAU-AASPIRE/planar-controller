"""The table's live state over MQTT: what is published, when, and the broker's address."""

import json

import pytest

from planar.layout import Layout
from planar.modules import PlanarController
from planar.mqtt_publisher import MqttPublisher, broker, state_of
from planar.sim_driver import SimDriver
from planar.statemachines import SkillState
from test_modules import STRIP, c
from test_modules import Cell as StripCell

SIM = Layout(cols=4, rows=3, holes=frozenset({(2, 1)}))  # the simulator's table, a flyway missing


class Cell(StripCell):
    """test_modules' cell, on the table given."""

    def __init__(self, xbots, layout=STRIP):
        self.t = 0.0
        self.sim = SimDriver(layout, {xid: (x / 1000, y / 1000, 0.0) for xid, (x, y) in xbots.items()})
        self.ctl = PlanarController(self.sim, sorted(xbots), clock=lambda: self.t, plan_timeout=0.3)
        self.table = self.ctl.table
        self.s = self.ctl.shuttles

    def skill(self, xid):
        return self.s[xid].skills["MoveToPosition"]


class Client:
    """Keeps what is published."""

    def __init__(self):
        self.sent = []

    def publish(self, topic, payload, qos=0, retain=False):
        self.sent.append((topic, json.loads(payload), retain))


def test_the_table_and_its_shuttles_poses_in_mm_and_degrees():
    cell = Cell({1: (60, 60), 2: (300, 180)})
    cell.up()
    with cell.ctl.lock:
        state = state_of(cell.ctl)
    assert state["table"] == {"name": "PlanarTable", "state": "Execute"}
    assert [(s["id"], s["name"], s["state"], s["x"], s["y"], s["rz"]) for s in state["shuttles"]] == [
        (1, "PlanarShuttle1", "Execute", 60.0, 60.0, 0.0), (2, "PlanarShuttle2", "Execute", 300.0, 180.0, 0.0)]


def test_published_retained_when_it_changes_and_on_the_heartbeat():
    cell = Cell({1: (60, 60)})
    cell.up()
    now = [0.0]
    client = Client()
    publisher = MqttPublisher(cell.ctl, client, "aaspire/test/table", heartbeat=5.0, clock=lambda: now[0])
    assert publisher.tick()
    assert client.sent[0] == ("aaspire/test/table/layout", {"columns": 4, "rows": 1, "flyway": 240.0, "holes": []}, True)
    topic, message, retain = client.sent[-1]
    assert (topic, retain) == ("aaspire/test/table", True)
    assert message["shuttles"][0]["x"] == 60.0 and "at" in message
    now[0] = 1.0
    assert not publisher.tick()                      # nothing changed
    assert cell.s[1].occupation.occupy("A")[0]
    assert cell.move(1, "A", *c(1, 0))[0]
    assert cell.run(10, lambda: cell.skill(1).state == SkillState.SUCCEEDED)
    assert publisher.tick()                          # it moved
    assert client.sent[-1][1]["shuttles"][0]["x"] == pytest.approx(180.0, abs=1.0)
    now[0] = 7.0
    assert publisher.tick()                          # the heartbeat, though nothing changed
    assert len(client.sent) == 4                     # the layout once, the state three times


def test_the_brokers_address():
    assert broker("mqtt://172.20.100.172:1883") == ("172.20.100.172", 1883)
    assert broker("mosquitto") == ("mosquitto", 1883)
    with pytest.raises(ValueError):
        broker("http://example.org")


def test_the_layout_with_its_holes_once_until_it_changes():
    cell = Cell({1: (60, 60)}, layout=SIM)
    client = Client()
    publisher = MqttPublisher(cell.ctl, client, "t", clock=lambda: 0.0)
    publisher.tick()
    assert [topic for topic, _, _ in client.sent] == ["t"]   # the PMC not read yet: the state, no layout
    cell.up()
    publisher.tick()
    publisher.tick()
    layouts = [m for topic, m, _ in client.sent if topic == "t/layout"]
    assert layouts == [{"columns": 4, "rows": 3, "flyway": 240.0, "holes": [[2, 1]]}]
