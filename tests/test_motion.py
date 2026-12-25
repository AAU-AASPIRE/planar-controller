"""The shuttles' motion as it is published: whole moves in batches, nothing while they stand."""

import json

import pytest

from planar.driver import Reading
from planar.motion import MotionStream


class Client:
    def __init__(self):
        self.sent = []

    def publish(self, topic, payload, qos=0, retain=False):
        assert (topic, qos, retain) == ("t/motion", 0, False)
        self.sent.append(json.loads(payload))


def played(positions, every=0.1, dt=0.02):
    """What is published of one shuttle that moves so (mm along x) and one that stands."""
    client, now = Client(), [1000.0]
    stream = MotionStream(client, "t/motion", every, clock=lambda: now[0])
    for x in positions:
        stream.sample({1: (x, 60.0, 0.0), 2: (300.0, 60.0, 90.0)})
        now[0] += dt
    return client.sent


def test_a_move_is_whole_and_the_one_that_stands_is_not_named():
    sent = played([60.0] * 5 + [60.0 + 10 * i for i in range(1, 13)] + [180.0] * 20)
    assert all(set(batch["of"]) == {"1"} and batch["ms"][-1] <= 120 for batch in sent)
    samples = [(batch["at"] + ms / 1000, x) for batch in sent for ms, x in zip(batch["ms"], batch["of"]["1"][::3])]
    assert samples[0] == (pytest.approx(1000.08), 60.0)                 # where it began
    assert [x for _, x in samples if x < 180.0] == [60.0 + 10 * i for i in range(12)] and samples[-1][1] == 180.0
    assert [t for t, _ in samples] == pytest.approx([1000.08 + 0.02 * i for i in range(len(samples))])
    assert len(sent) <= 4                                                # and then nothing more


@pytest.mark.parametrize("steps", range(1, 13))
def test_the_end_is_told_wherever_the_batches_fall(steps):
    sent = played([60.0] * 3 + [60.0 + 10 * i for i in range(1, steps + 1)] + [60.0 + 10 * steps] * 20)
    assert [batch for batch in sent if "1" in batch["of"]][-1]["of"]["1"][-3] == 60.0 + 10 * steps


def test_a_creep_is_followed():
    sent = played([60.0 + 0.02 * i for i in range(200)])                 # 1 mm/s
    assert sent[-1]["of"]["1"][-3] == pytest.approx(63.98, abs=0.2) and len(sent) <= 45


def test_nothing_while_nothing_moves():
    assert played([60.0] * 50) == []
    assert played([60.0, 60.02] * 25) == []                             # the PMC's noise


def test_a_turn_past_180_degrees_goes_on():
    client, now = Client(), [0.0]
    stream = MotionStream(client, "t/motion", clock=lambda: now[0])
    for rz in (170.0, 176.0, -178.0, -172.0, -172.0, -172.0, -172.0, -172.0, -172.0):
        stream.sample({1: (60.0, 60.0, rz)})
        now[0] += 0.02
    assert client.sent[0]["of"]["1"][2::3][:5] == [170.0, 176.0, 182.0, 188.0, 188.0]


def test_it_looks_at_the_readings_taken_anyway_and_never_stops_them():
    class Driver:
        x = 0.06

        def read(self):
            self.x += 0.01
            return {1: Reading(self.x, 0.06, 0.0, "moving")}

    class Broken:
        def publish(self, *args, **kwargs):
            raise RuntimeError("no broker")
    now = [0.0]
    client = Client()
    driver = MotionStream(client, "t/motion", clock=lambda: now.__setitem__(0, now[0] + 0.03) or now[0]).follow(Driver())
    for _ in range(12):
        assert driver.read()[1].state == "moving"
    assert client.sent[0]["of"]["1"][:6] == [70.0, 60.0, 0.0, 80.0, 60.0, 0.0]
    broken = MotionStream(Broken(), "t/motion", every=0.0).follow(Driver())
    assert all(broken.read() for _ in range(5))
