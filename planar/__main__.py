"""
Run the planar table controller: python -m planar

Environment (each also an option, see --help):
  PMC_IP          the PMC's address (empty: auto search)
  OPCUA_ENDPOINT  where the OPC UA server listens (opc.tcp://0.0.0.0:4840/)
  SHUTTLES        the xbot ids to offer as shuttles, e.g. "1,2,3" (empty: the ids the PMC knows)
  AUTOSTART       1 to Reset and Start the table (and, without CASCADE, each shuttle) when the
                  controller starts
  CASCADE         0 to keep the table's Reset, Start and Clear from reaching the shuttles (each is
                  then commanded on its own, as the line plans it, D64); 1 (the default) to pass them on
  ANSWER_WHEN_DONE  1 to answer a skill's Start when its run has ended (a generated module's
                  synchronous call, as the DMP calls it); otherwise at once
  DISPLACE_HELD   1 to let the planner push occupied shuttles that are not moving
  BLOCKED_TIMEOUT_S  seconds a move may wait without getting closer before it fails with
                  Blocked (20); 0 (the default): it waits until the way is free or it is stopped
  XBOT_SPEED      m/s (0.5), XBOT_ACCEL m/s^2 (2.0)
"""

import argparse
import asyncio
import logging
import os

from .coordinator import DriverError
from .modules import PlanarController
from . import mqtt_publisher
from .opcua_server import OpcUaServer
from .pmc_driver import PmcDriver
from .statemachines import ModuleState

log = logging.getLogger("planar")


def _flag(name):
    return os.environ.get(name, "").strip().lower() in ("1", "true", "yes", "on")


def parse_args():
    p = argparse.ArgumentParser(prog="python -m planar", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--pmc-ip", default=os.environ.get("PMC_IP") or None)
    p.add_argument("--endpoint", default=os.environ.get("OPCUA_ENDPOINT", "opc.tcp://0.0.0.0:4840/"))
    p.add_argument("--shuttles", default=os.environ.get("SHUTTLES", ""))
    p.add_argument("--autostart", action="store_true", default=_flag("AUTOSTART"))
    p.add_argument("--no-cascade", dest="cascade", action="store_false",
                   default=os.environ.get("CASCADE", "1").strip().lower() not in ("0", "false", "no", "off"))
    p.add_argument("--answer-when-done", action="store_true", default=_flag("ANSWER_WHEN_DONE"))
    p.add_argument("--displace-held", action="store_true", default=_flag("DISPLACE_HELD"))
    p.add_argument("--blocked-timeout", type=float, default=float(os.environ.get("BLOCKED_TIMEOUT_S", 0) or 0))
    p.add_argument("--speed", type=float, default=float(os.environ.get("XBOT_SPEED", 0.5)))
    p.add_argument("--accel", type=float, default=float(os.environ.get("XBOT_ACCEL", 2.0)))
    p.add_argument("--mqtt", metavar="mqtt://HOST[:PORT]", default=os.environ.get("MQTT_URL") or None,
                   help="publish the table's live state (poses, states) to this MQTT broker, for dashboards")
    p.add_argument("--mqtt-topic", default=os.environ.get("MQTT_TOPIC", "aaspire/lab/table"))
    p.add_argument("--mqtt-period", type=float, default=float(os.environ.get("MQTT_PERIOD", 0.1)))
    p.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"))
    return p.parse_args()


async def detect(driver):
    """The xbot ids the PMC knows; waits for the PMC rather than giving up."""
    while True:
        try:
            shuttles = sorted(await asyncio.to_thread(driver.detect))
        except DriverError as e:
            log.warning("waiting for the PMC to list its xbots (or set SHUTTLES): %s", e)
            await asyncio.sleep(5)
            continue
        log.info("xbots on the PMC: %s", shuttles)
        return shuttles


async def autostart(ctl, retry_s=10.0):
    """Reset and Start the table; while the PMC is not there yet (it may still be starting up),
    try again every retry_s. It gives up only when someone else has commanded the table. Without
    cascade, each shuttle after it."""
    await _bring_up(ctl, ctl.table, retry_s)
    if not ctl.table.cascade:
        for shuttle in ctl.shuttles.values():
            await _bring_up(ctl, shuttle, retry_s)


async def _bring_up(ctl, module, retry_s):
    """Reset and Start ``module``, as autostart does the table."""
    while True:
        with ctl.lock:
            if module.state != ModuleState.STOPPED:
                return
            module.command("Reset", "")
        while True:
            await asyncio.sleep(0.2)
            with ctl.lock:
                state, error = module.state, module.error
                if state == ModuleState.IDLE:
                    module.command("Start", "")
                    return
                if state != ModuleState.RESETTING:
                    break
        log.warning("autostart: %s did not reset (%s, %s); trying again in %.0f s",
                    module.name, state.name, error.name, retry_s)
        await asyncio.sleep(retry_s)


async def main():
    args = parse_args()
    logging.basicConfig(level=args.log_level, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    logging.getLogger("asyncua").setLevel(logging.WARNING)  # it logs every request at INFO
    driver = PmcDriver(args.pmc_ip, speed=args.speed, accel=args.accel)
    if args.shuttles.strip():
        shuttles = [int(x) for x in args.shuttles.replace(" ", "").split(",") if x]
    else:
        shuttles = await detect(driver)
    ctl = PlanarController(driver, shuttles, displace_held=args.displace_held, cascade=args.cascade,
                           patience_s=args.blocked_timeout or None)
    server = OpcUaServer(ctl, args.endpoint, answer_when_done=args.answer_when_done)
    await server.init()
    ctl.start()
    try:
        tasks = [asyncio.create_task(server.run())]
        if args.mqtt:
            client = mqtt_publisher.connect(args.mqtt)
            tasks.append(asyncio.create_task(
                mqtt_publisher.MqttPublisher(ctl, client, args.mqtt_topic, args.mqtt_period).run()))
        if args.autostart:
            tasks.append(asyncio.create_task(autostart(ctl)))
        await asyncio.gather(*tasks)
    finally:
        ctl.shutdown()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
