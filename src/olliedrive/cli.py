import argparse
import platform
import signal
import sys
from contextlib import ExitStack
from importlib.metadata import version
from pathlib import Path
from threading import Event
from time import monotonic

from . import controller
from .config import Config, load
from .control import Motion
from .dashboard import Dashboard, snapshot
from .robot.base import Link, Scheduler
from .robot.simulated import Simulated
from .safety import Session, State


def parser() -> argparse.ArgumentParser:
    cli = argparse.ArgumentParser(
        prog="olliedrive",
        description="OllieDrive: Drive a Sphero Ollie with a DualShock 4 controller over Bluetooth.",
    )
    sub = cli.add_subparsers(dest="action", required=True)
    for name, help_text in (
        ("controllers", "list SDL mappings and device indices"),
        ("scan", "scan BLE for nearby Ollies"),
        ("doctor", "check local dependencies, controllers and BLE discovery"),
        ("info", "connect and read firmware and battery"),
        ("monitor", "view sensor telemetry without driving"),
        ("drive", "connect disarmed; Cross to arm, Circle to stop"),
    ):
        cmd = sub.add_parser(name, help=help_text)
        if name in ("info", "monitor", "drive"):
            cmd.add_argument("--robot", metavar="NAME")
            cmd.add_argument("--config", type=Path, metavar="FILE")
        if name in ("monitor", "drive"):
            cmd.add_argument("--no-dashboard", action="store_true", help="periodic plain output")
        if name == "drive":
            cmd.add_argument("--controller", type=int, metavar="ID")
            cmd.add_argument("--mode", choices=("stabilized", "raw"))
            cmd.add_argument(
                "--dry-run", action="store_true", help="use only the simulator, no BLE"
            )
            for key in (
                "max-forward-speed",
                "max-reverse-speed",
                "max-turn-rate",
                "max-heading-error",
                "forward-acceleration",
                "reverse-acceleration",
                "deceleration",
                "steering-deadzone",
                "forward-deadzone",
                "reverse-deadzone",
            ):
                cmd.add_argument("--" + key, type=float)
    return cli


def diagnostics(action: str) -> int:
    if action == "doctor":
        print(f"Python {platform.python_version()} • {platform.platform()}")
        print("OllieDrive", version("olliedrive"))
        for package in ("pygame-ce", "spherov2", "bleak", "rich"):
            print(package, version(package))
        print("SDL", ".".join(map(str, controller.pg.get_sdl_version())))
    failed = False
    if action != "scan":
        try:
            controller.initialize()
            print("\n".join(controller.devices()) or "No controllers detected")
        except Exception as exc:
            print(f"Controller discovery failed: {exc}")
            failed = True
    if action != "controllers":
        try:
            from .robot.sphero import scan

            toys = scan()
            print("BLE scan successful")
            print("\n".join(map(str, toys)) or "No Ollie detected")
        except Exception as exc:
            print(f"BLE unavailable: {type(exc).__name__}: {exc}")
            failed = True
    return int(failed)


def connect(args: argparse.Namespace, config: Config) -> Link:
    if getattr(args, "dry_run", False):
        return Simulated(config)
    from .robot.worker import Physical

    return Physical(config, args.robot, args.action)


def run_loop(
    session: Session,
    link: Link,
    gamepad: controller.Gamepad | None,
    dashboard: Dashboard,
    done: Event,
) -> None:
    schedule = Scheduler(session.config, link)
    period = 1 / session.config.timing.control_hz
    session.disarm(State.DISARMED)
    deadline = sample_time = monotonic()
    ticks = hz = 0
    try:
        while not done.is_set():
            pad = gamepad.poll() if gamepad else None
            now = monotonic()
            schedule.update(now)
            if gamepad is not None:
                command = session.tick(now, pad, schedule.telemetry, stopping=schedule.stopping)
                if (pad and pad.quit) or done.is_set():
                    break
            else:
                command = Motion()
                fresh = schedule.telemetry.fresh(now, session.config.timing.telemetry_ms / 1000)
                session.warning = "" if fresh else "waiting for fresh telemetry"
            schedule.send(now, command)
            ticks += 1
            if now - sample_time >= 1:
                hz, sample_time, ticks = ticks / (now - sample_time), now, 0
            dashboard.text = snapshot(
                session,
                schedule,
                gamepad.name if gamepad else "",
                pad,
                command,
                hz,
                gamepad is None,
            )
            deadline = max(deadline + period, monotonic())
            done.wait(max(0.0, deadline - monotonic()))
    except BaseException:
        session.disarm(State.FAULT, "control or communication failure")
        raise
    finally:
        if session.state != State.FAULT:
            session.disarm(State.DISCONNECTED)


def run(args: argparse.Namespace, done: Event) -> int:
    if args.action in ("doctor", "scan", "controllers"):
        return diagnostics(args.action)
    config = load(
        args.config,
        **{
            key: value
            for key, value in vars(args).items()
            if key not in {"action", "config", "robot", "controller", "no_dashboard", "dry_run"}
        },
    )
    session = Session(config)
    gamepad = None
    if args.action == "drive":
        if args.controller is not None and args.controller < 0:
            raise ValueError("--controller ID must be nonnegative")
        controller.initialize()
        gamepad = controller.Gamepad(config, args.controller)
    session.state = State.CONNECTING
    status = "DRY RUN • no Bluetooth" if getattr(args, "dry_run", False) else "Connecting to Ollie…"
    print(f"OllieDrive • {status}", flush=True)
    try:
        with ExitStack() as stack:
            dashboard = None
            if args.action != "info":
                dashboard = Dashboard(args.no_dashboard)
                stack.callback(dashboard.close)
            link = connect(args, config)
            stack.callback(link.close)
            if dashboard is None:
                print(link.name, link.details)
            else:
                run_loop(session, link, gamepad, dashboard, done)
    finally:
        if gamepad:
            gamepad.close()
    return 0


def main() -> int:
    args = parser().parse_args()
    done = Event()
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    signal.signal(signal.SIGINT, lambda *_: done.set())
    try:
        return run(args, done)
    except Exception as exc:
        print(f"olliedrive: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
    finally:
        controller.pg.quit()
