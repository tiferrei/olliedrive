"""Ollie v1.2 adapter. All toy API calls belong to the BLE worker."""

import struct
from contextlib import ExitStack, suppress
from time import monotonic
from typing import Any

from spherov2 import scanner
from spherov2.commands.core import IntervalOptions
from spherov2.commands.sphero import RawMotorModes, ReverseFlags, RollModes
from spherov2.controls import CommandExecuteError
from spherov2.toy.ollie import Ollie

from ..config import Config
from ..control import Motion, Telemetry, pivot_heading


class CheckedOllie(Ollie):
    """Narrow 0.12.1 compatibility hook: default waits are 10s and ignore MRSP."""

    response_timeout = 1.0

    def _wait_packet(self, key, timeout=10.0, check_error=False):
        return super()._wait_packet(key, min(timeout, self.response_timeout), check_error=True)


def scan(name: str | None = None) -> list[Any]:
    if name:
        return scanner.find_toys(toy_types=[CheckedOllie], toy_names=[name])
    return scanner.find_toys(toy_types=[CheckedOllie])


def discover(name: str | None) -> Any:
    toys = scan(name)
    if not toys:
        raise ConnectionError("No Ollie found. Wake it, check BLE access and close other apps.")
    if len(toys) != 1:
        raise ConnectionError("Multiple Ollies found. Select one with --robot NAME.")
    return toys[0]


def motor(value: float) -> tuple[RawMotorModes, int]:
    power = min(255, round(255 * abs(value)))
    if not power:
        return RawMotorModes.OFF, 0
    return (RawMotorModes.FORWARD if value > 0 else RawMotorModes.REVERSE), power


def write_motion(toy: Any, mode: str, cmd: Motion) -> None:
    if mode == "raw":
        if cmd.brake:
            toy.set_raw_motors(RawMotorModes.BRAKE, 0, RawMotorModes.BRAKE, 0)
        elif cmd.coast:
            left = RawMotorModes.BRAKE if cmd.drag < 0 else RawMotorModes.OFF
            right = RawMotorModes.BRAKE if cmd.drag > 0 else RawMotorModes.OFF
            toy.set_raw_motors(left, 0, right, 0)
        else:
            toy.set_raw_motors(*motor(cmd.left), *motor(cmd.right))
    else:
        heading = round(cmd.heading) % 360
        speed = round(cmd.roll_speed * 255)
        if cmd.coast:
            # Keep heading control with zero drive demand. STOP is reserved
            # for braking, settled rest and safety/transition barriers.
            reverse = ReverseFlags.ON if cmd.coast < 0 else ReverseFlags.OFF
            toy.roll(0, heading, RollModes.GO, reverse)
        elif speed < 0:
            # Avoid roll_start's extra 180°: only pivots offset the heading,
            # and their target already accounts for the stick direction.
            toy.roll(-speed, heading, RollModes.GO, ReverseFlags.ON)
        elif speed > 0:
            toy.drive_control.roll_start(heading, speed)
        else:
            toy.drive_control.roll_stop(heading)


class Robot:
    def __init__(self, toy: Any, config: Config, action: str):
        self.toy = toy
        self.config = config
        self.action = action
        self.telemetry = Telemetry()
        self.streaming = False
        self.driving = False
        self.last_heading = 0.0

    def _sample(self, data: dict[str, dict[str, float]]) -> None:
        # spherov2 calls listeners on background threads. Publish immutable snapshots.
        yaw = data.get("attitude", {}).get("yaw")
        velocity = data.get("velocity")
        xy = (velocity["x"], velocity["y"]) if velocity else None
        if yaw is None or not -180 <= yaw <= 180:
            return
        previous = self.telemetry
        zero = yaw if previous.yaw is None else previous.yaw_zero
        self.telemetry = Telemetry(monotonic(), yaw, xy, zero)

    def start(self) -> str:
        toy, cfg = self.toy, self.config.robot
        toy.wake()
        details = []
        with suppress(CommandExecuteError, ValueError, IndexError, struct.error):
            v = toy.get_versions()
            details.append(f"FW {v.main_app_version_major}.{v.main_app_version_minor}")
        with suppress(CommandExecuteError, ValueError, IndexError, struct.error):
            p = toy.get_power_state()
            details.append(f"{p.voltage:.2f} V {p.state.name}")
        enabled = None
        with suppress(CommandExecuteError):
            enabled = toy.get_persistent_options().enable_motion_timeout
        flag = {True: "on", False: "off", None: "unknown"}[enabled]
        details.append(f"timeout flag: {flag}")
        if self.action == "drive":
            try:
                toy.set_motion_timeout(cfg.motion_timeout_ms)
                details.append(f"timeout requested {cfg.motion_timeout_ms} ms (unverified)")
            except CommandExecuteError:
                details.append("timeout rejected")
            self.driving = True
            if cfg.mode == "raw":
                toy.set_stabilization(False)
                write_motion(toy, "raw", Motion())
            else:
                # Establish the chassis' current direction as the roll origin
                # without ever asking the motion controller to turn to zero.
                try:
                    toy.set_stabilization(False)
                    toy.set_heading(0)
                finally:
                    toy.set_stabilization(True)
                toy.drive_control.roll_stop(0)
        if self.action == "monitor" or (self.driving and cfg.mode == "stabilized"):
            sensors = toy.sensor_control
            sensors.add_sensor_data_listener(self._sample)
            self.streaming = True
            sensors.set_interval(50)
            if cfg.velocity:
                try:
                    sensors.enable("attitude", "velocity")
                except CommandExecuteError:
                    sensors.disable("velocity")
                    details.append("velocity unavailable")
            else:
                sensors.enable("attitude")
        toy.response_timeout = self.config.timing.watchdog_ms / 1000
        return " • ".join(details)

    def send(self, motion: Motion) -> None:
        if not self.driving:
            raise RuntimeError("motion forbidden during diagnostics")
        sample = self.telemetry
        if (
            motion.active
            and self.streaming
            and not sample.fresh(monotonic(), self.config.timing.telemetry_ms / 1000)
        ):
            raise TimeoutError("stale telemetry at transmit")
        if self.streaming and sample.yaw is not None:
            facing = sample.facing(self.config.robot.yaw_sign)
            if motion.pivot:
                # Rebase at transmit time in case a newer yaw arrived over BLE.
                motion = Motion(heading=pivot_heading(facing, motion.pivot), pivot=motion.pivot)
            elif not motion.active:
                motion = Motion(heading=facing)
        self.last_heading = motion.heading
        write_motion(self.toy, self.config.robot.mode, motion)

    def ping(self) -> None:
        # Unlike the other v1 commands, Core.ping in 0.12.1 only builds a packet.
        self.toy._execute(self.toy.ping())

    def _sleep(self) -> None:
        # Normal sleep, no timed wake or startup macro. Deep sleep requires a charger.
        try:
            self.toy.sleep(IntervalOptions.NONE, 0, 0)
        except TimeoutError as exc:
            raise TimeoutError("Ollie did not acknowledge sleep before disconnect") from exc
        except CommandExecuteError as exc:
            raise ConnectionError(f"Ollie rejected sleep: {exc}") from exc

    def close(self) -> None:
        # Execute cleanup in reverse order even if the stop or teardown fails.
        # Sleep must be the last command because it can drop the BLE link.
        with ExitStack() as cleanup:
            if self.driving:
                cleanup.callback(self._sleep)
                if self.config.robot.mode == "raw":
                    cleanup.callback(self.toy.set_stabilization, True)
            if self.streaming:
                cleanup.callback(self.toy.sensor_control.disable_all)
            if self.driving:
                self.send(Motion(heading=self.last_heading))
