"""Deterministic control laws, independent of BLE, SDL and wall time."""

import math
from dataclasses import dataclass

from .config import Config


@dataclass(frozen=True, slots=True)
class DriverInput:
    forward: float = 0
    reverse: float = 0
    steering: float = 0
    brake: bool = False
    emergency_stop: bool = False
    arm: bool = False
    precision: bool = False
    sync: bool = False
    faster: bool = False
    slower: bool = False
    quit: bool = False

    @property
    def valid(self) -> bool:
        return 0 <= self.forward <= 1 and 0 <= self.reverse <= 1 and -1 <= self.steering <= 1


@dataclass(frozen=True, slots=True)
class Telemetry:
    at: float = -math.inf
    yaw: float | None = None
    velocity: tuple[float, float] | None = None
    yaw_zero: float = 0.0

    def facing(self, sign: int) -> float:
        return (sign * ((self.yaw or 0) - self.yaw_zero)) % 360

    def fresh(self, now: float, max_age: float) -> bool:
        return self.yaw is not None and -180 <= self.yaw <= 180 and 0 <= now - self.at <= max_age


@dataclass(frozen=True, slots=True)
class Motion:
    speed: float = 0
    heading: float = 0
    left: float = 0
    right: float = 0
    brake: bool = False


def angular_error(target: float, actual: float) -> float:
    return (target - actual + 180) % 360 - 180


def mix(speed: float, steering: float, gain: float) -> tuple[float, float]:
    """Steering already includes reverse polarity and speed sensitivity."""
    turn = gain * abs(speed) * steering
    left, right = speed + turn, speed - turn
    scale = max(1.0, abs(left), abs(right))
    return left / scale, right / scale


class DriveControl:
    def __init__(self, config: Config):
        self.config = config
        self.precision = False
        self.forward_limit = config.drive.max_forward_speed
        self.requested = self.speed = self.heading = 0.0

    @property
    def limits(self) -> tuple[float, float]:
        d = self.config.drive
        if self.precision:
            return min(self.forward_limit, d.precision_forward_speed), min(
                d.max_reverse_speed, d.precision_reverse_speed
            )
        return self.forward_limit, d.max_reverse_speed

    def tune(self, pad: DriverInput) -> None:
        if pad.precision:
            self.precision = not self.precision
        change = (int(pad.faster) - int(pad.slower)) * 0.05
        self.forward_limit = min(1.0, max(1 / 255, self.forward_limit + change))

    def stop(self, facing: float, *, brake: bool = False) -> Motion:
        self.requested = self.speed = 0.0
        self.heading = facing % 360
        return Motion(heading=self.heading, brake=brake)

    def step(self, pad: DriverInput, dt: float, facing: float) -> Motion:
        d = self.config.drive
        fwd, rev = self.limits
        self.requested = pad.forward * fwd - pad.reverse * rev
        if not self.requested:
            return self.stop(facing)

        # A reversal consumes at least one complete step at zero. The transport
        # also holds that zero until acknowledged, even if ticks are coalesced.
        target = self.requested if self.speed * self.requested >= 0 else 0.0
        if self.speed == 0:
            self.heading = facing % 360
        rate = d.forward_acceleration if target > 0 else d.reverse_acceleration
        if abs(target) < abs(self.speed):
            rate = d.deceleration
        delta = rate * dt
        self.speed = max(self.speed - delta, min(self.speed + delta, target))
        if not round(self.speed * 255):
            self.heading = facing % 360
            return Motion(heading=self.heading)
        steering = pad.steering * (1 - d.high_speed_reduction * abs(self.speed))
        if self.speed < 0 and self.config.controller.invert_reverse_steering:
            steering = -steering
        if self.config.robot.mode == "raw":
            left, right = mix(self.speed, steering, d.steering_gain)
            return Motion(self.speed, 0, left, right)
        self.heading += steering * d.max_turn_rate * dt
        error = angular_error(self.heading, facing)
        self.heading = (facing + min(d.max_heading_error, max(-d.max_heading_error, error))) % 360
        return Motion(self.speed, self.heading)
