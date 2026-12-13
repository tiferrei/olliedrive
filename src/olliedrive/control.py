"""Deterministic control laws, independent of BLE, SDL and wall time."""

import math
from dataclasses import dataclass

from .config import ACCELERATION_RANGE, SPEED_RANGE, Config


@dataclass(frozen=True, slots=True)
class DriverInput:
    forward: float = 0
    reverse: float = 0
    steering: float = 0
    brake: bool = False
    emergency_stop: bool = False
    arm: bool = False
    sync: bool = False
    faster: bool = False
    slower: bool = False
    accel_up: bool = False
    accel_down: bool = False
    tune_reverse: bool = False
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
    pivot: float = 0  # signed pivot power: negative left, positive right
    coast: int = 0  # last travel direction, with no propulsion
    drag: int = 0  # raw coasting: brake left (-1) or right (+1) wheel

    @property
    def active(self) -> bool:
        return bool(self.speed or self.pivot or self.coast)

    @property
    def travel(self) -> float:
        """Signed travel for direction interlocks, including unpowered rolling."""
        return self.speed or self.coast

    @property
    def roll_speed(self) -> float:
        """Stabilised pivots use reverse power; the heading selects the side."""
        return -abs(self.pivot) if self.pivot else self.speed


def angular_error(target: float, actual: float) -> float:
    return (target - actual + 180) % 360 - 180


def pivot_heading(facing: float, pivot: float) -> float:
    # Bias the old reverse turnaround away from the ambiguous 180° tie.
    return (facing + math.copysign(150, pivot)) % 360


def mix(speed: float, steering: float, gain: float) -> tuple[float, float]:
    """Steering already includes reverse polarity and speed sensitivity."""
    turn = gain * abs(speed) * steering
    left, right = speed + turn, speed - turn
    scale = max(1.0, abs(left), abs(right))
    return left / scale, right / scale


@dataclass(slots=True)
class Tuning:
    limit: float
    acceleration: float

    def adjust(self, pad: DriverInput) -> None:
        speed_steps = int(pad.faster) - int(pad.slower)
        accel_steps = int(pad.accel_up) - int(pad.accel_down)
        if speed_steps:
            lo, hi = SPEED_RANGE
            self.limit = min(hi, max(lo, self.limit + speed_steps * 0.05))
        if accel_steps:
            lo, hi = ACCELERATION_RANGE
            self.acceleration = min(hi, max(lo, self.acceleration + accel_steps * 0.1))


class DriveControl:
    def __init__(self, config: Config):
        self.config = config
        d = config.drive
        self.forward = Tuning(d.max_forward_speed, d.forward_acceleration)
        self.reverse = Tuning(d.max_reverse_speed, d.reverse_acceleration)
        self.requested = self.speed = self.heading = self.pivot = 0.0
        self.coast = 0

    @property
    def limits(self) -> tuple[float, float]:
        return self.forward.limit, self.reverse.limit

    def tune(self, pad: DriverInput) -> None:
        direction = self.reverse if pad.tune_reverse else self.forward
        direction.adjust(pad)

    def stop(self, facing: float, *, brake: bool = False) -> Motion:
        self.requested = self.speed = self.pivot = 0.0
        self.coast = 0
        self.heading = facing % 360
        return Motion(heading=self.heading, brake=brake)

    def _turn(self, steering: float, dt: float, facing: float) -> None:
        d = self.config.drive
        self.heading += steering * d.max_turn_rate * dt
        error = angular_error(self.heading, facing)
        self.heading = (facing + min(d.max_heading_error, max(-d.max_heading_error, error))) % 360

    def _pivot(self, pad: DriverInput, dt: float, facing: float) -> Motion:
        # A powered reverse turn or counter-rotating wheels: respect both caps.
        turn = pad.steering * min(self.config.drive.max_pivot_power, *self.limits)
        if self.pivot * turn < 0:
            return self.stop(facing)
        rate = min(self.forward.acceleration, self.reverse.acceleration)
        self.pivot = math.copysign(min(abs(turn), abs(self.pivot) + rate * dt), turn)
        if not round(abs(self.pivot) * 255):
            return Motion(heading=facing)
        if self.config.robot.mode == "raw":
            return Motion(left=self.pivot, right=-self.pivot, pivot=self.pivot)
        # Track the measured chassis, never accumulate turns against an obstacle.
        return Motion(heading=pivot_heading(facing, self.pivot), pivot=self.pivot)

    def _coast(self, steering: float, dt: float, facing: float) -> Motion:
        if not self.coast:
            self.coast = -1 if self.speed < 0 else 1
            if not self.speed:
                self.heading = facing
        if self.coast < 0 and self.config.controller.invert_reverse_steering:
            steering = -steering
        if self.config.robot.mode == "raw":
            # The raw protocol has only on/off braking. Let the outside wheel freewheel.
            inside = steering * self.coast
            drag = 1 if inside >= 0.5 else -1 if inside <= -0.5 else 0
            return Motion(coast=self.coast, drag=drag)
        self._turn(steering, dt, facing)
        return Motion(heading=self.heading, coast=self.coast)

    def step(self, pad: DriverInput, dt: float, facing: float, *, rolling: bool = False) -> Motion:
        d = self.config.drive
        fwd, rev = self.limits
        self.requested = pad.forward * fwd - pad.reverse * rev
        if not (pad.forward or pad.reverse):
            if not self.pivot and (round(self.speed * 255) or rolling):
                command = self._coast(pad.steering, dt, facing)
                self.speed = 0.0
                return command
            if pad.steering and not self.coast:
                return self._pivot(pad, dt, facing)
            return self.stop(facing)
        if self.pivot or (pad.forward and pad.reverse) or self.coast * self.requested < 0:
            return self.stop(facing)

        # A reversal consumes at least one complete step at zero. The transport
        # also holds that zero until acknowledged, even if ticks are coalesced.
        target = self.requested if self.speed * self.requested >= 0 else 0.0
        if self.speed == 0 and not self.coast:
            self.heading = facing % 360
        rate = self.forward.acceleration if target > 0 else self.reverse.acceleration
        if abs(target) < abs(self.speed):
            rate = d.deceleration
        delta = rate * dt
        self.speed = max(self.speed - delta, min(self.speed + delta, target))
        if not round(self.speed * 255):
            if self.coast:
                return self._coast(pad.steering, dt, facing)
            self.heading = facing % 360
            return Motion(heading=self.heading)
        self.coast = 0
        # Boost partial stick at crawling speeds without exceeding full lock.
        assist = d.low_speed_assist * max(0.0, 1 - abs(self.speed) / 0.20)
        steering = pad.steering * (1 + assist * (1 - abs(pad.steering)))
        steering *= 1 - d.high_speed_reduction * abs(self.speed)
        if self.speed < 0 and self.config.controller.invert_reverse_steering:
            steering = -steering
        if self.config.robot.mode == "raw":
            gain = min(1.0, d.steering_gain * (1 + assist))
            left, right = mix(self.speed, steering, gain)
            return Motion(self.speed, 0, left, right)
        self._turn(steering, dt, facing)
        return Motion(self.speed, self.heading)
