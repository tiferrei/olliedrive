"""Arbitration, interlocks and session state for one connected robot."""

import math
from enum import StrEnum, auto

from .config import Config
from .control import DriveControl, DriverInput, Motion, Telemetry

REST_SPEED_CM_S = 5.0
REST_SECONDS = 0.2
UNMEASURED_COAST_SECONDS = 0.8


class State(StrEnum):
    DISCONNECTED = auto()
    CONNECTING = auto()
    DISARMED = auto()
    ARMED_IDLE = auto()
    DRIVING_FORWARD = auto()
    DRIVING_REVERSE = auto()
    COASTING = auto()
    PIVOTING = auto()
    BRAKING = auto()
    EMERGENCY_STOP = auto()
    FAULT = auto()


class Session:
    def __init__(self, config: Config):
        self.config = config
        self.drive = DriveControl(config)
        self.state = State.DISCONNECTED
        self.warning = ""
        self.facing = 0.0
        self.last_tick: float | None = None
        self.interlocked = False
        self.still_since: float | None = None
        self.unmeasured_time = 0.0

    @property
    def armed(self) -> bool:
        return self.state in (
            State.ARMED_IDLE,
            State.DRIVING_FORWARD,
            State.DRIVING_REVERSE,
            State.COASTING,
            State.PIVOTING,
            State.BRAKING,
        )

    def disarm(self, state: State, reason: str = "") -> Motion:
        self.state = state
        self.warning = reason
        self.interlocked = False
        return self.drive.stop(self.facing)

    def _rolling(self, pad: DriverInput, sample: Telemetry, dt: float) -> bool:
        """Gate pivot entry on measured rest, never just a zero throttle command."""
        if not self.drive.coast:
            self.still_since = None
            self.unmeasured_time = 0.0
        if pad.forward or pad.reverse or self.drive.pivot:
            return False
        robot = self.config.robot
        if (
            robot.mode == "stabilized"
            and robot.velocity
            and sample.velocity is not None
            and all(map(math.isfinite, sample.velocity))
        ):
            self.unmeasured_time = 0.0
            if math.hypot(*sample.velocity) > REST_SPEED_CM_S:
                self.still_since = None
                return bool(self.drive.coast or self.drive.speed or pad.steering)
            if not self.drive.coast:
                return False
            if self.still_since is None:
                self.still_since = sample.at
            # Repeated reads of the same BLE sample cannot establish rest.
            return sample.at - self.still_since < REST_SECONDS
        # Raw or missing velocity: don't turn a held coasting input into a
        # powered spin on a timer. Require a centred stick after the grace period.
        self.still_since = None
        if not self.drive.coast:
            return False
        self.unmeasured_time += dt
        return self.unmeasured_time < UNMEASURED_COAST_SECONDS or bool(pad.steering)

    def tick(
        self,
        now: float,
        pad: DriverInput | None,
        telemetry: Telemetry,
        *,
        stopping: bool = False,
        connected: bool = True,
    ) -> Motion:
        """Tuning steps are edges; brake, e-stop and R1 are levels."""
        t = self.config.timing
        dt = now - self.last_tick if self.last_tick is not None else 0.0
        self.last_tick = now
        if not connected:
            return self.disarm(State.DISCONNECTED, "robot disconnected")
        if not 0 <= dt < t.watchdog_ms / 1000:
            return self.disarm(State.FAULT, "control watchdog expired")
        if pad is None or not pad.valid:
            return self.disarm(State.FAULT, "controller unavailable or invalid")
        if pad.emergency_stop or pad.quit:
            return self.disarm(State.EMERGENCY_STOP, "emergency stop" if not pad.quit else "quit")
        if self.config.robot.mode == "stabilized":
            if not telemetry.fresh(now, t.telemetry_ms / 1000):
                return self.disarm(State.FAULT, "waiting for fresh yaw")
            self.facing = telemetry.facing(self.config.robot.yaw_sign)
        if self.state in (State.CONNECTING, State.DISCONNECTED):
            return self.disarm(State.DISARMED)
        if self.state == State.FAULT:
            self.disarm(State.DISARMED, "inputs restored; press Cross to rearm")
        self.drive.tune(pad)
        neutral = not (pad.forward or pad.reverse or pad.steering)
        if (
            pad.sync
            and neutral
            and not stopping
            and not self.drive.speed
            and not self.drive.coast
            and not self.drive.pivot
            and self.config.robot.mode == "stabilized"
            and not self.interlocked
            and not pad.brake
            and self.state != State.EMERGENCY_STOP
        ):
            self.warning = f"heading synchronized at {self.facing:.1f}°"
            return self.drive.stop(self.facing)
        if not self.armed:
            if pad.arm and neutral and not (pad.brake or stopping):
                self.state = State.ARMED_IDLE
                self.warning = ""
            elif pad.arm:
                self.warning = "release triggers, brake and stick before arming"
            return self.drive.stop(self.facing)
        if pad.brake or (pad.forward and pad.reverse):
            self.warning = "brake" if pad.brake else "trigger conflict"
            self.interlocked = True
        if self.interlocked:
            if pad.brake or not neutral:
                self.state = State.BRAKING
                if not pad.brake and not (pad.forward and pad.reverse):
                    self.warning = "release both triggers and centre stick to resume"
                return self.drive.stop(self.facing, brake=pad.brake)
            self.interlocked = False
            self.warning = ""
        if stopping:
            self.state = State.BRAKING
            return self.drive.stop(self.facing)
        self.warning = ""
        rolling = self._rolling(pad, telemetry, dt)
        command = self.drive.step(pad, dt, self.facing, rolling=rolling)
        if command.coast:
            self.state = State.COASTING
            if self.unmeasured_time >= UNMEASURED_COAST_SECONDS:
                self.warning = "velocity unavailable; centre stick before pivoting"
        elif command.pivot:
            self.state = State.PIVOTING
        elif command.speed > 0:
            self.state = State.DRIVING_FORWARD
        elif command.speed < 0:
            self.state = State.DRIVING_REVERSE
        else:
            self.state = State.ARMED_IDLE if neutral else State.BRAKING
        return command
