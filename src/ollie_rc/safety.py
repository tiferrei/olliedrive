"""Arbitration, interlocks and session state for one connected robot."""

from enum import StrEnum, auto

from .config import Config
from .control import DriveControl, DriverInput, Motion, Telemetry


class State(StrEnum):
    DISCONNECTED = auto()
    CONNECTING = auto()
    DISARMED = auto()
    ARMED_IDLE = auto()
    DRIVING_FORWARD = auto()
    DRIVING_REVERSE = auto()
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

    @property
    def armed(self) -> bool:
        return self.state in (
            State.ARMED_IDLE,
            State.DRIVING_FORWARD,
            State.DRIVING_REVERSE,
            State.BRAKING,
        )

    def disarm(self, state: State, reason: str = "") -> Motion:
        self.state = state
        self.warning = reason
        self.interlocked = False
        return self.drive.stop(self.facing)

    def tick(
        self,
        now: float,
        pad: DriverInput | None,
        telemetry: Telemetry,
        *,
        stopping: bool = False,
        connected: bool = True,
    ) -> Motion:
        """Button actions except brake and e-stop are rising edges."""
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
        neutral = not (pad.forward or pad.reverse)
        if (
            pad.sync
            and neutral
            and not stopping
            and not self.drive.speed
            and self.config.robot.mode == "stabilized"
            and not self.interlocked
            and not pad.brake
            and self.state != State.EMERGENCY_STOP
        ):
            self.warning = f"heading synchronized at {self.facing:.1f}°"
            return self.drive.stop(self.facing)
        if not self.armed:
            if pad.arm and neutral and not (pad.brake or pad.steering or stopping):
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
                return self.drive.stop(self.facing, brake=pad.brake)
            self.interlocked = False
            self.warning = ""
        if stopping or neutral:
            self.state = State.BRAKING if stopping else State.ARMED_IDLE
            return self.drive.stop(self.facing)
        self.warning = ""
        command = self.drive.step(pad, dt, self.facing)
        if command.speed > 0:
            self.state = State.DRIVING_FORWARD
        elif command.speed < 0:
            self.state = State.DRIVING_REVERSE
        else:
            self.state = State.BRAKING
        return command
