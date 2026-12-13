"""Validated configuration; defaults < TOML < CLI."""

import math
import os
import tomllib
from dataclasses import asdict, dataclass, replace
from pathlib import Path

SPEED_RANGE = (1 / 255, 1.0)
ACCELERATION_RANGE = (0.01, 10.0)


@dataclass(frozen=True, slots=True)
class Robot:
    mode: str = "stabilized"
    yaw_sign: int = -1
    motion_timeout_ms: int = 500
    velocity: bool = True


@dataclass(frozen=True, slots=True)
class Controller:
    steering_deadzone: float = 0.12
    forward_deadzone: float = 0.05
    reverse_deadzone: float = 0.05
    forward_exponent: float = 1.5
    reverse_exponent: float = 1.5
    steering_exponent: float = 1.5
    invert_reverse_steering: bool = True


@dataclass(frozen=True, slots=True)
class Mapping:
    forward: str = "TRIGGERRIGHT"
    reverse: str = "TRIGGERLEFT"
    steering: str = "LEFTX"
    brake: str = "LEFTSHOULDER"
    arm: str = "A"
    emergency_stop: str = "B"
    sync: str = "X"
    faster: str = "DPAD_UP"
    slower: str = "DPAD_DOWN"
    accel_up: str = "DPAD_RIGHT"
    accel_down: str = "DPAD_LEFT"
    tune_reverse: str = "RIGHTSHOULDER"
    quit: str = "START"


@dataclass(frozen=True, slots=True)
class Drive:
    max_forward_speed: float = 0.25
    max_reverse_speed: float = 0.15
    max_pivot_power: float = 0.08
    forward_acceleration: float = 0.5
    reverse_acceleration: float = 0.4
    deceleration: float = 1.5
    max_turn_rate: float = 120.0
    max_heading_error: float = 30.0
    high_speed_reduction: float = 0.5
    low_speed_assist: float = 0.8
    steering_gain: float = 0.8


@dataclass(frozen=True, slots=True)
class Timing:
    control_hz: int = 30
    command_hz: int = 15
    watchdog_ms: int = 250
    telemetry_ms: int = 300


@dataclass(frozen=True, slots=True)
class Config:
    robot: Robot = Robot()
    controller: Controller = Controller()
    mapping: Mapping = Mapping()
    drive: Drive = Drive()
    timing: Timing = Timing()

    def validate(self) -> None:
        r, t = self.robot, self.timing
        if r.mode not in ("stabilized", "raw") or r.yaw_sign not in (-1, 1):
            raise ValueError("robot.mode must be stabilized or raw; yaw_sign must be -1 or 1")
        if not 200 <= r.motion_timeout_ms <= 2000:
            raise ValueError("motion_timeout_ms must be 200..2000")
        if not (10 <= t.control_hz <= 240 and 5 <= t.command_hz <= min(16, t.control_hz)):
            raise ValueError("control_hz must be 10..240 and command_hz 5..min(16, control_hz)")
        if not (
            max(100, 2000 / t.control_hz) <= t.watchdog_ms <= 1000
            and 100 <= t.telemetry_ms <= 1000
            and r.motion_timeout_ms >= 2000 / t.command_hz
        ):
            raise ValueError("invalid watchdog, telemetry or motion timeout for selected rates")
        for key, num in asdict(self.controller).items():
            if key.endswith("deadzone") and not 0 <= num < 1:
                raise ValueError(f"{key} must be in [0, 1)")
            if key.endswith("exponent") and not 0.25 <= num <= 5:
                raise ValueError(f"{key} must be in [0.25, 5]")
        limits = {
            "forward_acceleration": ACCELERATION_RANGE,
            "reverse_acceleration": ACCELERATION_RANGE,
            "deceleration": (0.1, 20),
            "max_turn_rate": (1, 720),
            "max_heading_error": (1, 90),
            "high_speed_reduction": (0, 1),
            "low_speed_assist": (0, 1),
            "steering_gain": (0, 1),
        }
        for key, num in asdict(self.drive).items():
            lo, hi = limits.get(key, SPEED_RANGE)
            if not lo <= num <= hi:
                raise ValueError(f"{key} must be in [{lo:.4g}, {hi}]")
        bindings = asdict(self.mapping)
        buttons = [
            "A",
            "B",
            "X",
            "Y",
            "BACK",
            "GUIDE",
            "START",
            "LEFTSTICK",
            "RIGHTSTICK",
            "LEFTSHOULDER",
            "RIGHTSHOULDER",
            "DPAD_UP",
            "DPAD_DOWN",
            "DPAD_LEFT",
            "DPAD_RIGHT",
        ]
        triggers = ["TRIGGERLEFT", "TRIGGERRIGHT"]
        axes = {"steering": ["LEFTX", "RIGHTX"], "forward": triggers, "reverse": triggers}
        if len(set(bindings.values())) != len(bindings):
            raise ValueError("duplicate controller binding")
        for name, value in bindings.items():
            if value not in axes.get(name, buttons):
                raise ValueError(f"invalid mapping.{name}: {value}")


def load(path: Path | None = None, **overrides: object) -> Config:
    if path is None:
        root = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
        # Preserve existing speed limits and mappings when upgrading.
        for directory in ("olliedrive", "ollie-rc"):
            candidate = root / directory / "config.toml"
            if candidate.is_file():
                path = candidate
                break
    data = {}
    if path is not None:
        with path.expanduser().open("rb") as f:
            data = tomllib.load(f)
    config = Config()
    defaults = asdict(config)
    for key, value in overrides.items():
        if value is not None:
            section = next(s for s, fields in defaults.items() if key in fields)
            if not isinstance(data.setdefault(section, {}), dict):
                raise ValueError(f"{section} must be a table")
            data[section][key] = value
    for section, fields in data.items():
        if section not in defaults or not isinstance(fields, dict):
            raise ValueError(f"invalid configuration section: {section}")
        for key, value in fields.items():
            expected = defaults[section].get(key)
            if expected is None:
                raise ValueError(f"unknown setting: {section}.{key}")
            if isinstance(expected, float):
                valid = type(value) in (int, float) and math.isfinite(value)
            else:
                valid = type(value) is type(expected)
            if not valid:
                raise ValueError(f"invalid value for {section}.{key}")
        config = replace(config, **{section: replace(getattr(config, section), **fields)})
    config.validate()
    return config
