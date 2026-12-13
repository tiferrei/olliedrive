"""SDL is pumped and polled on the main thread, including on a headless host."""

import os
from dataclasses import asdict

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import pygame as pg
from pygame._sdl2 import controller as sdl

from .config import Config
from .control import DriverInput


def initialize() -> None:
    pg.display.init()
    pg.joystick.init()
    sdl.init()
    pg.event.pump()


def devices() -> list[str]:
    result = []
    for index in range(sdl.get_count()):
        if sdl.is_controller(index):
            gamepad = sdl.Controller(index)
            try:
                result.append(f"{index}: {gamepad.name}  {gamepad.get_mapping()}")
            finally:
                gamepad.quit()
        else:
            result.append(f"{index}: {pg.joystick.Joystick(index).get_name()} (unmapped)")
    return result


def shape(value: float, deadzone: float, exponent: float) -> float:
    magnitude = max(0.0, (abs(value) - deadzone) / (1 - deadzone)) ** exponent
    return -magnitude if value < 0 else magnitude


def normalize(raw: int, deadzone: float, exponent: float, *, stick: bool = False) -> float:
    if not (-32768 if stick else 0) <= raw <= 32767:
        raise ValueError(f"bad SDL axis value {raw}")
    return shape(raw / (32768 if raw < 0 else 32767), deadzone, exponent)


class Gamepad:
    def __init__(self, config: Config, index: int | None = None):
        self.settings = config.controller
        self.index = index
        self.device: sdl.Controller | None = None
        self.instance = -1
        self.name = "waiting for controller"
        self.previous: set[int] | None = None
        self.axes: dict[str, int] = {}
        self.buttons: dict[str, int] = {}
        for action, code in asdict(config.mapping).items():
            if action in ("forward", "reverse", "steering"):
                self.axes[action] = getattr(pg, "CONTROLLER_AXIS_" + code)
            else:
                self.buttons[action] = getattr(pg, "CONTROLLER_BUTTON_" + code)

    def close(self) -> None:
        device, self.device = self.device, None
        self.previous = None
        self.name = "controller disconnected"
        if device is not None:
            device.quit()

    def _open(self) -> None:
        ids = [i for i in range(sdl.get_count()) if sdl.is_controller(i)]
        if self.index is None and len(ids) > 1:
            self.name = "multiple controllers; select --controller ID"
            return
        for index in ids:
            if self.index in (None, index):
                self.device = sdl.Controller(index)
                self.instance = self.device.as_joystick().get_instance_id()
                self.name = self.device.name
                return

    def poll(self) -> DriverInput | None:
        try:
            events = pg.event.get()
            if self.device is None:
                self._open()
                events = []  # never arm from pre-connection button events
            device = self.device
            if device is None:
                return None
            pressed = set()
            for event in events:
                if getattr(event, "instance_id", None) != self.instance:
                    continue
                if event.type in (pg.CONTROLLERDEVICEREMOVED, pg.CONTROLLERDEVICEREMAPPED):
                    self.close()
                    return None
                if event.type == pg.CONTROLLERBUTTONDOWN:
                    pressed.add(event.button)
            if not device.attached():
                self.close()
                return None
            held = {code for code in self.buttons.values() if device.get_button(code)}
            c = self.settings
            axes = {
                key: normalize(
                    device.get_axis(code),
                    getattr(c, key + "_deadzone"),
                    getattr(c, key + "_exponent"),
                    stick=key == "steering",
                )
                for key, code in self.axes.items()
            }
            down = pressed | held
            edges = down - self.previous if self.previous is not None else set()
            self.previous = held
            buttons = {
                key: code
                in (down if key in ("brake", "emergency_stop", "quit", "tune_reverse") else edges)
                for key, code in self.buttons.items()
            }
            return DriverInput(**axes, **buttons)
        except (pg.error, ValueError, OSError) as exc:
            self.close()
            self.name = f"controller read failed: {exc}"
            return None
