from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from olliedrive.config import Config, Mapping
from olliedrive.controller import Gamepad, normalize, pg, sdl


@pytest.mark.parametrize("axis", ["forward", "reverse"])
@pytest.mark.parametrize("raw", [0, 1638, 16384, 32767])
def test_sdl_game_controller_axes(monkeypatch, axis, raw):
    device = Mock()
    device.get_button.return_value = False
    device.attached.return_value = True
    device.name = "DualShock 4"
    code = pg.CONTROLLER_AXIS_TRIGGERRIGHT if axis == "forward" else pg.CONTROLLER_AXIS_TRIGGERLEFT
    device.get_axis.side_effect = lambda i: {code: raw, pg.CONTROLLER_AXIS_LEFTX: -32768}.get(i, 0)
    monkeypatch.setattr(pg.event, "get", lambda: [])
    monkeypatch.setattr(sdl, "get_count", lambda: 2)
    monkeypatch.setattr(sdl, "is_controller", lambda i: i == 1)
    monkeypatch.setattr(sdl, "Controller", lambda _: device)
    pad = Gamepad(Config(), 1).poll()
    assert pad and pad.steering == -1
    assert getattr(pad, axis) == pytest.approx(max(0, (raw / 32767 - 0.05) / 0.95) ** 1.5)
    assert getattr(pad, "reverse" if axis == "forward" else "forward") == 0


def test_steering_and_bad_input():
    assert normalize(-3000, 0.12, 1.5, stick=True) == 0
    assert normalize(32767, 0.12, 1.5, stick=True) == 1
    assert normalize(-16384, 0.12, 1.5, stick=True) == pytest.approx(
        -(((0.5 - 0.12) / 0.88) ** 1.5)
    )
    with pytest.raises(ValueError):
        normalize(-1, 0.1, 1)


def test_hotplug_attachment_edges_and_poll_failures(monkeypatch):
    device = Mock()
    device.name = "DS4"
    device.as_joystick.return_value.get_instance_id.return_value = 31
    held = {pg.CONTROLLER_BUTTON_A}
    device.get_button.side_effect = held.__contains__
    device.get_axis.return_value = 0
    device.attached.return_value = True
    events = []
    count = 0
    monkeypatch.setattr(pg.event, "get", lambda: events)
    monkeypatch.setattr(sdl, "get_count", lambda: count)
    monkeypatch.setattr(sdl, "is_controller", lambda i: True)
    monkeypatch.setattr(sdl, "Controller", lambda _: device)
    gp = Gamepad(Config(mapping=Mapping(sync="RIGHTSHOULDER", tune_reverse="Y")))
    assert gp.poll() is None
    count = 1
    first = gp.poll()
    assert first and not first.arm
    held.clear()
    gp.poll()
    held.update(
        [
            pg.CONTROLLER_BUTTON_A,
            pg.CONTROLLER_BUTTON_LEFTSHOULDER,
            pg.CONTROLLER_BUTTON_RIGHTSHOULDER,
        ]
    )
    pressed = gp.poll()
    assert pressed and pressed.arm and pressed.brake and pressed.sync
    still = gp.poll()
    assert still and not still.arm and still.brake and not still.sync
    held.clear()
    held.update([pg.CONTROLLER_BUTTON_Y, pg.CONTROLLER_BUTTON_DPAD_RIGHT])
    increase = gp.poll()
    assert increase and increase.tune_reverse and increase.accel_up
    held.add(pg.CONTROLLER_BUTTON_DPAD_DOWN)
    decrease = gp.poll()
    assert decrease and decrease.tune_reverse and decrease.slower and not decrease.accel_up
    held.clear()
    held.add(pg.CONTROLLER_BUTTON_DPAD_LEFT)
    forward = gp.poll()
    assert forward and forward.accel_down and not forward.tune_reverse
    events.append(
        SimpleNamespace(type=pg.CONTROLLERBUTTONDOWN, instance_id=31, button=pg.CONTROLLER_BUTTON_B)
    )
    pulse = gp.poll()
    assert pulse and pulse.emergency_stop
    events.clear()
    device.attached.return_value = False
    assert gp.poll() is None
    device.attached.return_value = True
    assert gp.poll()
    events.append(SimpleNamespace(type=pg.CONTROLLERDEVICEREMOVED, instance_id=31))
    assert gp.poll() is None
    device.get_axis.side_effect = pg.error("lost input")
    assert gp.poll() is None
    assert "lost input" in gp.name
