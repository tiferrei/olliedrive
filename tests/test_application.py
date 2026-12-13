import sys
from threading import Event
from unittest.mock import Mock

import pytest

from olliedrive import cli
from olliedrive.config import load
from olliedrive.control import DriverInput
from olliedrive.robot.simulated import Simulated


@pytest.mark.parametrize(
    "section,key,value",
    [
        ("drive", "max_forward_speed", "nan"),
        ("drive", "max_reverse_speed", "1.01"),
        ("drive", "forward_acceleration", "0"),
        ("drive", "deceleration", "-1"),
        ("drive", "low_speed_assist", "1.1"),
        ("drive", "max_pivot_power", "1.1"),
        ("controller", "forward_deadzone", "1"),
        ("controller", "steering_exponent", "0"),
        ("controller", "invert_reverse_steering", "1"),
        ("robot", "mode", "'auto'"),
        ("timing", "command_hz", "20"),
        ("timing", "control_hz", "true"),
        ("timing", "watchdog_ms", "50"),
        ("mapping", "arm", "'B'"),
        ("mapping", "brake", "'TRIGGERRIGHT'"),
        ("mapping", "reverse", "'UNKNOWN'"),
        ("drive", "speed_limit", "0.20"),
    ],
)
def test_invalid_config_before_connection(tmp_path, monkeypatch, section, key, value):
    path = tmp_path / "bad.toml"
    path.write_text(f"[{section}]\n{key} = {value}")
    connection = Mock()
    monkeypatch.setattr(cli, "connect", connection)
    with pytest.raises(ValueError):
        cli.run(cli.parser().parse_args(["drive", "--config", str(path)]), Event())
    connection.assert_not_called()


def test_config_lookup_and_override(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    legacy = tmp_path / "ollie-rc/config.toml"
    legacy.parent.mkdir()
    legacy.write_text("[drive]\nmax_reverse_speed=0.08\n")
    assert load().drive.max_reverse_speed == 0.08
    file = tmp_path / "olliedrive/config.toml"
    file.parent.mkdir()
    file.write_text("[drive]\nmax_reverse_speed=0.12\n")
    assert load().drive.max_reverse_speed == 0.12
    assert load(legacy).drive.max_reverse_speed == 0.08
    assert load(max_reverse_speed=0.05).drive.max_reverse_speed == 0.05


@pytest.mark.parametrize("mode", ["stabilized", "raw"])
@pytest.mark.parametrize("crash", [False, True])
def test_end_to_end_dry_run_no_ble_and_safe_shutdown(monkeypatch, tmp_path, mode, crash):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    monkeypatch.setitem(sys.modules, "olliedrive.robot.worker", None)
    monkeypatch.setitem(sys.modules, "olliedrive.robot.sphero", None)
    args = cli.parser().parse_args(["drive", "--dry-run", "--mode", mode])
    sim = Simulated(load(mode=mode))
    monkeypatch.setattr(cli, "Simulated", lambda _: sim)
    monkeypatch.setattr(cli.controller, "initialize", Mock())
    pad = Mock()
    pad.name = "fake DS4"
    pad.poll.side_effect = [
        DriverInput(),
        DriverInput(arm=True),
        *[DriverInput(forward=1)] * 6,
        *[DriverInput(steering=-0.5)] * 35,
        *[DriverInput()] * 4,
        *[DriverInput(steering=-0.5)] * 6,
        *[DriverInput(reverse=1)] * 10,
        DriverInput(brake=True, reverse=1),
        DriverInput(),
        *[DriverInput(forward=1)] * 5,
        RuntimeError("poll failed") if crash else DriverInput(quit=True),
    ]
    monkeypatch.setattr(cli.controller, "Gamepad", lambda *_: pad)
    clock = [0.0]
    monkeypatch.setattr(cli, "monotonic", lambda: clock[0])
    done = Event()
    monkeypatch.setattr(done, "wait", lambda delay: clock.__setitem__(0, clock[0] + delay))
    monkeypatch.setattr(cli, "Dashboard", Mock())
    if crash:
        with pytest.raises(RuntimeError, match="poll failed"):
            cli.run(args, done)
    else:
        assert cli.run(args, done) == 0
    speeds = [cmd.speed for cmd in sim.commands]
    assert max(speeds) > 0 > min(speeds)
    pivots = [i for i, cmd in enumerate(sim.commands) if cmd.pivot < 0]
    coast = next(i for i, cmd in enumerate(sim.commands) if cmd.coast)
    assert sim.commands[coast - 1].speed > 0 and coast < pivots[0]
    assert pivots and not sim.commands[pivots[0] - 1].active
    assert not sim.commands[pivots[-1] + 1].active
    assert all(a * b >= 0 for a, b in zip(speeds, speeds[1:], strict=False))
    assert speeds[-1] == 0 and speeds[-2] > 0
    if mode == "raw":
        assert any(cmd.left < 0 and cmd.right < 0 for cmd in sim.commands)
    pad.close.assert_called_once()
