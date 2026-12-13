from dataclasses import replace

import pytest

from ollie_rc.config import Config, Controller, Drive, Robot
from ollie_rc.control import DriveControl, DriverInput, Telemetry, angular_error, mix
from ollie_rc.safety import Session, State


def armed(config: Config | None = None) -> Session:
    session = Session(config or Config())
    session.tick(0, DriverInput(), Telemetry(0, 0))
    session.tick(0.01, DriverInput(arm=True), Telemetry(0.01, 0))
    assert session.armed
    return session


@pytest.mark.parametrize("sign,limit,rate", [(1, 0.25, 0.5), (-1, 0.15, 0.4)])
def test_proportional_throttle_release_and_reversal(sign, limit, rate):
    drive = DriveControl(Config())
    full = DriverInput(forward=1) if sign > 0 else DriverInput(reverse=1)
    assert drive.step(full, 0.1, 0).speed == pytest.approx(sign * rate * 0.1)
    assert drive.step(full, 1, 0).speed == sign * limit
    partial = DriverInput(forward=0.5) if sign > 0 else DriverInput(reverse=0.5)
    assert drive.step(partial, 0.01, 0).speed == pytest.approx(sign * (limit - 0.015))
    assert drive.step(partial, 1, 0).speed == pytest.approx(sign * limit / 2)
    opposite = DriverInput(steering=1, reverse=full.forward, forward=full.reverse)
    pending = drive.step(opposite, 0.01, 0)
    assert pending.speed * sign > 0
    assert angular_error(pending.heading, 0) * sign > 0
    assert drive.step(opposite, 1, 0).speed == 0
    assert drive.step(opposite, 0.01, 0).speed * sign < 0
    assert drive.step(DriverInput(), 0.01, 0).speed == drive.requested == 0


def test_precise_heading_integration_and_hold():
    control = DriveControl(Config(drive=Drive(high_speed_reduction=0)))
    assert control.step(DriverInput(steering=1), 1, 354).heading == 354
    for dt in (0.025, 0.1, 0.075):
        cmd = control.step(DriverInput(forward=1, steering=0.5), dt, 354)
    assert cmd.heading == pytest.approx(6)
    assert control.step(DriverInput(forward=1), 0.2, 358).heading == 6
    assert angular_error(359, 1) == -2
    assert angular_error(1, 359) == 2


@pytest.mark.parametrize("invert", [True, False])
def test_reverse_polarity_and_differential_mix(invert):
    cfg = Config(controller=Controller(invert_reverse_steering=invert))
    pad = DriverInput(reverse=1, steering=1)
    cmd = DriveControl(cfg).step(pad, 0.1, 180)
    assert (cmd.heading < 180) == invert
    control = DriveControl(replace(cfg, robot=Robot(mode="raw")))
    cmd = control.step(pad, 1, 180)
    assert cmd.left < 0 and cmd.right < 0
    assert (cmd.left < cmd.right) == invert
    assert control.step(DriverInput(forward=1), 1, 0).left == 0
    cmd = control.step(DriverInput(forward=1), 1, 0)
    assert cmd.left == cmd.right == 0.25
    cmd = control.step(DriverInput(steering=-1), 0.01, 0)
    assert cmd.left == cmd.right == 0
    assert mix(1, 1, 0.5) == pytest.approx((1, 1 / 3))


def test_collision_bound_stationary_sync_and_reversing_out():
    session = armed()
    for i in range(1, 10):
        cmd = session.tick(i / 10, DriverInput(forward=1, steering=1), Telemetry(i / 10, 0))
        assert 0 < cmd.heading <= 30
    assert session.drive.heading == 30
    # An obstacle physically deflects the chassis away from the unreachable target.
    cmd = session.tick(1, DriverInput(reverse=1), Telemetry(1, 45))
    assert cmd.speed > 0 and angular_error(cmd.heading, 315) <= 30
    cmd = session.tick(1.1, DriverInput(reverse=1), Telemetry(1.1, 45))
    assert cmd.speed == 0
    cmd = session.tick(1.2, DriverInput(reverse=1), Telemetry(1.2, 48))
    assert cmd.heading == 312 and cmd.speed < 0
    cmd = session.tick(1.3, DriverInput(), Telemetry(1.3, 49))
    assert not cmd.speed
    cmd = session.tick(1.4, DriverInput(sync=True, steering=1), Telemetry(1.4, 83))
    assert cmd.heading == 277 and not cmd.speed
    assert Telemetry(1, -178, yaw_zero=179).facing(-1) == 357


@pytest.mark.parametrize(
    "pad",
    [
        DriverInput(forward=1),
        DriverInput(reverse=1),
        DriverInput(steering=-1),
        DriverInput(brake=True),
        DriverInput(emergency_stop=True),
    ],
)
def test_arming_requires_neutral(pad):
    session = Session(Config())
    session.tick(0, DriverInput(), Telemetry(0, 0))
    session.tick(0.1, replace(pad, arm=True), Telemetry(0.1, 0))
    assert not session.armed


@pytest.mark.parametrize("brake", [True, False])
def test_brake_and_conflict_latch(brake):
    s = armed()
    assert s.tick(0.1, DriverInput(forward=1), Telemetry(0.1, 0)).speed > 0
    conflict = DriverInput(forward=1, reverse=1, brake=brake, steering=-1)
    cmd = s.tick(0.2, conflict, Telemetry(0.2, 0))
    assert cmd.speed == cmd.heading == 0
    assert s.warning == ("brake" if brake else "trigger conflict")
    assert not s.tick(0.3, DriverInput(reverse=1), Telemetry(0.3, 0)).speed
    assert s.state == State.BRAKING
    s.tick(0.4, DriverInput(), Telemetry(0.4, 0))
    assert s.tick(0.5, DriverInput(reverse=1), Telemetry(0.5, 0)).speed < 0


@pytest.mark.parametrize("fault", ["stale", "controller", "invalid", "robot", "watchdog", "estop"])
def test_safety_and_manual_rearm(fault):
    s = armed()
    full = DriverInput(forward=1)
    assert s.tick(0.1, full, Telemetry(0.1, 0)).speed > 0
    now = 0.5 if fault == "watchdog" else 0.2
    pad = {
        "invalid": DriverInput(forward=float("nan")),
        "controller": None,
        "estop": DriverInput(emergency_stop=True, brake=True, forward=1),
    }.get(fault, full)
    sensor = Telemetry(-1 if fault == "stale" else now, 0)
    cmd = s.tick(now, pad, sensor, connected=fault != "robot")
    assert not cmd.speed and not s.armed
    if fault == "estop":
        assert s.state == State.EMERGENCY_STOP
    for i, sample in enumerate([full, DriverInput(), full], 1):
        t = now + i / 10
        assert not s.tick(t, sample, Telemetry(t, 0)).speed
        assert not s.armed
    s.tick(now + 0.4, DriverInput(arm=True), Telemetry(now + 0.4, 0))
    assert s.armed


def test_precision_limits_and_raw_without_telemetry():
    s = armed(Config(robot=Robot(mode="raw")))
    s.tick(0.2, DriverInput(precision=True), Telemetry())
    assert s.drive.limits == (0.1, 0.08)
    s.tick(0.3, DriverInput(precision=True, faster=True), Telemetry())
    assert s.drive.limits == (0.3, 0.15)
    assert s.armed
