from dataclasses import replace

import pytest

from olliedrive.config import Config, Controller, Drive, Robot
from olliedrive.control import DriveControl, DriverInput, Telemetry, angular_error, mix
from olliedrive.safety import Session, State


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
    control = DriveControl(Config(drive=Drive(high_speed_reduction=0, low_speed_assist=0)))
    assert control.step(DriverInput(), 1, 354).heading == 354
    for dt in (0.025, 0.1, 0.075):
        cmd = control.step(DriverInput(forward=1, steering=0.5), dt, 354)
    assert cmd.heading == pytest.approx(6)
    assert control.step(DriverInput(forward=1), 0.2, 358).heading == 6
    assert angular_error(359, 1) == -2
    assert angular_error(1, 359) == 2


@pytest.mark.parametrize("mode", ["stabilized", "raw"])
def test_assist_increases_low_speed_turning_without_extra_throttle(mode):
    cfg = Config(robot=Robot(mode=mode))
    original = replace(cfg, drive=Drive(low_speed_assist=0))
    slow = DriverInput(forward=0.2, steering=0.5)
    assisted = DriveControl(cfg).step(slow, 0.1, 0)
    normal = DriveControl(original).step(slow, 0.1, 0)
    assert assisted.speed == normal.speed == pytest.approx(0.05)
    if mode == "stabilized":
        assert normal.heading < assisted.heading <= cfg.drive.max_turn_rate * 0.1
    else:
        assert 0 <= assisted.right < normal.right < normal.left < assisted.left
        assert assisted.left + assisted.right == pytest.approx(2 * normal.speed)
    fast = DriverInput(forward=1, steering=0.5)
    assert DriveControl(cfg).step(fast, 1, 0) == DriveControl(original).step(fast, 1, 0)


@pytest.mark.parametrize("mode", ["stabilized", "raw"])
@pytest.mark.parametrize("sign", [1, -1])
def test_stick_alone_pivots_and_centring_stops(mode, sign):
    s = armed(Config(robot=Robot(mode=mode)))
    stick = DriverInput(steering=0.5 * sign)
    cmd = s.tick(0.2, stick, Telemetry(0.2, 0))
    assert s.state == State.PIVOTING and s.armed
    assert cmd.active and cmd.speed == 0 and cmd.pivot == pytest.approx(sign * 0.04)
    if mode == "raw":
        assert cmd.left == -cmd.right == cmd.pivot
    else:
        assert angular_error(cmd.heading, 0) == pytest.approx(sign * 150)
        assert cmd.roll_speed == -0.04
    full = DriverInput(steering=sign)
    assert s.tick(0.31, full, Telemetry(0.31, 0)).pivot == pytest.approx(sign * 0.08)
    assert not s.tick(0.4, DriverInput(), Telemetry(0.4, 0)).active
    assert s.state == State.ARMED_IDLE
    assert not s.tick(0.5, replace(full, forward=0.001), Telemetry(0.5, 0)).active


@pytest.mark.parametrize("sign", [-1, 1])
def test_powered_pivot_tracks_facing_and_stops_before_switching_sides(sign):
    drive = DriveControl(Config())
    stick = DriverInput(steering=sign)
    first = drive.step(stick, 0.05, 350)
    assert first.pivot == pytest.approx(sign * 0.02)
    for facing in (350, 350, 5, 179, 205, 359):
        cmd = drive.step(stick, 0.1, facing)
        assert angular_error(cmd.heading, facing) == sign * 150
        assert 0 < cmd.pivot * sign <= min(drive.limits)
    lighter = drive.step(replace(stick, steering=sign * 0.5), 0.1, 359)
    assert lighter.pivot == pytest.approx(sign * 0.04)
    opposite = replace(stick, steering=-sign)
    assert not drive.step(opposite, 0.1, 359).active
    other = drive.step(opposite, 0.1, 2)
    assert angular_error(other.heading, 2) == -sign * 150
    assert other.pivot * sign < 0


@pytest.mark.parametrize("mode", ["stabilized", "raw"])
@pytest.mark.parametrize("steering", [-1, 0, 1])
def test_l2_always_backs_up(mode, steering):
    s = armed(Config(robot=Robot(mode=mode)))
    pad = DriverInput(reverse=0.5, steering=steering)
    cmd = s.tick(0.11, pad, Telemetry(0.11, -20))
    assert s.state == State.DRIVING_REVERSE
    assert cmd.speed == pytest.approx(-0.04)
    assert not cmd.pivot
    if mode == "raw":
        assert cmd.left <= 0 and cmd.right <= 0
        assert cmd.left + cmd.right == pytest.approx(2 * cmd.speed)
    elif not steering:
        assert cmd.heading == 20
    else:
        assert angular_error(cmd.heading, 20) * steering < 0


@pytest.mark.parametrize("direction", [1, -1])
def test_coast_steers_until_settled_then_pivots_at_fresh_facing(direction):
    s = armed()
    stick = DriverInput(steering=1)
    drive = DriverInput(forward=0.5) if direction > 0 else DriverInput(reverse=0.5)
    assert s.tick(0.1, drive, Telemetry(0.1, 0)).speed * direction > 0
    for i in range(2, 15):
        now = i / 10
        # Diagonal motion stays above the rest threshold even after a long coast.
        cmd = s.tick(now, stick, Telemetry(now, 0, (4, -4)))
        assert s.state == State.COASTING and s.armed
        assert cmd.coast == direction and not cmd.pivot and not cmd.brake
        assert cmd.roll_speed == s.drive.requested == 0
        assert 0 < angular_error(cmd.heading, 0) * direction <= 30
    low = Telemetry(1.5, 0, (1, 1))
    assert s.tick(1.5, stick, low).coast
    assert s.tick(1.71, stick, low).coast  # same sensor sample, not proof of rest
    assert s.tick(1.8, stick, Telemetry(1.8, 0, (6, 0))).coast
    assert s.tick(1.9, stick, Telemetry(1.9, 0, (0, 0))).coast
    assert s.tick(2.0, stick, Telemetry(2.0, 0, (0, 0))).coast
    assert not s.tick(2.11, stick, Telemetry(2.11, 0, (0, 0))).active
    assert not s.tick(2.2, stick, Telemetry(2.2, 0), stopping=True).active
    pivot = s.tick(2.3, stick, Telemetry(2.3, -10, (0, 0)))
    assert pivot.pivot > 0 and pivot.heading == 160
    assert not s.tick(2.4, drive, Telemetry(2.4, -14)).active
    cmd = s.tick(2.5, drive, Telemetry(2.5, -24))
    assert cmd.speed * direction > 0 and cmd.heading == 24


def test_steer_after_lifting_and_resume_or_reverse():
    s = armed()
    drive = DriverInput(forward=1)
    s.tick(0.1, drive, Telemetry(0.1, 0))
    straight = s.tick(0.2, DriverInput(), Telemetry(0.2, 0, (0, 25)))
    assert straight.coast == 1 and straight.heading == 0
    turn = s.tick(0.3, DriverInput(steering=-1), Telemetry(0.3, 0, (0, 20)))
    assert turn.coast == 1 and angular_error(turn.heading, 0) < 0
    resume = s.tick(0.4, drive, Telemetry(0.4, 0, (0, 15)))
    assert resume.heading == turn.heading and resume.speed > 0
    assert s.tick(0.5, DriverInput(), Telemetry(0.5, 0, (0, 20))).coast
    assert not s.tick(0.6, DriverInput(reverse=1), Telemetry(0.6, 0, (0, 15))).active


@pytest.mark.parametrize("mode", ["stabilized", "raw"])
def test_no_velocity_requires_recentering_after_coast(mode):
    s = armed(Config(robot=Robot(mode=mode, velocity=False)))
    stick = DriverInput(steering=-1)
    s.tick(0.1, DriverInput(forward=1), Telemetry(0.1, 0))
    assert s.tick(0.2, DriverInput(), Telemetry(0.2, 0)).coast
    for i in range(3, 15):
        cmd = s.tick(i / 10, stick, Telemetry(i / 10, 0))
        assert cmd.coast and not cmd.pivot and not cmd.roll_speed
        if mode == "raw":
            assert cmd.drag == -1 and cmd.left == cmd.right == 0
    assert not s.tick(1.5, DriverInput(), Telemetry(1.5, 0)).active
    assert s.tick(1.6, stick, Telemetry(1.6, 0)).pivot < 0


def test_moving_on_first_stick_input_and_brake_override():
    s = armed()
    stick = DriverInput(steering=1)
    assert s.tick(0.1, stick, Telemetry(0.1, 0, (0, 20))).coast
    brake = s.tick(0.2, replace(stick, brake=True), Telemetry(0.2, 0, (0, 15)))
    assert brake.brake and not brake.active
    assert not s.tick(0.3, stick, Telemetry(0.3, 0, (0, 0))).active


@pytest.mark.parametrize(
    "interrupt",
    [
        DriverInput(brake=True),
        DriverInput(emergency_stop=True),
        DriverInput(forward=1, reverse=1),
        None,
    ],
)
def test_pivot_safety_overrides(interrupt):
    s = armed()
    pad = DriverInput(steering=1)
    assert s.tick(0.1, pad, Telemetry(0.1, 0)).pivot
    assert not s.tick(0.2, interrupt, Telemetry(0.2, 0)).active
    assert not s.tick(0.3, pad, Telemetry(0.3, 0)).active
    s.tick(0.4, DriverInput(), Telemetry(0.4, 0))
    resumed = s.tick(0.5, pad, Telemetry(0.5, 0))
    assert resumed.active == bool(interrupt and not interrupt.emergency_stop)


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
    for now in (1.4, 1.5, 1.61):
        cmd = session.tick(now, DriverInput(), Telemetry(now, 49, (0, 0)))
    assert not cmd.active
    cmd = session.tick(1.7, DriverInput(sync=True), Telemetry(1.7, 83))
    assert cmd.heading == 277 and not cmd.active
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


def test_raw_pivot_respects_live_limits_without_telemetry():
    s = armed(Config(robot=Robot(mode="raw"), drive=Drive(max_reverse_speed=0.10)))
    stick = DriverInput(steering=1)
    s.tick(0.2, stick, Telemetry())
    assert s.tick(0.3, stick, Telemetry()).pivot == 0.08
    slower = replace(stick, slower=True, tune_reverse=True)
    assert s.tick(0.4, slower, Telemetry()).pivot == pytest.approx(0.05)
    assert s.armed


@pytest.mark.parametrize("mode", ["stabilized", "raw"])
def test_live_speed_and_acceleration_tuning(mode):
    s = armed(Config(robot=Robot(mode=mode)))
    up = DriverInput(forward=1, faster=True, accel_up=True)
    cmd = s.tick(0.11, up, Telemetry(0.11, 0))
    assert cmd.speed == pytest.approx(0.06)
    assert s.drive.requested == pytest.approx(0.30)
    down = DriverInput(reverse=1, slower=True, accel_down=True, tune_reverse=True)
    # A direction change still requires zero despite the tuning input.
    assert s.tick(0.21, down, Telemetry(0.21, 0)).speed == 0
    reverse = s.tick(0.31, DriverInput(reverse=1), Telemetry(0.31, 0))
    assert reverse.speed == pytest.approx(-0.03)
    assert s.drive.requested == pytest.approx(-0.10)
    assert s.drive.limits == pytest.approx((0.30, 0.10))
    assert s.drive.forward.acceleration == pytest.approx(0.60)
    assert s.config.drive.forward_acceleration == 0.5


def test_tuning_bounds():
    drive = DriveControl(Config())
    for _ in range(110):
        drive.tune(DriverInput(faster=True, accel_up=True))
        drive.tune(DriverInput(slower=True, accel_down=True, tune_reverse=True))
    assert drive.limits == (1.0, 1 / 255)
    assert drive.forward.acceleration == 10
    assert drive.reverse.acceleration == 0.01
    drive.tune(DriverInput(slower=True, accel_down=True))
    assert drive.limits == (0.95, 1 / 255)
    assert drive.forward.acceleration == pytest.approx(9.9)
