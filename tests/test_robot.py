from time import monotonic
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest
from spherov2.controls import CommandExecuteError
from spherov2.controls.v1 import Packet

from olliedrive.config import Config
from olliedrive.config import Robot as Settings
from olliedrive.control import DriverInput, Motion, Telemetry
from olliedrive.robot import worker
from olliedrive.robot.base import Scheduler, Status
from olliedrive.robot.simulated import Simulated
from olliedrive.robot.sphero import CheckedOllie, Robot, write_motion
from olliedrive.safety import Session


def test_actual_v1_encoding_and_rejections():
    """Real upstream Ollie driver and packet worker, in-memory GATT endpoint."""
    packets = []
    error = Packet.Error.command_succeeded

    class Adapter:
        def __init__(self, address):
            self.callback = None

        def set_callback(self, uuid, cb):
            self.callback = cb

        def write(self, uuid, payload):
            if uuid == CheckedOllie._send_uuid:
                assert self.callback
                packets.append(bytes(payload[2:4] + payload[6:-1]))
                self.callback(uuid, Packet.Response(error, payload[4], bytearray()).build())

        def close(self):
            pass

    with CheckedOllie(SimpleNamespace(address="fake", name="2B-Test"), Adapter) as toy:
        session = Robot(toy, Config(), "drive")
        session.start()
        session.ping()
        assert bytes([0, 1]) in packets
        assert bytes([2, 52, 1, 244]) in packets  # 500 ms, no persistent flag writes
        assert not any(p[:2] == bytes([2, 53]) for p in packets)
        assert [p for p in packets if p[:2] == bytes([2, 48])] == [bytes([2, 48, 0, 0, 0, 0, 0])]
        with pytest.raises(TimeoutError, match="stale telemetry"):
            session.send(Motion(0.1))
        with pytest.raises(TimeoutError, match="stale telemetry"):
            session.send(Motion(heading=10, pivot=0.5))
        # A newer yaw in the BLE worker must supersede the loop's old target.
        # With facing 350°, right is 140° and left is 200° after wrapping.
        session.telemetry = Telemetry(monotonic(), 10)
        session.send(Motion(heading=20, pivot=20 / 255))
        assert packets[-1] == bytes([2, 48, 20, 0, 140, 1, 1])
        session.send(Motion())
        assert packets[-1] == bytes([2, 48, 0, 1, 94, 0, 0])
        session.telemetry = Telemetry(monotonic(), 10)
        session.send(Motion(heading=40, pivot=-10 / 255))
        assert packets[-1] == bytes([2, 48, 10, 0, 200, 1, 1])
        session.close()
        assert packets[-3] == bytes([2, 48, 0, 1, 94, 0, 0])  # stop at measured facing
        assert packets[-2][:2] == bytes([2, 17])  # disable streaming
        assert packets[-1] == bytes([0, 34, 0, 0, 0, 0, 0])  # normal sleep
        packets.clear()
        write_motion(toy, "stabilized", Motion(60 / 255, 30))
        write_motion(toy, "stabilized", Motion(-40 / 255, 30))
        write_motion(toy, "stabilized", Motion(-40 / 255, 350))
        write_motion(toy, "stabilized", Motion(heading=20, coast=1))
        write_motion(toy, "stabilized", Motion(heading=350, coast=-1))
        write_motion(toy, "stabilized", Motion(0, 350))
        write_motion(toy, "raw", Motion(-1, left=-1, right=-0.5))
        write_motion(toy, "raw", Motion(coast=1, drag=-1))
        write_motion(toy, "raw", Motion(coast=-1, drag=1))
        write_motion(toy, "raw", Motion())
        assert packets == [
            bytes([2, 48, 60, 0, 30, 1, 0]),
            bytes([2, 48, 40, 0, 30, 1, 1]),
            bytes([2, 48, 40, 1, 94, 1, 1]),
            bytes([2, 48, 0, 0, 20, 1, 0]),
            bytes([2, 48, 0, 1, 94, 1, 1]),
            bytes([2, 48, 0, 1, 94, 0, 0]),
            bytes([2, 51, 2, 255, 2, 128]),
            bytes([2, 51, 3, 0, 0, 0]),
            bytes([2, 51, 0, 0, 3, 0]),
            bytes([2, 51, 0, 0, 0, 0]),
        ]
        error = Packet.Error.unsupported_command
        with pytest.raises(CommandExecuteError):
            write_motion(toy, "stabilized", Motion(0.1, 0))


def test_centred_l2_keeps_chassis_heading_through_acceleration():
    session = Session(Config())
    toy = Mock()
    session.tick(0, DriverInput(), Telemetry(0, 0))
    session.tick(0.1, DriverInput(arm=True), Telemetry(0.1, 0))
    speeds = []
    for now in (0.2, 0.3, 0.4, 0.5):
        # External rotation before backing out: yaw +10 means facing 350°.
        motion = session.tick(now, DriverInput(reverse=1), Telemetry(now, 10))
        write_motion(toy, "stabilized", motion)
        speed, heading, mode, reverse = toy.roll.call_args.args
        assert (heading, mode, reverse) == (350, 1, 1)
        speeds.append(speed)
    assert toy.roll.call_count == 4
    assert 0 < speeds[0] < speeds[-1] == round(255 * session.drive.limits[1])
    toy.drive_control.roll_start.assert_not_called()
    coast = session.tick(0.6, DriverInput(), Telemetry(0.6, 10, (20, 0)))
    write_motion(toy, "stabilized", coast)
    toy.roll.assert_called_with(0, 350, 1, 1)
    toy.drive_control.roll_stop.assert_not_called()
    stop = session.tick(0.7, DriverInput(brake=True), Telemetry(0.7, 10))
    write_motion(toy, "stabilized", stop)
    toy.drive_control.roll_stop.assert_called_once_with(350)


def test_raw_setup_stop_and_restoration():
    toy = Mock()
    toy.get_power_state.side_effect = CommandExecuteError
    toy.get_persistent_options.return_value.enable_motion_timeout = True
    robot = Robot(toy, Config(robot=Settings(mode="raw")), "drive")
    robot.start()
    toy.set_stabilization.assert_called_once_with(False)
    robot.send(Motion(0.4, left=0.3, right=0.5))
    toy.set_raw_motors.assert_called_with(1, 76, 1, 128)
    robot.send(Motion(brake=True))
    toy.set_raw_motors.assert_called_with(3, 0, 3, 0)
    toy.set_persistent_options.assert_not_called()
    toy.reset_mock()
    robot.close()
    assert toy.method_calls == [
        call.set_raw_motors(0, 0, 0, 0),
        call.set_stabilization(True),
        call.sleep(0, 0, 0),
    ]


def test_drive_shutdown_attempts_sleep_even_if_stream_cleanup_fails():
    toy = Mock()
    toy.get_power_state.side_effect = CommandExecuteError
    toy.get_persistent_options.side_effect = CommandExecuteError
    robot = Robot(toy, Config(), "drive")
    robot.start()
    toy.sensor_control.disable_all.side_effect = OSError("stream cleanup failed")
    with pytest.raises(OSError, match="stream cleanup failed"):
        robot.close()
    toy.sleep.assert_called_once_with(0, 0, 0)


def test_worker_reports_unacknowledged_sleep_on_quit(monkeypatch):
    toy = Mock()
    toy.get_power_state.side_effect = CommandExecuteError
    toy.get_persistent_options.side_effect = CommandExecuteError
    toy.sleep.side_effect = TimeoutError
    connection = Mock()
    connection.__enter__ = Mock(return_value=toy)
    connection.__exit__ = Mock(return_value=False)
    monkeypatch.setattr("olliedrive.robot.sphero.discover", lambda _: connection)
    monkeypatch.setattr(worker.signal, "signal", Mock())
    pipe = Mock()
    pipe.recv.return_value = None
    worker.worker(pipe, Config(), None, "drive")
    connection.__exit__.assert_called_once()
    assert "did not acknowledge sleep" in pipe.send.call_args.args[0]


def test_brake_pulse_survives_busy_raw_link():
    link = Mock()
    scheduler = Scheduler(Config(robot=Settings(mode="raw")), link)
    scheduler.send(0.0, Motion(0.1, left=0.1, right=0.1))
    scheduler.send(0.01, Motion(brake=True))
    link.receive.return_value = Status()
    scheduler.update(0.05)
    scheduler.send(0.05, Motion())
    link.submit.assert_called_with(0.05, Motion(brake=True))
    link.receive.return_value = Status(stopped_at=0.06)
    scheduler.update(0.07)
    scheduler.send(0.07, Motion())
    link.submit.assert_called_with(0.07, Motion())
    assert not scheduler.stopping


def test_stream_origin_velocity_and_diagnostics():
    toy = Mock()
    toy.get_power_state.side_effect = CommandExecuteError
    toy.get_persistent_options.side_effect = CommandExecuteError
    robot = Robot(toy, Config(), "monitor")
    robot.start()
    listener = toy.sensor_control.add_sensor_data_listener.call_args.args[0]
    listener({"attitude": {"yaw": 120}})
    listener({"attitude": {"yaw": 100}, "velocity": {"x": 1, "y": -3}})
    assert robot.telemetry.facing(-1) == 20
    assert robot.telemetry.velocity == (1, -3)
    with pytest.raises(RuntimeError):
        robot.send(Motion(1))
    robot.close()
    toy.drive_control.roll_start.assert_not_called()
    toy.set_stabilization.assert_not_called()
    toy.set_heading.assert_not_called()
    toy.sensor_control.disable_all.assert_called_once()
    toy.sleep.assert_not_called()


def test_latest_only_and_acknowledged_zero_barrier():
    link = Mock()
    link.receive.return_value = None
    scheduler = Scheduler(Config(), link)
    scheduler.send(1, Motion(0.1))
    scheduler.send(1.04, Motion(0.2))
    scheduler.send(1.08, Motion(0.25))
    link.submit.assert_called_once_with(1, Motion(0.1))
    link.receive.return_value = Status(Telemetry(1.09, 0))
    scheduler.update(1.1)
    scheduler.send(1.1, Motion(0.12))
    link.submit.assert_called_with(1.1, Motion(0.12))
    scheduler.send(1.12, Motion())
    assert scheduler.stopping
    scheduler.update(1.13)
    scheduler.send(1.13, Motion(-0.1))
    link.submit.assert_called_with(1.13, Motion())
    link.receive.return_value = Status(Telemetry(1.13, 0), stopped_at=1.14)
    scheduler.update(1.15)
    assert scheduler.stopping
    scheduler.send(1.15, Motion(-0.1))
    link.submit.assert_called_with(1.15, None)
    link.receive.return_value = Status(Telemetry(1.18, -20))
    scheduler.update(1.21)
    assert not scheduler.stopping
    scheduler.send(1.21, Motion(-0.1, 20))
    link.submit.assert_called_with(1.21, Motion(-0.1, 20))


def test_coast_cuts_power_immediately_without_stop_barrier_and_brake_preempts_it():
    sim = Simulated(Config())
    schedule = Scheduler(Config(), sim)
    schedule.update(0)
    schedule.send(0, Motion(0.25))
    schedule.update(0.03)
    coast = Motion(heading=12, coast=1)
    schedule.send(0.03, coast)
    assert sim.commands[-1] == coast and not schedule.stopping
    schedule.update(0.05)
    assert sim.heading > 0 and sim.speed > 0
    schedule.send(0.05, Motion(brake=True))
    assert schedule.stopping and not sim.commands[-1].active


def test_pivot_is_not_a_stop_and_release_preempts_rate_limit():
    sim = Simulated(Config())
    schedule = Scheduler(Config(), sim)
    schedule.update(0)
    schedule.send(0, Motion(heading=150, pivot=0.08))
    assert sim.commands[-1].pivot
    schedule.update(0.03)
    assert sim.heading > 0 and not schedule.stopping
    schedule.send(0.03, Motion(heading=sim.heading))
    assert schedule.stopping and not sim.commands[-1].active
    schedule.update(0.06)
    assert not schedule.stopping


def test_cadence_keepalive_and_priority_stop():
    sim = Simulated(Config())
    schedule = Scheduler(Config(), sim)
    for i in range(101):
        t = i / 100
        schedule.update(t)
        schedule.send(t, Motion(i / 500))
    assert 14 <= len(sim.commands) <= 16
    count = len(sim.commands)
    for i in range(101, 151):
        t = i / 100
        schedule.update(t)
        schedule.send(t, Motion(0.2))
    assert 1 <= len(sim.commands) - count <= 2
    schedule.update(1.51)
    schedule.send(1.51, Motion())
    assert sim.commands[-1].speed == 0


def test_blocked_worker_and_expired_requests(monkeypatch):
    link = Mock()
    schedule = Scheduler(Config(), link)
    schedule.send(0, Motion(0.1))
    with pytest.raises(TimeoutError):
        schedule.update(0.26)
    pipe = Mock()
    robot = Mock()
    monkeypatch.setattr(worker, "monotonic", lambda: 1)
    pipe.poll.return_value = False
    with pytest.raises(TimeoutError, match="heartbeat"):
        worker.serve(pipe, robot, Config())
    pipe.poll.return_value = True
    pipe.recv.return_value = (0.5, Motion(0.25))
    with pytest.raises(TimeoutError, match="expired"):
        worker.serve(pipe, robot, Config())
    robot.send.assert_not_called()


def test_worker_stops_on_ble_failure(monkeypatch):
    toy = Mock()
    toy.get_power_state.side_effect = CommandExecuteError
    toy.get_persistent_options.side_effect = CommandExecuteError
    toy.set_raw_motors.side_effect = [None, OSError("lost BLE"), None]
    connection = Mock()
    connection.__enter__ = Mock(return_value=toy)
    connection.__exit__ = Mock(return_value=False)
    monkeypatch.setattr("olliedrive.robot.sphero.discover", lambda _: connection)
    monkeypatch.setattr(worker.signal, "signal", Mock())
    monkeypatch.setattr(worker, "monotonic", lambda: 5)
    pipe = Mock()
    pipe.recv.return_value = (5, Motion(0.1, left=0.1, right=0.1))
    worker.worker(pipe, Config(robot=Settings(mode="raw")), None, "drive")
    toy.set_raw_motors.assert_called_with(0, 0, 0, 0)
    pipe.send.assert_called_with("OSError: lost BLE")
