from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from spherov2.controls import CommandExecuteError
from spherov2.controls.v1 import Packet

from ollie_rc.config import Config
from ollie_rc.config import Robot as Settings
from ollie_rc.control import Motion, Telemetry
from ollie_rc.robot import worker
from ollie_rc.robot.base import Scheduler, Status
from ollie_rc.robot.simulated import Simulated
from ollie_rc.robot.sphero import CheckedOllie, Robot, write_motion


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
        session.close()
        packets.clear()
        write_motion(toy, "stabilized", Motion(60 / 255, 30))
        write_motion(toy, "stabilized", Motion(-40 / 255, 30))
        write_motion(toy, "stabilized", Motion(-40 / 255, 350))
        write_motion(toy, "stabilized", Motion(0, 350))
        write_motion(toy, "raw", Motion(-1, left=-1, right=-0.5))
        write_motion(toy, "raw", Motion())
        assert packets == [
            bytes([2, 48, 60, 0, 30, 1, 0]),
            bytes([2, 48, 40, 0, 210, 1, 1]),
            bytes([2, 48, 40, 0, 170, 1, 1]),
            bytes([2, 48, 0, 1, 94, 0, 0]),
            bytes([2, 51, 2, 255, 2, 128]),
            bytes([2, 51, 0, 0, 0, 0]),
        ]
        error = Packet.Error.unsupported_command
        with pytest.raises(CommandExecuteError):
            write_motion(toy, "stabilized", Motion(0.1, 0))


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
    robot.close()
    toy.set_raw_motors.assert_called_with(0, 0, 0, 0)
    toy.set_stabilization.assert_called_with(True)
    toy.set_persistent_options.assert_not_called()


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
    monkeypatch.setattr("ollie_rc.robot.sphero.discover", lambda _: connection)
    monkeypatch.setattr(worker.signal, "signal", Mock())
    monkeypatch.setattr(worker, "monotonic", lambda: 5)
    pipe = Mock()
    pipe.recv.return_value = (5, Motion(0.1, left=0.1, right=0.1))
    worker.worker(pipe, Config(robot=Settings(mode="raw")), None, "drive")
    toy.set_raw_motors.assert_called_with(0, 0, 0, 0)
    pipe.send.assert_called_with("OSError: lost BLE")
