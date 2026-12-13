"""Isolate blocking spherov2 threads and the Bleak event loop from SDL."""

import multiprocessing as mp
import signal
from contextlib import suppress
from multiprocessing.connection import Connection
from time import monotonic
from typing import Any

from ..config import Config
from ..control import Motion
from .base import Status


def serve(pipe: Connection, robot: Any, config: Config) -> None:
    timeout = config.timing.watchdog_ms / 1000
    deadline = monotonic() + timeout
    last_contact = monotonic()
    while True:
        if not pipe.poll(max(0.0, deadline - monotonic())):
            raise TimeoutError("control heartbeat expired")
        message = pipe.recv()
        if message is None:
            return
        sent, motion = message
        start = monotonic()
        if start >= deadline or start - sent >= timeout:
            raise TimeoutError("expired control request")
        deadline = sent + timeout
        latency = stopped_at = None
        if motion is not None:
            robot.send(motion)
            last_contact = monotonic()
            latency = (last_contact - start) * 1000
            if not motion.active:
                stopped_at = last_contact
        elif start - max(last_contact, robot.telemetry.at) >= 1.0:
            robot.ping()
            last_contact = monotonic()
        pipe.send(Status(robot.telemetry, latency, stopped_at))


def worker(pipe: Connection, config: Config, name: str | None, action: str) -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    try:
        from .sphero import Robot, discover

        with discover(name) as toy:
            robot = Robot(toy, config, action)
            try:
                details = robot.start()
                pipe.send((toy.name, details))
                serve(pipe, robot, config)
            finally:
                robot.close()
        pipe.send("closed")
    except Exception as exc:
        with suppress(OSError):
            pipe.send(f"{type(exc).__name__}: {exc}")
    finally:
        pipe.close()


class Physical:
    def __init__(self, config: Config, name: str | None, action: str):
        ctx = mp.get_context("spawn")
        self.pipe, child = ctx.Pipe()
        self.process = ctx.Process(target=worker, args=(child, config, name, action), daemon=True)
        self.process.start()
        child.close()
        try:
            if not self.pipe.poll(25):
                raise TimeoutError("Ollie connection timed out")
            self.name, self.details = self._read()
        except BaseException:
            self._finish()
            raise

    def _read(self) -> Any:
        try:
            message = self.pipe.recv()
        except EOFError as exc:
            raise ConnectionError("Ollie worker disconnected") from exc
        if isinstance(message, str):
            raise ConnectionError(message)
        return message

    def receive(self, now: float) -> Status | None:
        try:
            return self._read() if self.pipe.poll() else None
        except (OSError, EOFError):
            self._finish()
            raise

    def submit(self, now: float, motion: Motion | None) -> None:
        self.pipe.send((now, motion))

    def _finish(self) -> None:
        self.pipe.close()
        self.process.join(0.5)
        if self.process.is_alive():
            self.process.kill()
            self.process.join(0.5)

    def close(self) -> None:
        if self.pipe.closed:
            return
        try:
            self.pipe.send(None)
            deadline = monotonic() + 2.0
            while self.pipe.poll(max(0.0, deadline - monotonic())):
                message = self.pipe.recv()
                if isinstance(message, str):
                    if message != "closed":
                        raise ConnectionError(message)
                    return
            raise TimeoutError("shutdown timed out; stop unconfirmed")
        finally:
            self._finish()
