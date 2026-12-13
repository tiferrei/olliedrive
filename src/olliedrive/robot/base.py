from dataclasses import dataclass
from typing import Protocol

from ..config import Config
from ..control import Motion, Telemetry


@dataclass(frozen=True, slots=True)
class Status:
    telemetry: Telemetry = Telemetry()
    latency_ms: float | None = None
    stopped_at: float | None = None


class Link(Protocol):
    name: str
    details: str

    def receive(self, now: float) -> Status | None: ...
    def submit(self, now: float, motion: Motion | None) -> None: ...
    def close(self) -> None: ...


class Scheduler:
    """One request in flight; ordinary updates coalesce, stops are latched.

    None is an IPC heartbeat/telemetry read, never a motion refresh.
    """

    def __init__(self, config: Config, link: Link):
        self.link = link
        self.config = config
        self.telemetry = Telemetry()
        self.last = Motion()
        self.latency_ms: float | None = None
        self.sent_at = -float("inf")
        self.next_send = 0.0
        self.stopping = False
        self.pending_brake = False
        self.stopped_at: float | None = None
        self.busy_since: float | None = None

    def update(self, now: float) -> None:
        if (
            self.busy_since is not None
            and now - self.busy_since >= self.config.timing.watchdog_ms / 1000
        ):
            raise TimeoutError("robot worker missed response deadline")
        status = self.link.receive(now)
        if status is None:
            return
        self.busy_since = None
        self.telemetry = status.telemetry
        if status.latency_ms is not None:
            self.latency_ms = status.latency_ms
        if status.stopped_at is not None:
            self.stopped_at = status.stopped_at
        if self.stopped_at is not None and (
            self.config.robot.mode == "raw" or self.telemetry.at > self.stopped_at
        ):
            self.stopping = False
            self.stopped_at = None

    def send(self, now: float, desired: Motion) -> None:
        raw = self.config.robot.mode == "raw"
        if raw and desired.brake and not self.last.brake:
            self.pending_brake = True
        # Pivot power is separate from travel speed. Switching either
        # direction or motion type requires an acknowledged stop.
        continuing = self.last.travel * desired.travel > 0 or self.last.pivot * desired.pivot > 0
        if self.last.active and not continuing:
            self.stopping = True
        if self.busy_since is not None:
            return
        period = 1 / self.config.timing.command_hz
        keepalive = self.config.robot.motion_timeout_ms / 2000
        outgoing = None
        if self.pending_brake:
            outgoing = Motion(brake=True)
            self.pending_brake = False
        elif raw and self.last.brake and not desired.brake:
            outgoing = Motion()
        elif self.stopping:
            if self.last.active:
                outgoing = Motion(heading=desired.heading)
        elif self.last.speed and desired.coast:
            # Cut propulsion immediately, without sending a braking stop.
            outgoing = desired
        elif (
            desired.active
            and now >= self.next_send
            and (desired != self.last or now - self.sent_at >= keepalive)
        ):
            outgoing = desired
        self.link.submit(now, outgoing)
        self.busy_since = now
        if outgoing is not None:
            self.last = outgoing
            self.sent_at = now
            # Carry small sampling jitter without sending catch-up bursts.
            due = self.next_send if 0 <= now - self.next_send < period / 2 else now
            self.next_send = max(now + 0.060, due + period)
