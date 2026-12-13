from collections import deque

from ..config import Config
from ..control import Motion, Telemetry, angular_error
from .base import Status


class Simulated:
    """Simple rate-limited yaw follower; deliberately no model of traction."""

    name = "DRY RUN (simulated)"
    details = "No BLE • simulated yaw"

    def __init__(self, config: Config):
        self.config = config
        self.commands: deque[Motion] = deque(maxlen=1024)
        self.heading = 0.0
        self.obstructed = False
        self.last_time: float | None = None
        self.stopped_at: float | None = None

    def receive(self, now: float) -> Status:
        dt = now - self.last_time if self.last_time is not None else 0.0
        self.last_time = now
        if self.commands and self.commands[-1].speed and not self.obstructed:
            cmd = self.commands[-1]
            step = dt * self.config.drive.max_turn_rate
            delta = angular_error(cmd.heading, self.heading)
            if self.config.robot.mode == "raw":
                delta = (cmd.left - cmd.right) * step
            self.heading = (self.heading + max(-step, min(step, delta))) % 360
        yaw = angular_error(self.heading, 0) * self.config.robot.yaw_sign
        stopped_at, self.stopped_at = self.stopped_at, None
        return Status(Telemetry(now, yaw), 0.0, stopped_at)

    def submit(self, now: float, motion: Motion | None) -> None:
        if motion is not None:
            self.commands.append(motion)
            if not motion.speed:
                self.stopped_at = now

    def close(self) -> None:
        self.commands.append(Motion(heading=self.heading))
