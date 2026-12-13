import math
from collections import deque

from ..config import Config
from ..control import Motion, Telemetry, angular_error
from .base import Status


class Simulated:
    """Rate-limited yaw follower with a simple linear coast-down for input testing."""

    name = "DRY RUN (simulated)"
    details = "No BLE • simulated yaw"

    def __init__(self, config: Config):
        self.config = config
        self.commands: deque[Motion] = deque(maxlen=1024)
        self.heading = 0.0
        self.speed = 0.0
        self.obstructed = False
        self.last_time: float | None = None
        self.stopped_at: float | None = None

    def receive(self, now: float) -> Status:
        dt = now - self.last_time if self.last_time is not None else 0.0
        self.last_time = now
        if self.commands and self.commands[-1].active and not self.obstructed:
            cmd = self.commands[-1]
            if cmd.coast:
                self.speed = math.copysign(max(0.0, abs(self.speed) - 0.4 * dt), self.speed)
            else:
                self.speed = cmd.speed
            step = dt * self.config.drive.max_turn_rate
            delta = angular_error(cmd.heading, self.heading)
            if self.config.robot.mode == "raw":
                turn = cmd.drag * self.speed if cmd.coast else cmd.left - cmd.right
                delta = turn * step
            elif cmd.pivot:
                step *= min(1.0, abs(cmd.pivot) / self.config.drive.max_pivot_power)
            elif cmd.coast and not self.speed:
                step = 0
            self.heading = (self.heading + max(-step, min(step, delta))) % 360
        else:
            self.speed = 0.0
        yaw = angular_error(self.heading, 0) * self.config.robot.yaw_sign
        velocity = None
        if self.config.robot.mode == "stabilized" and self.config.robot.velocity:
            angle = math.radians(self.heading)
            velocity = (self.speed * 200 * math.sin(angle), self.speed * 200 * math.cos(angle))
        stopped_at, self.stopped_at = self.stopped_at, None
        return Status(Telemetry(now, yaw, velocity), 0.0, stopped_at)

    def submit(self, now: float, motion: Motion | None) -> None:
        if motion is not None:
            self.commands.append(motion)
            if not motion.active:
                self.stopped_at = now

    def close(self) -> None:
        self.commands.append(Motion(heading=self.heading))
