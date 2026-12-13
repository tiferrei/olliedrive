"""Render immutable text snapshots off the input thread."""

import sys
from threading import Event, Thread

from rich.console import Console
from rich.live import Live
from rich.panel import Panel
from rich.text import Text

from .control import DriverInput, Motion, angular_error
from .robot.base import Scheduler
from .safety import Session


def snapshot(
    session: Session,
    scheduler: Scheduler,
    controller: str,
    pad: DriverInput | None,
    command: Motion,
    hz: float,
    monitor: bool,
) -> str:
    telemetry = scheduler.telemetry
    link = scheduler.link
    mode = session.config.robot.mode
    yaw = "—" if telemetry.yaw is None else f"{telemetry.yaw:+.1f}°"
    velocity = (
        "—"
        if telemetry.velocity is None
        else f"{telemetry.velocity[0]:.1f}, {telemetry.velocity[1]:.1f}"
    )
    latency = scheduler.latency_ms
    latency_text = "—" if latency is None else f"{latency:.1f} ms"
    lines = [f"{link.name} • connected • {link.details}"]
    if not monitor:
        p = pad or DriverInput()
        fwd, rev = session.drive.limits
        speed = command.roll_speed if mode == "stabilized" else command.speed
        tuning = session.drive.reverse if p.tune_reverse else session.drive.forward
        lines.extend(
            [
                f"{controller} • {'connected' if pad else 'offline'}",
                f"{mode} • {'ARMED' if session.armed else 'DISARMED'} • {session.state.name}",
                f"R2 {p.forward:5.1%}   L2 {p.reverse:5.1%}   L1 {int(p.brake)}   steer {p.steering:+.2f}",
                f"Request {session.drive.requested:+.3f}   command {speed:+.3f}   limits +{fwd:.2f} / -{rev:.2f}",
                f"Tune {'reverse' if p.tune_reverse else 'forward'}   ↑↓ top speed {tuning.limit:.1%}   ←→ acceleration {tuning.acceleration:.2f}/s",
            ]
        )
        if command.coast:
            direction = "forward" if command.coast > 0 else "backward"
            lines.append(f"Coasting {direction} • stick steers • L1 brakes")
        elif command.pivot:
            direction = "right" if command.pivot > 0 else "left"
            lines.append(
                f"Pivot {direction} • power {abs(command.pivot):.1%} • centre stick to stop"
            )
        else:
            lines.append("Stick steers while rolling • pivots at rest • L1 brakes")
        if mode == "raw":
            lines.append(f"Left {command.left:+.3f}   right {command.right:+.3f}")
        else:
            lines.append(
                f"Target {command.heading:.1f}°   facing {session.facing:.1f}°   error {angular_error(command.heading, session.facing):+.1f}°"
            )
    lines.append(f"Yaw {yaw}   velocity x,y {velocity}   loop {hz:.1f} Hz   BLE {latency_text}")
    lines.append(
        session.warning
        or ("Ctrl-C to exit" if monitor else "Cross arm • Circle stop • Options sleep & quit")
    )
    return "\n".join(lines)


class Dashboard:
    def __init__(self, plain: bool):
        self.plain = plain or not sys.stdout.isatty()
        self.done = Event()
        self.text = ""
        self.thread = Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        if self.plain:
            previous = ""
            while not self.done.wait(0.5):
                if self.text and previous != self.text:
                    previous = self.text
                    print(previous.replace("\n", " | "), flush=True)
            return
        with Live(
            console=Console(), auto_refresh=False, redirect_stdout=False, redirect_stderr=False
        ) as live:
            while not self.done.wait(0.1):
                live.update(
                    Panel(Text(self.text), title="OllieDrive", border_style="cyan"), refresh=True
                )

    def close(self) -> None:
        self.done.set()
        self.thread.join(0.3)
