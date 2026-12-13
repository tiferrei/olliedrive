# Ollie RC

Drive a Sphero Ollie like an RC car with a DualShock 4. **R2 drives forward,
L2 backs up, the left stick steers and L1 brakes.** Steering changes the
robot's intended facing over time. No phone, operator position, compass or
external aiming reference is involved.

> **Hardware status:** Control logic, simulated driving and v1.2 packet
> encoding have been tested without a robot. Physical reverse, yaw sign,
> motor polarity, stopping distance and disconnect behaviour are **unverified**.
> A host watchdog cannot stop a robot over a broken link. Start with dry-run
> and follow the [supervised hardware checks](HARDWARE.md) before normal driving.

## Quick start

Install [uv](https://docs.astral.sh/uv/getting-started/installation/). From a checkout:

```sh
uv sync --locked --python 3.12
uv run ollie-rc controllers
uv run ollie-rc drive --dry-run
```

Dry-run uses a real controller and a recording simulator. It never scans for
or opens a BLE robot, even with `--robot`. Keep the controller neutral, then
press **Cross**. Check the dashboard, try both triggers, then press **Circle**.
The simulator approximates yaw; it cannot predict grip, speed or stopping distance.

For a real session, charge and wake Ollie, close other Sphero apps and keep
the robot stationary during startup. The program scans for `2B-` devices and
opens the BLE connection itself. No OS pairing of Ollie is needed.

```sh
uv run ollie-rc scan
uv run ollie-rc info
uv run ollie-rc monitor
# After completing the low-power checks:
uv run ollie-rc drive
```

`monitor` streams sensors without issuing driving commands. Exit with Ctrl-C.
After installation, `.venv/bin/ollie-rc` or `uv run --offline --locked ollie-rc`
works offline. No external service is used.

### Controller and Bluetooth setup

- **USB:** connect the DS4 with a data-capable micro-USB cable. No pairing is
  necessary. Leave Bluetooth enabled for Ollie.
- **Wireless:** hold Share + PS until the light flashes rapidly. On macOS,
  choose **Wireless Controller** in System Settings → Bluetooth. On Linux,
  use the desktop Bluetooth panel or `bluetoothctl` (`power on`, `scan on`,
  `pair ADDRESS`, `trust ADDRESS`, `connect ADDRESS`). Pair with the OS once.
- **macOS / Apple Silicon:** allow the terminal or IDE running Python under
  System Settings → Privacy & Security → Bluetooth. Restart it after changing
  permissions. Use a native arm64 Python 3.12 environment.
- **Linux / Raspberry Pi:** use a BLE-capable adapter, BlueZ, a running
  `bluetoothd`, system D-Bus and access to controller input devices.
  On NixOS enable `hardware.bluetooth.enable = true;` and power on the
  adapter. A 64-bit Pi OS is preferred for wheel availability. A development
  shell cannot provide access to hardware missing from a VM or container.

## Controls

| DS4 | Action |
| --- | --- |
| Cross | Arm on a new press with triggers and L1 released and steering centred |
| Circle | Stop immediately and disarm; Cross is required to rearm |
| R2 / L2 | Proportional forward / reverse while held |
| Left stick X | Continuous left / right steering; centred holds the target |
| L1 | Brake immediately; release L1 and both triggers to resume |
| Triangle | Toggle precision limits |
| Square | Resynchronise the local heading when stationary in stabilised mode |
| D-pad up / down | Adjust this session's forward limit by 0.05, up to 1.0 |
| Options | Stop and exit |

Left stick Y and R1 are unused. Steering alone cannot command movement.
The two triggers are sampled independently. Pressing both beyond their dead
zones stops propulsion and locks it out until **both** are released. Releasing
both also stops a normal drive immediately. Reducing trigger pressure ramps
speed down. A direct change of direction ramps to zero, waits for a stop
acknowledgement and, in stabilised mode, a newer attitude sample, then ramps
in the other direction. An acknowledgement is not proof of a physical stop.
Reverse steering defaults to opposite body yaw, like a car.

### Modes

- **`stabilized` (default):** at connection the application briefly disables
  stabilisation, sets the current direction as firmware heading zero, restores
  stabilisation and samples the yaw origin. Keep Ollie still until yaw appears.
  Facing is `yaw_sign × (yaw − initial_yaw)` modulo 360°. The default sign
  assumes positive measured yaw is counterclockwise; verify on your firmware.
  The controller integrates stick input over monotonic elapsed time, limits
  the shortest angular error and reanchors at rest. Reversing after an
  obstruction therefore starts from measured facing, not an old turn target.
- **`raw` (experimental):** disables stabilisation and mixes signed wheel
  power. The outside wheel can exceed the base speed limit while steering;
  both powers scale together at saturation. L1 requests the v1 motor brake;
  normal release requests both motors off. The chassis may wobble or rotate.
  Shutdown requests zero power before restoring stabilisation.

To change modes, stop, disarm, exit and start a new session with the robot
stationary. There is no automatic fallback or live mode switch.

## Commands and configuration

```sh
uv run ollie-rc doctor
uv run ollie-rc drive --robot 2B-1234 --controller 0
uv run ollie-rc drive --max-forward-speed 0.10 --max-reverse-speed 0.08
uv run ollie-rc drive --mode raw --dry-run
uv run ollie-rc drive --config config.example.toml --no-dashboard
uv run ollie-rc drive --help
```

`doctor` reports Python, package and SDL versions, controller mappings and BLE
scan results. `info` reads firmware, battery and the timeout flag where
available. `--robot NAME` selects an exact advertisement name for `drive`,
`monitor` or `info`. Use the current index printed by `controllers` for
`--controller`; it can change after hotplug. With multiple devices, select
explicitly. Reconnection always requires intentional arming.

The dashboard shows conditioned inputs, limits, requested and commanded
speeds, mode, arm state, heading or wheel outputs, last sensor values, loop
frequency and motion command round-trip latency. Velocity is the optional
x/y pair scaled by `spherov2` (nominally cm/s); it is diagnostic only.
`--no-dashboard` or redirected stdout uses periodic text suitable for SSH.

No file is required. `drive`, `monitor` and `info` read
`$XDG_CONFIG_HOME/ollie-rc/config.toml` (default
`~/.config/ollie-rc/config.toml`) or the file selected with `--config`.
CLI settings override TOML, which overrides defaults. See
[config.example.toml](config.example.toml) for every parameter and unit.
Unknown keys, duplicate bindings, invalid ranges and inconsistent rates fail
before connecting.

- Speeds are fractions of 255, not physical velocities. Precision mode caps
  each direction at the lower of the two limits. Acceleration and deceleration
  are normalised command units/s. Begin with small limits.
- Each axis is rescaled continuously outside its dead zone and raised to its
  exponent. Increase a dead zone for drift, or an exponent for finer low-end
  control. SDL controller triggers span 0…32767; sticks span −32768…32767.
- `max_turn_rate` is in degrees/s; `max_heading_error` bounds the target in
  degrees. `high_speed_reduction` reduces steering as absolute speed rises.
  `steering_gain` controls differential mixing in raw mode.
- Bindings use SDL button positions (`A/B/X/Y` = Cross/Circle/Square/Triangle),
  not joystick indices. Swap both entries when remapping. Start with the OS
  mapping shown by `controllers`. SDL also accepts `SDL_GAMECONTROLLERCONFIG`
  for nonstandard devices.

## Safety and upstream limitations

The controller starts disarmed. Polling/attachment failure, stale required yaw,
Circle, watchdog expiry or a communication fault cancels propulsion. Stationary
controls need not generate events. Application exit, SIGINT, SIGTERM and
exceptions request a stop. A lost BLE session must be restarted manually.
Check that the robot actually stopped before approaching it.

The implementation uses [spherov2 0.12.1](https://pypi.org/project/spherov2/),
including its scanner, Bleak adapter, v1.2 packet handling and sensor controls:

- [V1 `roll_start`](https://github.com/artificial-intelligence-class/spherov2.py/blob/main/spherov2/controls/v1.py)
  accepts signed speed and physical heading together. It adds 180° **once**
  and sets `ReverseFlags.ON` for negative speed. The target facing in Ollie RC
  never receives this offset. Zero uses `roll_stop`, not a calibration turn.
- [SpheroEduAPI](https://github.com/artificial-intelligence-class/spherov2.py/blob/main/spherov2/sphero_edu.py)
  refreshes nonzero output every 800 ms and its timed `roll()` adds a separate
  reverse adjustment. Ollie RC bypasses that layer. The upstream packet sender
  waits 60 ms between commands; default control and command rates are 30 and
  15 Hz. Ordinary updates coalesce; stops take priority over rate limiting.
- The BLE process checks response codes and shortens the upstream 10 s
  response wait. It owns one outstanding application request and monitors
  the host heartbeat. Blocking BLE writes can still delay or prevent a stop.
  The parent bounds shutdown even if upstream threads hang.
- The app requests a 500 ms motion timeout by default. The
  [legacy command definitions](https://github.com/orbotix/sphero.js/blob/master/lib/devices/sphero.js)
  describe a separate persistent enable bit and a temporary disconnect flag.
  The latter's semantics differ from the Python library's options model.
  Ollie RC reports the enable bit if readable and does not rewrite option flags.
  **A successful timeout request does not establish that either mode will
  stop on host failure or BLE loss.** No firmware update or factory reset is run.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| No controller / unmapped | Try USB, check OS recognition, input permissions and `controllers`; close software intercepting the pad. |
| Ollie missing | Check charge, wake it, move closer, disconnect other apps and run `doctor` and `scan`. A BlueZ service error means system Bluetooth access is missing. |
| Won't arm | Release both triggers and L1, centre the stick and press Cross again after fresh yaw arrives. Check dead zones in dry-run. |
| No yaw / stream fails | Run `monitor`, try `velocity = false` in `[robot]`, then reconnect. Stabilised mode requires attitude data. |
| Turns unexpectedly | Stop with Circle. Verify the yaw sign, stationary origin and actual native reverse before continuing. |
| BLE timeouts | Reduce `command_hz`, check signal and competing Bluetooth clients. Inspect latency before adjusting any timeout. |

## Development

```sh
nix develop                       # or direnv allow
uv sync --locked
uv run ruff format --check
uv run ruff check
uv run basedpyright
uv run pytest -q
uv build
nix fmt
nix flake check
```

The flake supplies Python 3.12, uv, Ruff, basedpyright, pytest and Linux
runtime libraries. CI runs hardware-free checks on Linux and macOS.
`control.py` and `safety.py` are independent of SDL and BLE; another input
source can provide `DriverInput`. Tests use fake clocks, simulated motion and
an in-memory GATT endpoint with the actual upstream packet worker.
