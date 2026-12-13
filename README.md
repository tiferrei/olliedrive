# OllieDrive

Drive a Sphero Ollie with a DualShock 4 controller over Bluetooth.

**R2 drives forward, L2 backs up, the left stick steers and L1 brakes.**
Both triggers are proportional. With the triggers released, the stick steers
while coasting and pivots at rest. Steering is relative to Ollie's current
facing, so you don't need a phone or an external aiming reference.

> **Hardware status:** Control logic, simulated driving and v1.2 packet
> encoding have been tested without a robot. Physical reverse, yaw sign,
> motor polarity, stopping distance and disconnect behaviour are **unverified**.
> A host watchdog cannot stop a robot over a broken link. Start with dry-run
> and follow the [supervised hardware checks](HARDWARE.md) before normal driving.

## Quick start

Install [uv](https://docs.astral.sh/uv/getting-started/installation/). From a checkout:

```sh
uv sync --locked --python 3.12
uv run olliedrive controllers
uv run olliedrive drive --dry-run
```

Dry-run uses a real controller and a recording simulator. It never scans for
or opens a BLE robot, even with `--robot`. Keep the controller neutral, then
press **Cross**. Check the dashboard, try both triggers, then press **Circle**.
The simulator approximates yaw and coast-down; it cannot predict grip, speed or stopping distance.

For a real session, charge and wake Ollie, close other Sphero apps and keep
the robot stationary during startup. The program scans for `2B-` devices and
opens the BLE connection itself. No OS pairing of Ollie is needed.

```sh
uv run olliedrive scan
uv run olliedrive info
uv run olliedrive monitor
# After completing the low-power checks:
uv run olliedrive drive
```

`monitor` streams sensors without issuing driving commands. Exit with Ctrl-C.
After installation, `.venv/bin/olliedrive` or `uv run --offline --locked olliedrive`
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
| Left stick X with R2 or L2 | Steer while driving; centring holds the target |
| Left stick X alone, rolling | Steer through the coast without applying throttle |
| Left stick X alone, stopped | Pivot left or right; centre the stick to stop pivoting |
| L1 | Brake immediately; release L1 and both triggers and centre the stick to resume |
| Square | Resynchronise the local heading when stationary in stabilised mode |
| D-pad ↑ / ↓ | Raise / lower top speed by 5 percentage points |
| D-pad → / ← | Raise / lower acceleration by 0.10 command units/s |
| Hold R1 + D-pad | Tune reverse instead of forward |
| Options | Stop, put Ollie to sleep and exit |

Each tap changes one step, even while driving. The dashboard shows the selected
direction's tuning and both speed limits. For example, three taps up and
three right change the default forward settings
from 25% and 0.50/s to 40% and 0.80/s. Changes last until exit. To keep them,
set `max_forward_speed` and `forward_acceleration` in `[drive]` (or the
corresponding reverse settings). Speed is bounded to 1/255…1 and acceleration
to 0.01…10/s.

Left stick Y is unused. Pressing both triggers beyond their dead zones stops
motion until you release both and centre the stick. Reducing trigger pressure
ramps speed down. A direct change of direction ramps to zero before reversing.
Reverse steering defaults to opposite body yaw, like a car.

### Coasting and tight spaces

**Release R2 or L2 to coast.** The dashboard shows **COASTING**. You can
keep steering, or start a turn after lifting off. Steering retains the last
travel direction, including reverse. Squeeze the same trigger to resume
driving. **L1 brakes immediately**, including during a coast.

In stabilised mode OllieDrive sends `GO` with zero speed and a changing heading.
How much steering and momentum this preserves depends on the firmware and
surface. After release, the controller waits for velocity samples at or below
5 cm/s for 200 ms before treating Ollie as stopped. **If you keep steering
through the stop, Ollie will pivot.** Centre the stick to finish the turn
without pivoting. At rest, push the stick further for more pivot power.

Without velocity data (including raw mode), the controller allows at least
0.8 s for coasting and requires the stick to be centred afterwards. Once
Ollie has stopped, move the stick again to pivot.

Switching between driving and pivoting, reversing travel or changing pivot
direction requires a stop acknowledgement and, in stabilised mode, a newer
attitude sample. An acknowledgement is not proof of a physical stop.

In stabilised mode a pivot is a **powered turn**, so allow room
for some travel. It uses the old reverse turnaround with a target 150° to
the selected side of the latest measured facing. This avoids the left/right
tie at 180°. The target moves with the chassis while held; it is not a fixed
150° turn. Raw mode uses equal and opposite wheel power. Both ramp up to
`max_pivot_power` (8% by default), capped by both live speed limits.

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
  both powers scale together at saturation. While coasting, both motors are
  off until 50% conditioned steering, when the inside wheel brakes and the
  outside wheel freewheels. L1 brakes both. The chassis may wobble or rotate.
  Shutdown requests zero power before restoring stabilisation.

To change modes, stop, disarm, exit and start a new session with the robot
stationary. There is no automatic fallback or live mode switch.

## Commands and configuration

```sh
uv run olliedrive doctor
uv run olliedrive drive --robot 2B-1234 --controller 0
uv run olliedrive drive --max-forward-speed 0.10 --max-reverse-speed 0.08
uv run olliedrive drive --mode raw --dry-run
uv run olliedrive drive --config config.example.toml --no-dashboard
uv run olliedrive drive --help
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
x/y pair scaled by `spherov2` (nominally cm/s). Its magnitude helps distinguish
coasting from rest.
`--no-dashboard` or redirected stdout uses periodic text suitable for SSH.

No file is required. `drive`, `monitor` and `info` read
`$XDG_CONFIG_HOME/olliedrive/config.toml` (default
`~/.config/olliedrive/config.toml`) or the file selected with `--config`.
If neither is present, OllieDrive checks the previous `ollie-rc/config.toml`
location under the same config root.
CLI settings override TOML, which overrides defaults. See
[config.example.toml](config.example.toml) for every parameter and unit.
Unknown keys, duplicate bindings, invalid ranges and inconsistent rates fail
before connecting.

- If using an older config, remove `precision` from `[mapping]` and the
  `precision_*` keys from `[drive]`. Triangle is now unassigned.
- Speeds are fractions of 255, not physical velocities. Acceleration and deceleration
  are normalised command units/s. Begin with small limits.
- Each axis is rescaled continuously outside its dead zone and raised to its
  exponent. Increase a dead zone for drift, or an exponent for finer low-end
  control. SDL controller triggers span 0…32767; sticks span −32768…32767.
- For rolling turns, `max_turn_rate` is in degrees/s and `max_heading_error`
  bounds the target in degrees. Powered pivots use the separate 150° target.
  `high_speed_reduction` reduces steering as absolute speed rises.
  `low_speed_assist` (0–1) strengthens partial steering and raw differential
  mixing at low speed, fading out at 20% of full command. Set it to 0 for
  the original response. `steering_gain` controls differential mixing in raw mode.
- Bindings use SDL button positions (`A/B/X/Y` = Cross/Circle/Square/Triangle),
  not joystick indices. Swap both entries when remapping. Start with the OS
  mapping shown by `controllers`. SDL also accepts `SDL_GAMECONTROLLERCONFIG`
  for nonstandard devices.

## Safety and upstream limitations

The controller starts disarmed. Polling/attachment failure, stale required yaw,
Circle, watchdog expiry or a communication fault cancels propulsion. Stationary
controls need not generate events. Exiting `drive` with Options, Ctrl-C or
SIGTERM requests a stop, disables streaming or restores raw-mode stabilisation,
then requests normal sleep before disconnecting. Wake Ollie for the next drive.
Use Circle to stop and disarm while staying connected. A lost BLE session must
be restarted manually.
Check that the robot actually stopped before approaching it.

The implementation uses [spherov2 0.12.1](https://pypi.org/project/spherov2/),
including its scanner, Bleak adapter, v1.2 packet handling and sensor controls:

- [V1 `roll_start`](https://github.com/artificial-intelligence-class/spherov2.py/blob/main/spherov2/controls/v1.py)
  adds 180° for negative speed. This produced left/right turnarounds on a
  physical Ollie even with the stick centred. For reverse, OllieDrive calls
  `toy.roll` with the **unshifted** facing, speed magnitude, `GO` and
  `ReverseFlags.ON`. Packet tests verify the encoding, not firmware support.
  **Test L2 with wheels clear first**: if the flag is ignored, the wheels
  may run forward. Stop and switch to a separate `--mode raw` session to
  test direct motor reverse. Stick-only pivots deliberately offset the roll
  heading for a turnaround. Stops use `roll_stop`.
- [SpheroEduAPI](https://github.com/artificial-intelligence-class/spherov2.py/blob/main/spherov2/sphero_edu.py)
  refreshes nonzero output every 800 ms and its timed `roll()` adds a separate
  reverse adjustment. OllieDrive bypasses that layer. The upstream packet sender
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
  OllieDrive reports the enable bit if readable and does not rewrite option flags.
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
