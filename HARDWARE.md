# OllieDrive hardware validation

**Status: pending physical validation.** These are operator instructions,
not results. No automated test initiates real motion.

Record the OS, DS4 connection type, Ollie model and firmware, battery,
configuration, observed yaw direction, latency and each result. Mark a check
unknown if it cannot be run safely. Repeat for each firmware and driving mode
you intend to use.

Start with a charged robot, a stable restraint with both wheels clear where
appropriate, and a clear enclosed floor area for tracking tests. Keep hands,
hair and cables away from wheels. Keep the operator at the controls. Use
Circle to abort while connected. For link-loss tests use **independent physical
containment** and have a way to halt the test if commands persist. Skip them
if those conditions cannot be met. Never rely on the host to stop an
unreachable robot.

## No propulsion

1. **Controller.** Run `uv run olliedrive controllers`, then
   `uv run olliedrive drive --dry-run`. Check neutral, full and partial R2/L2,
   left/right stick extremes, L1, Cross, Circle, Square, D-pad and
   Options. Check each D-pad tap adjusts speed (up/down) or acceleration
   (right/left) once, and holding R1 targets reverse only. Check held Cross
   at reconnect does not arm. Repeat on USB and Bluetooth.
2. **Discovery.** Run `uv run olliedrive doctor`, `uv run olliedrive scan` and
   `uv run olliedrive info`. Confirm the correct `2B-` name. Record the firmware,
   voltage and timeout flag or their absence.
3. **Streaming.** Run `uv run olliedrive monitor`. Gently rotate the stationary
   chassis by hand and verify fresh yaw, wraparound and optional velocity.
   Exit with Ctrl-C. Do not use a drifting velocity estimate as proof of rest.
4. **Heading convention.** Start the low-limit session below with the robot
   still and disarmed. Confirm the initial facing is near zero. Turn it
   clockwise by hand about 30°. Facing should increase by about 30°.
   If measured yaw increases clockwise, set `[robot] yaw_sign = 1` in TOML
   and restart. Check Square at rest and confirm no motion. Verify the
   firmware roll frame against this prediction in steps 5 and 10.

```sh
uv run olliedrive drive --max-forward-speed 0.05 --max-reverse-speed 0.04 --max-turn-rate 35
```

## Motion — explicit operator participation only

Use a new Cross press with controls neutral. Start each unfamiliar test at
minimum pressure. If power is below the motor dead band, increase limits in
small steps only after checking direction and stop behaviour. Disarm before
moving the robot between the restraint and floor. Stop if the robot turns
unexpectedly, oscillates, loses telemetry or fails to stop.

5. **Forward.** Briefly squeeze R2 with steering centred; check wheel direction
   and release. Check short straight movement from the robot's new facing.
6. **Proportional R2.** Compare commanded speed and response at several trigger
   positions. Full pressure must respect the selected limit.
7. **Reverse.** With both wheels clear, compare a brief centred L2 press
   from rest with R2. Both wheels must turn opposite to forward. If they
   run forward or oppose each other, release L2, disarm and skip floor
   reverse tests. Record the firmware and result; the reverse flag may be
   unsupported. Test raw mode separately, starting with wheels clear.
8. **Proportional L2.** Repeat incremental pressure checks against the lower limit.
9. **Native reverse.** On the floor note the front orientation. Confirm L2
   backs straight up without a half-turn. Packet tests alone cannot prove this.
10. **Forward steering.** Check both steering directions, small and sustained
    deflections, and actual yaw versus intended heading. Right should turn
    continuously right; changing operator position should have no effect.
11. **Reverse steering.** The same right input should turn the body left when
    reversing with default settings. Confirm left mirrors right.
12. **Straight tracking and pivots.** Release steering while driving. Check
    target retention, then release the trigger. From rest in a clear area,
    move the stick gently left or right with no trigger. Check **PIVOTING**
    turns to the selected side, power increases with deflection and centring
    stops motion. Record drift: the stabilised pivot uses a powered reverse
    roll. Confirm L1 interrupts a pivot and releasing L1 with the stick held
    does not restart it. Centre the stick before resuming.
13. **Transitions.** Change triggers without overlapping in each direction.
    Observe deceleration, zero and opposite acceleration. Check for wheel
    shock, coasting and excessive delay. A command stop may precede physical rest.
    With either trigger held, full steering should give a driving arc. Release
    the trigger while steering. Confirm **COASTING** keeps the arc with zero
    speed demand. Try steering after lifting off, then reapplying the same
    trigger. Compare coast distance with L1 braking. Record any abrupt stop
    or loss of steering with zero-speed `GO`.
    With velocity available, hold steering until rest and verify **PIVOTING**
    starts only after settling (≤5 cm/s for 200 ms). Repeat with the stick
    centred before rest and verify no pivot. Without velocity, check a held
    turn never starts a pivot; centre the stick after stopping and try again.
14. **Obstruction.** Approach a soft barrier slowly, stop, and back straight
    away. Repeat after a small deflection. Verify the target follows actual
    facing instead of the previous unreachable target. Do not hold stalled motors.
15. **Conflict.** Hold both triggers briefly; check zero output. Release one:
    motion must remain locked out until both are released and steering is centred.
16. **Brake.** While moving slowly, press L1 without releasing the accelerator.
    Check immediate stop request, no reversal and no steering integration.
    Release L1 first; propulsion must wait for neutral. Check Circle disarms.
17. **Release.** Test each trigger independently with the stick centred.
    Measure coast distance and check that commanded speed drops to zero on release.
18. **Raw comparison.** Stop, disarm, exit and restart with `--mode raw` and
    the same low limits. With wheels clear, verify left/right polarity, brake,
    mixing and zero power. Repeat floor tests only if stable. Check coasting
    at half or more conditioned steering brakes only the inside wheel. Exit and confirm
    stabilisation returns on a new stabilised session.
19. **Quit.** With wheels clear, verify Circle stops and disarms while Ollie
    stays connected. Press Options and check the motors stop, Ollie sleeps
    and the app exits. Wake it normally and repeat with Ctrl-C. Record any
    missing sleep acknowledgement separately from observed sleep.

## Failure behaviour — restrained wheels only

Run each check separately at the lowest usable command. Record elapsed time
from the interruption to actual wheel stop. Use a new session after a fault.

20. **Controller loss.** Unplug the USB pad or turn it off during a very slow
    command. Verify stop, disarm and no restart when the pad reconnects.
21. **BLE loss.** Use a USB pad to isolate robot-link failure. Disable host
    Bluetooth and observe whether the robot stops independently. Re-enable
    Bluetooth and check that driving requires reconnection and arming.
22. **Firmware motion timeout.** Only with a secure rig, independent means to
    end the test and an operator present, interrupt **both** host processes
    together without closing BLE (e.g. foreground terminal job suspension
    with Ctrl-Z on Unix). Release the trigger. Compare actual wheel stop time
    to the requested timeout, then promptly resume with `fg` and exit. Suspending
    only the UI tests the worker heartbeat instead. If the OS also drops BLE,
    the result is inconclusive. Do not change permanent firmware flags.

Report observed behaviour independently for stabilised and raw operation.
If either failure test leaves motors running, treat that mode as lacking an
effective hardware failsafe.
