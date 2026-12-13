# Supervised hardware validation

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

1. **Controller.** Run `uv run ollie-rc controllers`, then
   `uv run ollie-rc drive --dry-run`. Check neutral, full and partial R2/L2,
   left/right stick extremes, L1, Cross, Circle, Triangle, Square, D-pad and
   Options. Check held Cross at reconnect does not arm. Repeat on USB and Bluetooth.
2. **Discovery.** Run `uv run ollie-rc doctor`, `uv run ollie-rc scan` and
   `uv run ollie-rc info`. Confirm the correct `2B-` name. Record the firmware,
   voltage and timeout flag or their absence.
3. **Streaming.** Run `uv run ollie-rc monitor`. Gently rotate the stationary
   chassis by hand and verify fresh yaw, wraparound and optional velocity.
   Exit with Ctrl-C. Do not use a drifting velocity estimate as proof of rest.
4. **Heading convention.** Start the low-limit session below with the robot
   still and disarmed. Confirm the initial facing is near zero. Turn it
   clockwise by hand about 30°. Facing should increase by about 30°.
   If measured yaw increases clockwise, set `[robot] yaw_sign = 1` in TOML
   and restart. Check Square at rest and confirm no motion. Verify the
   firmware roll frame against this prediction in steps 5 and 10.

```sh
uv run ollie-rc drive --max-forward-speed 0.05 --max-reverse-speed 0.04 --max-turn-rate 35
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
7. **Reverse.** From rest, briefly squeeze L2 only. Check both wheels back up.
8. **Proportional L2.** Repeat incremental pressure checks against the lower limit.
9. **Native reverse.** On the floor note the front orientation. Confirm L2
   backs straight up without a half-turn. Packet tests alone cannot prove this.
10. **Forward steering.** Check both steering directions, small and sustained
    deflections, and actual yaw versus intended heading. Right should turn
    continuously right; changing operator position should have no effect.
11. **Reverse steering.** The same right input should turn the body left when
    reversing with default settings. Confirm left mirrors right.
12. **Straight tracking.** Release steering while continuing to drive. Check
    target retention, then release the trigger. Steering alone must not pivot.
13. **Transitions.** Change triggers without overlapping in each direction.
    Observe deceleration, zero and opposite acceleration. Check for wheel
    shock, coasting and excessive delay. A command stop may precede physical rest.
14. **Obstruction.** Approach a soft barrier slowly, stop, and back straight
    away. Repeat after a small deflection. Verify the target follows actual
    facing instead of the previous unreachable target. Do not hold stalled motors.
15. **Conflict.** Hold both triggers briefly; check zero output. Release one:
    propulsion must remain locked out until both return to neutral.
16. **Brake.** While moving slowly, press L1 without releasing the accelerator.
    Check immediate stop request, no reversal and no steering integration.
    Release L1 first; propulsion must wait for neutral. Check Circle disarms.
17. **Release.** Test each trigger independently. Measure coast distance and
    check that commanded speed drops to zero on release.
18. **Raw comparison.** Stop, disarm, exit and restart with `--mode raw` and
    the same low limits. With wheels clear, verify left/right polarity, brake,
    mixing and zero power. Repeat floor tests only if stable. Exit and confirm
    stabilisation returns on a new stabilised session.

## Failure behaviour — restrained wheels only

Run each check separately at the lowest usable command. Record elapsed time
from the interruption to actual wheel stop. Use a new session after a fault.

19. **Controller loss.** Unplug the USB pad or turn it off during a very slow
    command. Verify stop, disarm and no restart when the pad reconnects.
20. **BLE loss.** Use a USB pad to isolate robot-link failure. Disable host
    Bluetooth and observe whether the robot stops independently. Re-enable
    Bluetooth and check that driving requires reconnection and arming.
21. **Firmware motion timeout.** Only with a secure rig, independent means to
    end the test and an operator present, interrupt **both** host processes
    together without closing BLE (e.g. foreground terminal job suspension
    with Ctrl-Z on Unix). Release the trigger. Compare actual wheel stop time
    to the requested timeout, then promptly resume with `fg` and exit. Suspending
    only the UI tests the worker heartbeat instead. If the OS also drops BLE,
    the result is inconclusive. Do not change permanent firmware flags.

Report observed behaviour independently for stabilised and raw operation.
If either failure test leaves motors running, treat that mode as lacking an
effective hardware failsafe.
