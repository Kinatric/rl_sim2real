# Low-Battery Lie-Down and Exit Protection

[Field Operations](OPERATIONS_CN.md) · [Log Troubleshooting](TROUBLESHOOTING_CN.md) · [Current Motion Configuration](CURRENT_STATE_CN.md)

Hardware RL and stand-only entry points share this protection. The independent `yde_bms` node remains read-only; the motion program subscribes to `/battery/state` without accessing RS485, writing the BMS, or shutting down Linux.

## Default Behavior

- Before enabling motors, wait up to 5 seconds for 2 consecutive fresh, valid samples with SOC ≥8%. Recheck throughout preparation and before enabling each motor. Refuse startup if ROS is unavailable, battery data is missing, or the threshold is not met. `--check-config` neither waits for battery data nor opens hardware.
- During operation, 2 consecutive distinct samples with SOC ≤5% latch an exit. Decelerate along the existing velocity ramp and lie down through the B-button ReturnStand/GetDown path. Stand-up, RL, navigation, velocity inputs, rising SOC, and charging cannot cancel the exit.
- In ordinary Passive state, do not initiate another posture motion: issue STOP and exit, recording `passive_exit_no_lie`. If already waiting in fault damping, continue waiting.
- Valid samples require `present=true`, finite SOC within 0–1, and a valid timestamp. Source timestamp age and monotonic time since receipt jointly determine staleness. Duplicates do not refresh validity; out-of-order messages do not count. Invalid, stale, or missing intermediate samples reset an incomplete consecutive confirmation.
- If runtime data is not updated for more than 3 seconds, only logs and diagnostics warn; communication warnings clear after recovery. A latched exit continues. This is the field-selected communication-loss policy.
- Normal exit stops only the motion program. The battery node and controller launch listener continue running. A new Select action must still meet the ≥8% threshold; motion never restarts automatically.

## Completion Confirmation and Faults

The joint-settling thresholds below describe the original battery-exit branch. Completion of the current default adaptive motion is managed by the shared trajectory; these historical thresholds must not be interpreted as identical confirmation in every motion mode. Interpret the actual mode, logs, and exit fields together. `trajectory and unloading commands sent` is not equivalent to `joint settling and unloading confirmed`; neither proves body-ground contact. See the [Onboard Baseline](CURRENT_STATE_CN.md) for current modes and validation scope.

Battery-triggered GetDown checks every joint before unloading: error from the lie-down target ≤0.15 rad and speed ≤0.5 rad/s, maintained for 0.2 seconds. Ordinary manual B-button operation retains its original timing.

After downward interpolation ends, wait at most 2 additional seconds; the entire controlled exit is limited to 12 seconds. Complete the existing unloading only after meeting the thresholds. Only this path records `lie_completed=1`. If triggered during manual unloading, freeze unloading progress while awaiting confirmation without raising gains again.

Failure to settle, feedback faults, control timeouts, or a manual P damping request enter `fault_hold`: healthy motors use Kp=0 and Kd≤3, faulty motors are permanently excluded, and there is no automatic recovery. **There is no automatic power-off countdown**; wait for Ctrl+C or controller-launcher Select to stop. Damping still consumes power. If communication or timing failures prevent damping, perform the existing STOP cleanup.

Normal completion performs brief damping, STOP confirmation, and restoration of original parameters. If STOP is unconfirmed, do not restore parameters or report successful normal cleanup. The exit report retains `exit_code=` as its first line and adds SOC, data age, protection phase, reason, and lie-down completion fields.

The joint thresholds are initial acceptance parameters and do not prove body-ground contact. 5% is not a manufacturer-guaranteed safe remaining runtime; low-SOC calibration and actual support conditions still require field acceptance.

## Configuration and Inspection

The `battery_protection` sections in `hardware_rl31500.yaml` and `hardware_stand_test.yaml` contain the thresholds. Protection defaults to enabled on hardware and disabled in simulation; dedicated simulations may explicitly enable it. Reinstall configuration and restart motion after changes. `--test` does not bypass battery thresholds.

```bash
cd /home/navbot/project/rl_sim2real
source scripts/env_d2.sh
ros2 topic echo /battery/state
ros2 topic echo /diagnostics
```

The motion diagnostic `: battery protection` includes `percentage`, `age_seconds`, `phase`, `low_battery_latched`, `lie_completed`, and `trigger_reason`. Staleness is STALE, controlled exit WARN, and fault damping ERROR. CSV records corresponding `battery_*` columns. Original BMS diagnostics remain independent.

## Tests and Field Acceptance

`d2_battery_guard_test` verifies boundaries, invalid/duplicate/out-of-order/stale data, startup rechecks, latching, and joint settling. `d2_battery_integration` uses the `--simulate` backends of both native entry points, injecting simulated charge levels in isolated localhost ROS domain 188, never publishing fake charge levels into the real-robot domain. Both are included in CTest and the existing `verify_d2.sh` workflow.

To reproduce separately:

```bash
source scripts/env_d2.sh
python3 src/d2_deploy/tests/battery_integration.py \
  --source "$PWD" --bin-dir "$PWD/install/lib/d2_deploy" \
  --output "$PWD/log/battery-protection-integration"
```

Field acceptance requires supervision and a surface supporting a safe lie-down. Keep the battery sufficiently charged and trigger controlled exit through temporary test thresholds. Check motion, joint thresholds, STOP, post-exit BMS topics, and manual-restart thresholds. Restore 5%/8% afterward and verify installed configuration. Passing software tests does not establish acceptance of real low-battery motion.

On 2026-10-08, software validation and real-robot stand-to-lie and startup-rejection acceptance using temporary thresholds at high charge were completed. Smooth ground contact was confirmed on site, and production settings were restored to 5%/8%. See the [Deployment and Acceptance Record](BATTERY_PROTECTION_VALIDATION_20261008.md), which explicitly separates real-robot and software validation scope.
