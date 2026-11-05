# D2 Motor Zeroing and CAN ID Setup

Device: `navbot@192.168.0.138`. Workspace: `/home/navbot/project/rl_sim2real`.
All tools/shared modules are in workspace `scripts/`, using Python 3.10+ standard library; no ROS sourcing is required.

Source implementation: `lixiang/D1_rl_sar` commit `a9786e9a892ef1d029e13c51e99ab6bbfbaa2f09`.
Port target baseline: `lixiang/rl_sim2real` commit `f5391dd475f226f5415249e21adb1596ad5366aa`.
This documents tool usage only. Offline-test success does not mean actual motors were zeroed or assigned IDs.

## Field Procedure

[Documentation Index](README.md) · [Log Troubleshooting](TROUBLESHOOTING_CN.md) · [Zeroing](#zero) · [CAN ID Setup](#can-id)

1. For new motors without assigned IDs, first use the batch ID procedure below. Correct existing IDs need no rewriting for daily startup.
2. Exit current control normally and verify this run's `stopped=1 parameters_restored=1`; ensure no other control/calibration process exists. To prevent accidental startup, stop the listener after it becomes idle: `sudo systemctl stop d2-select-launcher.service`.
3. Check wiring/identity for the target leg/bus, run offline preview first, then write only as needed. Retain the current log directory printed by the tool.
4. Successful ID setup does not establish correct mechanical zero; correct mechanical zero does not establish software direction/offset acceptance.
5. After successful verification and cleanup, restore a stopped listener with `sudo systemctl start d2-select-launcher.service`, then restart using the operations manual. Investigate failures/uncertain results before motion.

These stop/start actions are maintenance, not log queries. During operation, service restart must not replace normal exit.

## Wiring and Interfaces

| Bus | Leg | ID 1 | ID 2 | ID 3 |
|---|---|---|---|---|
| can0 | Front right FR | hip | thigh | calf |
| can1 | Front left FL | hip | thigh | calf |
| can2 | Rear left RL | hip | thigh | calf |
| can3 | Rear right RR | hip | thigh | calf |

Mapping follows current D2 configuration. Uses the same USB `34b7:5321` four-channel adapter, `gs_usb`, classic CAN 1 Mbps, 29-bit extended frames, and 8-byte data. The source device's can1–can4 / kcan mapping does not apply.

First exit RL, stand/lie, bridge, other calibration, and CAN test programs. Tools check relevant processes and acquire both controller `/tmp/d2-can-canN.lock` and original `rs06-canN.lock`, covering desktop/SSH runtime directories. Any required occupied bus aborts the entire operation before interface access. Other programs are not automatically stopped.

## Preview Offline First

```bash
cd /home/navbot/project/rl_sim2real
python3 -B scripts/set_d2_can_ids.py --dry-run
python3 -B scripts/set_d2_fr_zero.py --dry-run --apply
python3 -B scripts/set_d2_fl_zero.py --dry-run --apply
python3 -B scripts/set_d2_rear_zero.py --dry-run --apply
```

`--dry-run` takes precedence over `--apply`: no logs, CAN opening, network configuration, or motor frames. The ID script without arguments only shows help; the zeroing script without `--apply` performs real identity queries and is not offline.

<a id="zero"></a>

## Per-Leg Zeroing

Manually place and secure the relevant joints at the agreed zero-reference pose and support the body. The script records the **current position** as mechanical zero; it does not drive joints to find zero. The rear-leg entry requires both rear legs positioned together.

**Hardware personnel must supply physical diagrams or fixture definitions for mechanical zero.** This repository cannot provide a self-sufficient placement diagram. Do not equate upright body posture, model joint angle 0, or a default stance with mechanical zero. Without an explicit reference, use offline preview only and confirm with hardware maintainers before writing.

Run the following three command groups separately as needed:

```bash
cd /home/navbot/project/rl_sim2real

# Front-right leg can0, three motors
sudo -v && python3 -B scripts/set_d2_fr_zero.py --bring-up --apply

# Front-left leg can1, three motors
sudo -v && python3 -B scripts/set_d2_fl_zero.py --bring-up --apply

# Both rear legs can2/can3, six motors
sudo -v && python3 -B scripts/set_d2_rear_zero.py --bring-up --apply
```

Run as navbot, not `sudo python3`. `sudo -v` only obtains interface-configuration privileges. `--bring-up` may temporarily enable selected DOWN interfaces, restoring DOWN on exit; originally UP interfaces remain UP and must satisfy communication requirements.

Shared `set_rs06_zero.py` defaults to all four buses and requires twelve unique motors. Per-leg entries fix CAN/IDs and cannot target other legs using `--interfaces`. `--host-id`, `--manifest`, and `--output` remain supported.

The flow retains two identity scans, ordinary STOP, stopped/fault-free confirmation, mode/voltage checks, stationary checks, one zeroing command per motor, position readback, and final STOP confirmation. It does not automatically enable, change operating mode, or send save-all-parameters.

Default logs: `~/deployment-logs/d2-rs06/zero3-*`, `zero6-*`, or `zero12-*`:

- `manifest.json`: current CAN/ID/UID identities, usable with later `--manifest` to pin identity.
- `frames.jsonl`: transmit/receive records and monotonic timestamps.
- `result.json`: per-motor results, interface/adapter information, and exit state.

Success requires `passed=true`, `final_stop_confirmed=true`, and every motor `status=zero_verified`. `zero_send_pending_or_uncertain` means the command may have taken effect but is unverified; inspect hardware/logs without automatic resend or rollback.

| Check Result | Next Step |
|---|---|
| `passed=true`, `final_stop_confirmed=true`, all `zero_verified` | Check software offsets/directions against the reference pose before resuming |
| `zero_send_pending_or_uncertain` | Preserve logs and verify current position/identity first; do not blindly resend |
| Identity mismatch or failed mode/voltage/stationary check | Resolve the specific error; do not bypass checks to force zeroing |
| Final STOP unconfirmed or interface cleanup abnormal | Follow [Unconfirmed Exit](TROUBLESHOOTING_CN.md#exit); suspend motion |

Hardware zeroing changes the reading reference. Existing `offset_rad`, `direction`, joint limits, and acceptance flags do not change automatically. Motor zero is not model-joint zero. After zeroing, verify software offsets against the original reference pose and restart control.

<a id="can-id"></a>

## Reset All to 127, Then Assign CAN IDs in Three Batches

This mode reassigns all motor IDs independently of mechanical zeroing. Use ordinary navbot:

```bash
cd /home/navbot/project/rl_sim2real
python3 -B scripts/set_d2_can_ids.py --reset-first --dry-run
sudo -v
python3 -B scripts/set_d2_can_ids.py --reset-first --apply
```

Before running, exit control normally, support the body, and confirm all motors stopped. `--apply` requires an interactive terminal.
Initially connect all four buses. The program scans IDs 0–127 twice and deduplicates by UID:

- Same 12 unique UIDs in both scans, three per bus, all ID 127: skip reset.
- Any non-127 ID: reset all without requiring all 12 UIDs first.
- Only ID 127 seen but fewer than 12 UIDs: display 'count cannot be confirmed'; explicitly choose `s` skip, `r` reset, or `q` save/exit, with no default. Duplicate IDs on a bus may collide, so received counts do not establish actual counts.
- No replies, unstable UID locations, more than three per bus/twelve total, or communication faults: pause for diagnosis.

Reset sends ordinary STOP and type-7 change-to-127 commands sequentially to original IDs **0–126** on all four buses; original 127 is not written.
Motors sharing an ID receive together. No per-motor STOP/write replies are awaited, and duplicate 127 is not queried; only send results are recorded.
Reception/health checks run between frames. Send failure, BUS-OFF, dropped frames, or log-persistence failure exits immediately without automatic resend.
'Reset commands sent; awaiting batch verification' does not mean all twelve motors were successfully reset.

Then follow prompts strictly, powering down for each wiring change as required and pressing Enter after reconnection/power-on:

| Batch | Wiring | Setup and Verification |
|---|---|---|
| 1 | Only four hips, one per bus | New motors must be 127; set to 1, verify 4 |
| 2 | Keep hips, add four thighs | New motors must be 127; set to 2, verify cumulative 8 |
| 3 | Keep prior batches, add four calves | New motors must be 127; set to 3, verify cumulative 12 |

Initial scan inventory is audit-only; the final inventory need not equal a potentially incomplete initial list.
Once a batch is registered, UIDs cannot change. Prior bus/ID/UID bindings must remain. Joint type is determined by manual wiring.
This mode has no `i` isolation branch. After an error, retain cumulative wiring; diagnose and press Enter to retry or `q` to save/exit.
Only four buses each with IDs 1/2/3, twelve unique UIDs, and successful cleanup yield full completion. Power-cycle persistence requires separate repower verification.

Logs use `schema_version=3`, `reset_first=true`; `reset` stores both scans, choices, and every send attempt.
`pending_or_uncertain` means a command may have been sent; `sent` means only local send returned successfully.
`reset.status=awaiting_batches` means batch wiring has begun, not successful reset readback.

```bash
python3 -B scripts/set_d2_can_ids.py --dry-run --resume-from /absolute/path/result.json
sudo -v
python3 -B scripts/set_d2_can_ids.py --apply --resume-from /absolute/path/result.json
```

Resume inherits log mode. If reset-to-127 writing was interrupted, explicitly choose `r` to reset again, `b` to enter batch verification, or `q` to exit; no automatic replay.
Reset again starts a new 0–126 pass and retains old records. Choosing batch verification pauses if a new motor is still not 127; it is not automatically repaired.
After batching starts, resuming never repeats global reset. Matching UIDs already at target IDs are skipped; those still at 127 continue only after manual retry.
Version 1/2 logs resume in their original mode. Old batch logs cannot switch into reset-to-127 mode.

## Assign CAN IDs in Three Batches

Original IDs may be **0–127**, not necessarily factory 127. Each batch adds one motor per bus: hip, then thigh, then calf. Operators establish joint type through wiring; the script cannot infer it from UID.

| Batch | Cumulative Count | Identify Current Motors | Target ID |
|---|---:|---|---:|
| 1: hip | 4, one per bus | Record four UIDs | 1 |
| 2: thigh | 8, two per bus | Verify/exclude first-batch UIDs, leaving one per bus | 2 |
| 3: calf | 12, three per bus | Verify/exclude both prior batches, leaving one per bus | 3 |

```bash
cd /home/navbot/project/rl_sim2real
python3 -B scripts/set_d2_can_ids.py --dry-run
sudo -v
python3 -B scripts/set_d2_can_ids.py --apply
```

Power down for batch wiring as required, then power on and press Enter interactively; piped automatic confirmation is prohibited. Between batches 1/2 and 2/3, wait for manual wiring confirmation. Registered prior UIDs must retain bus/target ID and receive no ID-change command.

Each batch scans the full 0–127 range twice, saving raw 8-byte UIDs as 16-character hexadecimal strings without byte reversal. Exactly four new UIDs, one per bus, are required. Missing/extra/duplicate UIDs, unstable identity, or changed prior identities pause operation. New motors already at the current target ID are verified/registered without STOP or ID writes.

For required changes, STOP the actual scanned old ID, confirm stopped/fault-free, persist pending status, then send type 7 once. The target ID must return the same UID, and batch wiring is rechecked. Send allowlisting binds bus, old ID, new ID, and current-batch UID. No enable, zeroing, or save-all-parameters commands. After wiring waits, establish a new error-count baseline; new send/receive failures or drops still pause.

2026-10-03 update: this ID tool records ERROR-WARNING, ERROR-PASSIVE, and recovery-to-ERROR-ACTIVE notifications and continues querying; status notifications are not motor replies. BUS-OFF, TX timeout, queue overflow, and identity failure still pause. Other zeroing tools retain original interface checks.

With MCU `0x20261003`, errors can display the latest ACK, bit, stuffing, form, or CRC error and TEC/REC. This version extends the MCU pending-send deadline from 20 ms to 200 ms while retaining a 20 ms receive-queue age limit. 200 ms is the adapter's unfinished-send deadline, not motor-response wait time or motor communication timeout.

### Isolation for ID Conflicts

UID identifies motors, but type 7 addresses only current IDs, not UIDs. Two motors sharing an ID may collide, hide one reply, or return unstable identity; do not guess/write in cumulative wiring. 'No new UID found' may also mean power/wiring/communication problems and is not automatically diagnosed as duplicate IDs.

Pause prompts support Enter/`r` retry, `i` isolate current batch, or `q` save/exit. After choosing `i`:

1. Power down as required, disconnect prior batches temporarily, and connect only the current four motors, one each on can0–can3.
2. Power on and press Enter. Two scans must confirm no prior-batch UIDs. If current motors were registered, all four UIDs/buses must match the log.
3. Change current-batch motors from their actual old IDs; do not rewrite already verified motors.
4. Enter 'awaiting reconnect verification'. Power down, reconnect prior motors to total 8 or 12, power on, and press Enter.
5. All UIDs, buses, and target IDs must verify before advancing/success. Missing/replaced identities stay in this phase, checking only without further ID writes.

Batch 1 also supports `i` to reconfirm four-motor wiring. After errors in isolation, Enter/`r` retains isolation and the current batch. Resuming after exit also prompts for required wiring.

### Current-Batch Retry and Resume

**All three batches support pause, Enter retry, and `q` save/exit.** Verified progress remains; each attempt rescans identities before any new write, with no automatic resend.

| Rescan Result | Handling |
|---|---|
| Same UID already at current target ID | Verify and skip writing, including a lost previous response |
| Same UID still at logged old ID, target unoccupied | After manual retry, confirm STOP before one new write |
| Verified motor reverted, UID/bus changed, different ID, or missing/extra motor | Stay paused, preserve original identity, do not guess/replace |
| Isolated writes complete but cumulative wiring not restored | Verify cumulative wiring only; do not advance |

At every pause, current CAN sockets close while required locks remain. The tool does not automatically reset BUS-OFF or stop other controllers. Log-persistence, socket-close, or startup-preparation failure exits without another write attempt. Interface-cleanup failures mark failure and print manual recovery commands; other interfaces still clean up.

After script/MCU updates, first enter `q` in the old program to save/exit, then restart. Latched BUS-OFF or MCU TX timeout is not cleared by ignoring warnings or pressing Enter. Resolve the cause, restart USB-CAN, then resume from logs.

After exit/restart, resume using the original progress log, not inferred history from current numeric IDs. Exit prints commands with actual log paths, for example:

```bash
python3 -B scripts/set_d2_can_ids.py --dry-run --resume-from /absolute/path/result.json
sudo -v
python3 -B scripts/set_d2_can_ids.py --apply --resume-from /absolute/path/result.json
```

Resumes the exact batch/phase without redoing prior batches. The source log is read-only; a new log records its path/SHA256. Valid old 127-workflow logs using local can0–can3 mapping are supported; source-device can1–can4, corrupt, or inconsistent logs are rejected. Default host ID is 0 and inherited on resume; explicit `--host-id` must match.

### Reading Logs

Default logs: `~/deployment-logs/d2-rs06/can-id-*/`, containing frame records `frames.jsonl` and atomically persisted `result.json`:

- `schema_version=3`: current version, compatible with v1/2 resume. `stages` pins current UIDs, prior identities, original wiring, and current wiring mode.
- `changes`: per-motor bus, UID, `old_id` (actual original ID), `new_id`, status, and rechecks. `already_correct=true` means correct without writing.
- `not_attempted`: change incomplete; `change_pending_or_uncertain`: possibly sent/effective, requiring rescan first; `id_verified`: same UID verified at target ID.
- Batch `status=awaiting_reconnect`: isolated writes complete, awaiting cumulative reconnect verification; `verified`: cumulative identities passed.
- `attempt_errors` / `batch_monitoring`: failed attempts, error counts, and current interface checks; `cleanup_errors`: exit-cleanup anomalies.

Success requires `passed=true`, verified cumulative identities for all twelve motors, and clean cleanup. `power_cycle_persistence=not_verified` means manual repower acceptance remains. Check all twelve CAN/ID/UID bindings; each bus must have IDs 1/2/3 corresponding to manually connected hip/thigh/calf. Repower identity retention needs separate maintenance verification. This documentation work performs no real motor ID changes.

Protocol basis: printed RS06 manual page 32 for UID queries, page 34 for CAN ID changes; original ID range in the CAN_ID parameter table. ID changes do not automatically alter mechanical zero, software offsets, or directions.

## Software Validation

```bash
cd /home/navbot/project/rl_sim2real
python3 -B -m unittest discover -s scripts -p 'test_*.py' -v
source scripts/env_d2.sh
ros2 launch rl_sar rl_real_d2.launch.py test:=true check_config:=true
ros2 launch rl_sar rl_real_d2.launch.py mode:=stand test:=true check_config:=true
```

Tests use simulated motors, temporary locks, and mock sysfs without real CAN. `scripts/verify_d2.sh` includes these tests. ROS launch commands above are configuration-only only when `check_config:=true` is also present; `test:=true` alone enters real-hardware testing. Native commands use corresponding `--check-config` / `--test` flags.
