# D2 Log Inspection and Common Troubleshooting

[Documentation Index](README.md) · [Daily Operations](OPERATIONS_CN.md) · [Zeroing and CAN IDs](MOTOR_TOOLS_CN.md) · [Current Validation Scope](CURRENT_STATE_CN.md)

Preserve complete logs before/after a fault before narrowing it to remote input, CAN channel, motor, or IMU. An active service, UP interface, or exited process alone establishes neither readiness nor completed stopping.

## 1. Common Log Checks

These commands are read-only; they neither start motors nor change CAN interfaces.

```bash
# Follow launcher and child-control logs live
journalctl -u d2-select-launcher.service -f

# Latest 200 lines since current boot
journalctl -u d2-select-launcher.service -b -n 200 --no-pager

# Last 10 minutes with precise timestamps
journalctl -u d2-select-launcher.service --since "10 minutes ago" \
  -o short-precise --no-pager

# Raw scrolling output, bypassing the project's interactive display wrapper
command journalctl -u d2-select-launcher.service -f

# Launcher, CAN, and battery service status
systemctl status d2-select-launcher.service d2-can.service d2-battery.service --no-pager
journalctl -u d2-can.service -b --no-pager
ip -details -statistics link show type can
journalctl -u d2-battery.service -b -n 100 --no-pager
journalctl -k -b -n 100 --no-pager
```

`systemctl status` returning nonzero for an inactive service does not mean the command is broken. If journal warns that the user cannot view other-user/system messages, rerun the corresponding read-only query with `sudo journalctl ...`. Without permission, no visible logs does not mean no faults.

When the interactive terminal loads `scripts/d2_journal.bash`, the first command refreshes RL `req/applied` velocities on one line while retaining warnings/states line by line. Raw journal records remain. Without it, logs scroll normally. `req` is requested velocity and `applied` policy input; neither is measured robot velocity.

**Ctrl+C in this log terminal only closes the viewer; it does not stop the robot.** Ctrl+C in the manual control terminal requests that session's exit. Launcher sessions exit through Select / SA; see [Field Operations](OPERATIONS_CN.md).

Log time follows onboard settings. `date -Is` shows current time/timezone; `journalctl -o short-iso-precise` shows the offset. Observed onboard logs have used `+00:00`, 8 hours behind Beijing. Specify timezone for fixed-window queries; do not treat local Beijing time as onboard time.

## 2. Startup, Runtime, and Exit Indicators

| Phase / Message | Meaning and Next Step |
|---|---|
| `Auto input selection` | Selected controller; `none` means waiting for an available device |
| `Auto control owner fixed for this run` | Controller fixed for this run; the other cannot take over |
| `Start rejected` | Precheck failed; read the reason on that line rather than repeatedly starting |
| `Control process started pid=...` | Child created; battery/hardware checks may still be incomplete |
| `Gamepad input initialized` / `LiteRadio 4 initialized` | Input initialized only; keep waiting for Ready |
| `Enable confirmed: 12/12` | All twelve enable feedback confirmations received; still wait for readiness |
| `Ready for A` / `Ready for SD` | Startup checks/waits complete; a new stand-up action is accepted |
| FSM `Stand` → `Warmup` → `Blend` → `RL` | Policy-entry sequence; velocity display alone does not mean RL was reached |
| `Remote requested controlled lie-down/exit` | Exit requested; motion and cleanup still pending |
| `Select lie-down completed` | Relevant lie branch complete; STOP follows. See below for branch-specific suffixes |
| `stopped=1 parameters_restored=1` | Stop confirmed and original parameters restored |
| `Native cleanup confirmed; report=...` | Launcher verified this run's exit report |
| `Control process exited code=...` | Session ended; retain nonzero reasons. Successful STOP does not make the whole run successful |

`trajectory and unloading commands sent` only describes completion of a command branch, not `joint settling and unloading confirmed`, and certainly not proven ground contact. Ordinary Passive exit may report `passive_no_lie` and clean up normally without lie-down motion.

## 3. Quick Diagnosis Table

| Log / Symptom | Possible Layer and Checks | Handling and Recovery Conditions |
|---|---|---|
| Missing can0–can3, `CAN bind failed` | `ip`, `lsusb`, kernel USB logs; naming/enumeration | Verify adapter/connections; resolve hardware/init after control exits |
| `CAN must be UP`, bitrate mismatch, normal CAN mode required | Check 1 Mbps, classic CAN, UP, LISTEN-ONLY/LOOPBACK off | Follow [Recovery](#recovery); never reconfigure during motion |
| BUS-OFF, ERROR-PASSIVE, rising error counters | Wiring, power, termination, bitrate, physical layer | Resolve cause; do not sustain operation by repeated restarts/ignored errors |
| `CAN already owned`, process/lock `Start rejected` | Another control/calibration session or incomplete exit | Exit owner normally and confirm cleanup; do not delete locks to bypass exclusion |
| `CAN identity discovery failed` | Discovered ID/UID count differs from three per bus | Check channels/wiring; handle duplicate IDs through [Isolation](MOTOR_TOOLS_CN.md#can-id) |
| `Multiple UIDs replied on one CAN ID` / `Zero or duplicate discovered motor UID` | Identity conflict or unreliable replies | Preserve full scans; do not guess ID changes; isolate and verify |
| `Enable was not confirmed by all twelve motors` | Inspect `unconfirmed:`, per-motor `enable feedback:`, per-bus `enable transport:` | Locate joint/bus and inspect feedback/faults; do not assume whole-bus disconnection |
| `missing_feedback` / `stale_feedback` / `Pre-enable feedback refresh timed out` | Missing/stale feedback or no reply to this STOP refresh | Check joint, `age_ms`, channel counters, power; restart after fresh feedback is restored |
| `Pre-enable CAN/IMU freshness check failed` | CAN or RL IMU fails freshness conditions | Inspect transport and IMU; stand does not read IMU and should not use RL requirements |
| `D2 CAN command send failed`, `CAN send failed` | Host send failure, not proof of motor receipt/rejection | Inspect bus errors, drops, unavailable flags; recover after exit |
| `Pre-enable pose/feedback check failed` | Possible `not_stationary`, `motor_fault`, `position_out_of_bounds`, etc. | Follow `reason=`; do not hide problems with zeroing or relaxed limits |
| `input_timeout` / `Auto input timeout` | Controller-report layer, not CAN motor-feedback timeout | Check profile, owner, exit phase; resumed reports do not cancel an ongoing exit |
| Cannot stand despite input initialization | Battery/hardware checks, Passive wait, or missing button edge | Wait for Ready and act anew; inspect LiteRadio SD/damping/SE/SF |
| Battery startup rejection / stale BMS | Requires two consecutive fresh valid SOC ≥8% samples before enabling | Check service and `/battery/state`; do not bypass by changing thresholds |
| `/cmd_vel timeout (300 ms)` | Stale navigation commands, not motor disconnection | Check publisher; resumed publishing does not take over automatically; re-enable N/X and enter RL |
| `RL motor loop missed 10 ms deadline` / `execution missed 10 ms deadline` | Scheduling/execution timeout | Preserve contemporaneous logs/load/time for maintainers; do not simply extend deadlines |
| `Control cleanup not confirmed as successful` / `STOP cleanup failed` | Unconfirmed cleanup or abnormal runtime | Follow [Unconfirmed Exit](#exit) |

These are diagnostic clues, not hardware root causes established by one string. The ID tool may continue querying after ERROR-WARNING / ERROR-PASSIVE notifications, but its rules must not be applied to the real-time controller.

<a id="motor-loss"></a>

## 4. Investigating CAN / Motor Connection Loss

### Map Joints to Channels and Motors

Current configuration order is FL, FR, RL, RR, with hip/thigh/calf per leg. This differs from CAN numeric order.

| Leg | Channel | hip / thigh / calf IDs | CSV Mask Bits (Zero-Based) |
|---|---|---|---|
| Front left FL | can1 | 1 / 2 / 3 | 0 / 1 / 2 |
| Front right FR | can0 | 1 / 2 / 3 | 3 / 4 / 5 |
| Rear left RL | can2 | 1 / 2 / 3 | 6 / 7 / 8 |
| Rear right RR | can3 | 1 / 2 / 3 | 9 / 10 / 11 |

For example, `FR_thigh_joint can0/2` is the front-right thigh. CSV `damping_mask` means planned damping and `transmitted_mask` kernel-accepted sends, **not a motor-online bitmap**. Missing bits may reflect fault exclusion. Bit 4 is `0x010`; all twelve bits are `0xFFF`. Interpret with same-time feedback/errors.

Locate motors through `unconfirmed:`, `enable feedback:`, startup `reason=`, or CSV joint data first. A global safety code without per-motor evidence cannot identify a disconnected motor. Deployments with changed joint order must verify actual configuration instead of blindly applying this table.

### Feedback and Transport Fields

| Field | Interpretation |
|---|---|
| `age_ms=missing` / `missing_feedback` | No valid feedback yet |
| `age_ms`, `after_request`, `after_enable` | Data age and whether received after this request; old samples cannot confirm new actions |
| `mode`, `flags`, `fault` | Mode/fault bits; startup STOP expects stopped, post-ENABLE expects running; interpret by phase |
| `tx_failed` | Host send-failure count; `tx_success` does not prove motor receipt |
| `rx_valid` | Valid frames received, not proof every motor's feedback is fresh |
| `rx_rejected` | Rejected frames; inspect format/protocol |
| `rx_dropped` | Kernel receive-queue drops |
| `rx_stale` | Timestamp/age rejection, potentially backlog or time-sync related |
| `can_errors`, `unavailable` | CAN error-frame count and interface-unavailable flag |
| `motor_faults` | Joint, CAN, Type2/Type21 fault sources, and ages |

`feedback safety code` is a software-health category: 1=transport abnormality, 2=invalid/stale feedback time, 3=motor fault bits/abnormal mode, 4=numeric/position/speed/temperature/torque failure, 5=required IMU stale. It is not a vendor motor fault code. Default feedback deadline is 20 ms; code 2 alone cannot distinguish power loss, cables, dropped reception, or timestamp rejection.

Identical Type2/Type21 values may differ: Type2 bit 1 is overcurrent; Type21 fault bit 1 is driver-chip fault. Preserve field names/raw values rather than labeling every `2` overcurrent. Counters usually accumulate within the process; inspect increments/context around the fault, not just totals.

### Diagnosis Order: One Motor, One Bus, All Buses

1. **One motor:** map joint to channel/ID and check fresh feedback from its two bus peers. After stopping, inspect power, branch wiring, and connectors. Verify ID/UID through tool procedures, not immediate zeroing.
2. **Three motors on one bus:** check missing/DOWN/BUS-OFF channel and its `buses` statistics; after stopping, inspect that leg's common harness, power, and adapter channel.
3. **All four buses:** inspect shared power, USB-CAN enumeration, kernel disconnect logs, process timing, and system time synchronization. Do not immediately conclude twelve motors failed simultaneously.
4. If feedback is healthy but exit occurs, inspect IMU, input timeout, motion protection, and scheduling. CAN restart is not a universal remedy.

Repeat read-only snapshots twice to compare changes; no control frames are sent:

```bash
date -Is
lsusb
ip -details -statistics link show type can
ps -eo pid,ppid,etimes,args | grep -E 'rl_real_d2|rl_real_bridge|set_d2_|set_rs06_zero'
journalctl -k -b --since "10 minutes ago" --no-pager
```

Known onboard time-sync jumps can trigger the CAN timestamp converter's 20 ms rejection window; see the [Current Baseline](CURRENT_STATE_CN.md). If `rx_stale` increases, preserve time-sync and startup logs together. Do not change clocks, relax feedback deadlines, or automatically reset buses during operation.

## 5. Controllers, Battery, and Fault Damping

LiteRadio 4 valid HID reports absent for over 800 ms latch `input_timeout` and request controlled deceleration/lie-down/exit. Disconnects/unrecoverable reads use fault handling. Resumed reports do not resume motion. `owner=None` means only that the current launcher owns no control session; it neither means CAN motor loss nor excludes other manual sessions.

After exit, a new Select press/release or SA off→on is required. Connecting another controller never switches an active run. A present USB receiver does not establish a healthy wireless link.

Battery protection rejects enabling without data. During normal operation, no update for over 3 seconds only warns; two consecutive valid SOC ≤5% samples latch low-battery exit. Recovering charge does not cancel it. See [Battery Protection](BATTERY_PROTECTION_CN.md); candidate-motion battery policies are documented separately and must not be mixed.

RL faults may enter Passive fault damping: healthy motors continue damping, faulty motors are excluded, and the process may stay alive. Recovered communication does not re-enable excluded motors. Request exit with launcher Select/SA or manual-control Ctrl+C, then observe STOP/restoration. Damping consumes power and is not long-term shutdown.

<a id="exit"></a>

## 6. Unconfirmed Exit

`Control cleanup not confirmed as successful`, `stopped=0`, `parameters_restored=0`, missing reports, or timeout SIGTERM/SIGKILL are not normal cleanup. Supervisor SIGTERM at 15 seconds and SIGKILL at 20 seconds are abnormal limits, not normal lie-down durations.

1. Stop new actions, observe support/fault state, and preserve the first error and complete exit segment.
2. Read this run's `report=` file, checking `exit_code`, STOP/restoration, and `controlled_exit_*`; do not substitute an old successful report.
3. Check control-process existence read-only. An active service may only be the waiting launcher.
4. Leave unconfirmed cleanup to maintainers: no forced re-enable, lock deletion, or CAN restart hiding state. Process disappearance or host STOP-send success does not replace stopped motor feedback.

`lie_completed` belongs to battery protection, `select_lie_completed` to Select/SA, and `controlled_exit_reason=input_timeout` identifies input timeout. A zero in one field does not mean every lie-down path failed; interpret reason and phase together.

<a id="recovery"></a>

## 7. Recovery After Resolving Faults

Proceed only after normal control exit, confirmed STOP/restoration, and no other CAN-tool ownership. If fault cleanup is unconfirmed, follow the previous section first.

1. Keep the controller startup switch stopped with no new startup action; power down for wiring repair as required.
2. If listener maintenance is necessary, stop it while idle. The following **modifies a service**, not merely reads logs:

   ```bash
   sudo systemctl stop d2-select-launcher.service
   ```

3. After wiring/device recovery, if CAN needs initialization, the following **configures CAN interfaces** without sending motor-control commands:

   ```bash
   sudo systemctl restart d2-can.service
   systemctl status d2-can.service --no-pager
   ip -details -statistics link show type can
   ```

4. Once all four buses are correct and battery/controller available, restore listening and start with a new manual action:

   ```bash
   sudo systemctl start d2-select-launcher.service
   journalctl -u d2-select-launcher.service -f
   ```

Service restart alone does not prove motor connectivity; this startup must still pass identity, feedback, enable, and Ready checks.

`scripts/can_readonly.sh` sends no motor frames but requires all four interfaces initially DOWN, changes UP/DOWN and listen-only, and restores DOWN. It is independent maintenance and **not nonintrusive runtime diagnosis**. Likewise, do not open another serial probe while RL owns the IMU port.

## 8. Capture Fault Evidence

Record fault time, action, controller, affected joints/channels, whether Ready appeared, and cleanup outcome. The following only creates an export directory and reads logs, without hardware operation. It exports the current boot's last 10 minutes by default; change `since` for earlier faults.

```bash
triage_dir="$HOME/deployment-logs/triage-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$triage_dir"
since="10 minutes ago"
date -Is > "$triage_dir/captured-at.txt"
journalctl -u d2-select-launcher.service -b --since "$since" \
  -o short-iso-precise --no-pager > "$triage_dir/select.log"
journalctl -u d2-can.service -u d2-battery.service -b --since "$since" \
  -o short-iso-precise --no-pager > "$triage_dir/services.log"
journalctl -k -b --since "$since" -o short-iso-precise --no-pager > "$triage_dir/kernel.log"
ip -details -statistics link show type can > "$triage_dir/can-status.txt"
systemctl cat d2-select-launcher.service > "$triage_dir/launcher-unit.txt"
ps -eo pid,ppid,etimes,args > "$triage_dir/processes.txt"
printf 'Evidence directory: %s\n' "$triage_dir"
```

If system-log permissions are insufficient, repeat corresponding exports with `sudo journalctl`; empty files are not valid evidence. Do not export only grep-filtered ERROR lines; the initial cause may be in preceding INFO/WARNING records.

Also copy files explicitly identified by this session's logs into the directory (replace paths with actual files; do not blindly select 'latest'):

- Launcher report: `~/deployment-logs/d2-select-launcher/exit-*.txt` referenced by `report=`.
- Manual ROS launch: startup-printed log directory and its `d2-exit-report.txt`.
- RL CSV: path from this run's `CSV ...` message. Default directory remains `~/deployment-logs/d2-real-rl31500/`; the name does not establish model 31500. Stand may have no CSV unless requested.
- Zeroing/ID setup: `result.json`, `manifest.json` if present, and `frames.jsonl` in this run's `~/deployment-logs/d2-rs06/` subdirectory.

Correlate by boot, time window, `Control process started pid=`, `report=`, and `CSV` paths; PIDs may be reused after reboot. Include [Current Baseline Check](CURRENT_STATE_CN.md) output when handing evidence to maintainers.
