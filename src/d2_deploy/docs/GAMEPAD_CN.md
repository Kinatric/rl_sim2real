# D2 Controllers: Xbox / LiteRadio 4

[Field Operations](OPERATIONS_CN.md) · [Log Troubleshooting](TROUBLESHOOTING_CN.md) · [Current Configuration and Validation Scope](CURRENT_STATE_CN.md)

## Xbox / TGZ

For daily use, the background launcher listens for Select using fixed alias `/dev/input/d2-gamepad`. Manual launch can override the device with `sys_joystick_device`; do not assume enumerated `/dev/input/js0` is the default for every launch method.

| Control | Function |
|---|---|
| Press and release Select | Start; repeat to request controlled lie-down and exit |
| A | Stand up after Ready / return to Stand |
| B | Lie down; control process may remain running |
| RB + D-pad Up | Enter RL after Stand and centering requirements are met |
| LB + X | Damping |
| Release X alone | Toggle navigation; does not trigger navigation when combined with LB |
| Left stick forward/back / left/right | Forward/back / lateral velocity |
| Right stick left/right | Yaw velocity |

Before startup, center sticks/D-pad and release other buttons. After `Gamepad input initialized`, battery/hardware checks are still running. Wait for `Ready for A`, then release and press A anew. See [Field Operations](OPERATIONS_CN.md) for stand/lie and exit steps.

USB removal, unrecoverable read errors, button-queue overflow, or reader-heartbeat timeout trigger exit handling. An unmoving stick is not communication loss; if a USB receiver still emulates a healthy device, this cannot establish that the wireless transmitter is online. USB unplug tests are not wireless-link-loss acceptance.

### Manual Entry Points and Diagnostics

First confirm existing control has exited with STOP/parameter restoration and avoid new background-launcher startup input. Mapping probes send no motor commands. Simulation uses software backends but may still require an actual connected, centered controller.

```bash
cd /home/navbot/project/rl_sim2real
source scripts/env_d2.sh
# Input probe; no CAN/IMU access
python3 -B scripts/gamepad_probe.py --duration-s 30
# Configuration check; no CAN/IMU access
ros2 launch rl_sar rl_real_d2_headless.launch.py test:=true check_config:=true
# Software interface test; no real CAN/IMU
ros2 launch rl_sar rl_real_d2_headless.launch.py mode:=stand simulate:=true duration_s:=30
```

See [ROS2 Parameters](ROS2_CN.md) for manual hardware launch. Follow [Fault Recovery](TROUBLESHOOTING_CN.md#recovery) for CAN initialization; never reconfigure interfaces during motion.

<a id="auto"></a>

## LiteRadio 4 and Automatic Dual-Controller Selection

### Automatic Dual-Controller Selection

The boot launcher supports `--joystick-profile auto`, selecting the original TGZ/Xbox controller first
`/dev/input/d2-gamepad`、LiteRadio 4 `/dev/input/d2-literadio4`。
If both are available, the original controller wins. If only one is available, use it; if neither is available, wait.
While idle, retry unavailable devices every second, using existing identity/layout/input-initialization checks
without additionally probing the wireless transmitter. If the original controller is off but its receiver still exposes an available device, it retains priority.
The original controller's USB-port binding rule is unchanged.

Each control run keeps the same controller from startup through completed exit cleanup. The other controller's connection, disconnection, and buttons
do not affect the current run. Current-controller failure follows existing exit handling. Selection resumes only after cleanup,
waiting for a new Select press/release or SA off/on; queued startup actions from before switching are not used.
Connecting the original controller during Bluetooth control does not switch the current run; it gains priority next startup.
Both mappings, centering rules, and timeout protections remain unchanged. Right-stick throttle is still excluded from LiteRadio 4 centering.

For deployment, confirm control has exited, then copy `scripts/d2-auto.conf` to
`/etc/systemd/system/d2-select-launcher.service.d/joystick-profile.conf`, then run
`sudo systemctl daemon-reload` and `sudo systemctl restart d2-select-launcher.service`.
Manual configuration switching is no longer needed. Fixed `xbox` and `literadio4` modes remain supported;
omitting profile still defaults to Xbox. `auto` uses the two device paths above and cannot be combined with a single
`--joystick-device`; native control and ROS launch still receive an explicit single-controller profile.
Software replay entry: `python3 -B scripts/test_auto_joystick_launcher.py`.

### Fixed LiteRadio 4 Mode

Select `--input joystick --joystick-profile literadio4`; default device:
`/dev/input/d2-literadio4`. The raw HID backend validates Bluetooth address
`28:05:a5:cd:24:d6`, vendor/product IDs, name, and report descriptor. It does not use joydev, which loses SD.
Omitting profile retains the original Xbox mapping and `/dev/input/d2-gamepad`.
ROS launch parameter: `joystick_profile:=literadio4`; use
`sys_joystick_device:=...` to explicitly override the device path.

| Control | Raw HID Input | Function |
| --- | --- | --- |
| Left stick forward/back | axis[1], increases forward | Forward/back; forward vx positive |
| Left stick left/right | axis[5], decreases left | Lateral; left vy positive |
| Right stick left/right | axis[0], decreases left | Yaw; left wz positive |
| Right-stick throttle | axis[4] | Excluded from control and centering |
| SA | axis[2] 0→32767 / 32767→0 | Start / lie down, STOP, restore configuration, and exit |
| SD | axis[7] 0→32767 / 32767→0 | Stand up / lie down |
| SE + SF | Button bit 0 + bit 1 | Enter RL after Stand |
| Damping switch | axis[3] = 32767 | Continuously force Passive, highest priority |
| Trim | Corresponding stick-axis offset | Processed as axis input, still subject to 5% deadzone |

Inputs normalize around fixed midpoint 16383.5; startup does not automatically redefine zero.
Uses motion-configuration deadzone, expo, and velocity smoothing. Current limits: vx ±2 m/s, vy ±1 m/s, wz ±2 rad/s.
No speed gears or navigation toggle; SC and remaining buttons produce no action.

Sequence: SA off, SD=0, damping off, SE/SF released. Startup does not require centered motion sticks.
SA on → wait for `Ready for SD` → SD to stand → wait for `Stand` → center sticks → press SE+SF.
The launcher must observe SA=0 before a new rising edge. SA already on at boot/reconnection does not start control.
Startup still requires stable switch/button conditions for 100 ms but ignores stick positions. RL entry requires centering for at least 100 ms (motion configuration may require longer); post-RL-entry motion centering gates are unchanged.
Holding SE/SF early does not automatically enter RL; release both before retriggering. Either button alone does nothing.
During sustained damping, SD/combinations are ignored. After releasing damping, move SD again; motion does not resume automatically.
The background launcher handles SA start/stop. Directly running native control does not provide SA startup/exit.

The Bluetooth connection daemon still handles automatic reconnection after pairing. If valid HID reports stop for strictly more than 800 ms,
latch `input_timeout`, block new motion input, zero target velocities, and reuse the battery ≤5% controlled deceleration,
lie-down, and unloading flow, followed by STOP, configuration restoration, and exit. Resumed reports do not cancel an exit already started.
If already Passive, STOP directly; if not yet enabled, cancel startup; if already lying down, do not restart the trajectory.
CAN, feedback, joint-limit faults, and lie-down failures retain existing fault protection. Disconnection or unrecoverable reads still cause immediate fault exit.

On report gaps, the resident Python reader keeps HID open and continues receiving instead of closing and waiting 1 second to reopen.
Only actual transport failure closes/retries. After exit cleanup, discard queued input and require newly observed SA off→on;
resumed reports, SA continuously on, or old buttons during exit never automatically resume motion.
The exit pipe retains `L` (SA/Select) and adds `T` (input timeout); both use the same lie-down completion checks.
The exit report uses `controlled_exit_reason` and `controlled_exit_phase` for reason and completion result;
`stopped` and `parameters_restored` confirm STOP/restoration. Input timeout does not fabricate a low-battery latch.
Reconnection does not resume motion; SA must go off→on again. Thread heartbeat and report deadlines are checked separately.

### Read-Only Mapping Preview

First switch SA off to exit control and confirm STOP/configuration restoration in logs, then run:

```bash
sudo systemctl stop d2-select-launcher.service
/home/navbot/project/rl_sim2real/install/lib/d2_deploy/d2_literadio4_preview --state Stand
# After Ctrl+C ends preview, restore the listener:
sudo systemctl start d2-select-launcher.service
```

No sudo is needed to read the controller. Preview displays all raw axes, buttons, centering state, velocity targets, and recognized commands;
`--state Stand` only assumes the FSM is standing to preview combinations; it sends no robot commands.
Displayed velocities are targets before state gating and smoothing. SA displays request direction; actual startup still checks launcher conditions.
Preview holds an exclusive input lock and refuses while the background launcher or control reader runs;
the launcher/control reader also cannot start until preview exits.

### Deployment and Rollback

Device rules: `scripts/71-d2-literadio4.rules`, granting only this locally paired controller
`root:navbot 0660` permissions and a fixed alias. The service remains `d2-select-launcher.service`,
with profile selected by `/etc/systemd/system/d2-select-launcher.service.d/joystick-profile.conf`.
After confirming no control program runs, copy `scripts/d2-literadio4.conf` into that drop-in,
then run `sudo systemctl daemon-reload` and `sudo systemctl restart d2-select-launcher.service`.
To return to Xbox, use `scripts/d2-xbox.conf`; original USB rules/mapping remain.

Tests include `d2_literadio4_test`, `literadio4_reader`, `literadio4_launcher`,
`literadio4_integration`, and regressions `d2_gamepad_test`, `joystick_reader`, `xbox_launcher`.
Raw-report replay fixtures apply only to specified FIFOs in `--simulate` processes and are never installed.
Native integration verifies SA start/stop, SD lie-down, RL, sustained damping, and stream-loss exit without CAN/IMU.

The launcher receives HID continuously on a separate thread, coalescing only duplicate reports whose SA and startup conditions are unchanged,
preserving condition-change edges/timestamps. CAN prechecks and process management do not pause report-timeout detection.
Fault damping still responds to SA exit or input failure, performing STOP and configuration restoration.

## Software Validation and Historical Materials

Software replay/native integration establish only their simulated scenarios, not wireless-loss, motor-connected, or body-support acceptance. See this page's LiteRadio section and [ROS2 Offline Acceptance](ROS2_CN.md) for test entries.

USB-controller deployment evidence from 2026-10-05 remains at `/home/navbot/deployment-logs/gamepad-20261005/`. One-off `rollback_gamepad.py` was deleted and is not a current rollback entry. See [Deployment](DEPLOYMENT_CN.md) for maintenance rollback.
