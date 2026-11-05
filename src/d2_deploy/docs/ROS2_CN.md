# D2 ROS2 Single-Node Control

[Documentation Index](README.md) · [Daily Operations](OPERATIONS_CN.md) · [Controllers](GAMEPAD_CN.md) · [Logs and Troubleshooting](TROUBLESHOOTING_CN.md)

Use the manual real-hardware entries below only after existing control exits, STOP/restoration is confirmed, and unintended background startup is prevented. Comments distinguish logs, software simulation, and hardware commands.

## Startup

After ROS environment autoload and CAN boot service are installed onboard, new SSH/tmux terminals can run the launch commands below directly. Existing terminals should run `source ~/.bashrc` once. Noninteractive scripts must still load the environment explicitly.

```bash
cd /home/navbot/project/rl_sim2real
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Check configuration/model only; no CAN/IMU access
ros2 launch rl_sar rl_real_d2.launch.py test:=true check_config:=true

# Single-terminal keyboard, supervised real-hardware test
ros2 launch rl_sar rl_real_d2.launch.py keyboard_enable:=true test:=true

# Controller, supervised real-hardware test
ros2 launch rl_sar rl_real_d2_headless.launch.py test:=true joystick_profile:=xbox

# Pure software backend, not MuJoCo; no real CAN/IMU access
ros2 launch rl_sar rl_real_d2.launch.py simulate:=true simulate_rt:=true duration_s:=5
```

`d2-can.service` prepares CAN at boot. A new controller action or explicit manual command starts control. Default `test:=false` retains production hardware acceptance flags. `test:=true` preserves supervised-test semantics and accesses real hardware; it cannot be combined with `simulate:=true`.
Add `mode:=stand` for stand/lie only, without policy or IMU. Both launch files share implementation and differ only in keyboard defaults. `keyboard_enable:=false` selects in-process controller reading.

Launch source: `src/rl_sar/launch/`; installed: `install/share/rl_sar/launch/`. `rl_real_bridge` only exec-dispatches; runtime has one D2 control process and one `rl_real_d2` ROS node.
Build/diagnostic scripts remain. Old `real_d2.sh`, `real_d2_stand.sh`, and `gamepad_d2.sh` are no longer control entry points.

## Onboard Terminal Environment and CAN Boot Setup

Install once from the project root (reruns update the same `.bashrc` marker block and system files):

```bash
sudo bash scripts/install_d2_startup.sh
```

The installer creates a timestamped backup before modifying `/home/navbot/.bashrc`. Interactive terminals load `/opt/ros/jazzy/setup.bash`, then `/home/navbot/project/rl_sim2real/install/setup.bash`, skipping missing files. Absolute paths mean terminals need not first enter the project directory.

`d2-can.service` is a root one-shot service waiting up to 60 seconds for can0–can3. All four use 1 Mbps, classic CAN, listen-only off, restart-ms 0, and UP. Correct configurations skip down/up. Changes first acquire four exclusive locks shared with control; occupied locks cause exit without link changes. The service calls root-owned `/usr/local/sbin/d2-can-init`, configuring only kernel interfaces, without motor frames, ROS startup, or motor enabling. NetworkManager configuration remains unchanged.

```bash
systemctl status d2-can.service
journalctl -u d2-can.service -b
ip -details link show type can
```

Connect USB-CAN before boot. After hotplug or initialization failure, first exit control, then retry manually:

```bash
sudo systemctl restart d2-can.service
```

There is no automatic service restart, runtime bus recovery, or interface-down action when stopping the service. ROS launch retains read-only checks/manual startup. Full boot behavior is accepted at the next normal power-on; installation does not reboot the board.

## Boot Listener and Controlled Exit

The currently installed service uses `scripts/select_d2_launcher.py --joystick-profile auto`, loads ROS once at startup, and directly exec-bridges to native ROS control after controller input. It does not spawn a new ROS launch wrapper per operation.

See [Controllers](GAMEPAD_CN.md) and [Field Operations](OPERATIONS_CN.md) for complete mappings, selection, readiness, and exit. Normal Select / SA requests perform controlled lie-down/exit; ordinary Passive cleans up directly; startup is canceled. Ctrl+C, input faults, and hardware protection can interrupt this path without guaranteeing lie-down completion.

Current service auto-selection differs from new-installer defaults: omitted script profile defaults to xbox; manual ROS launch accepts only xbox / literadio4, not auto. After reinstalling the launcher, inspect final ExecStart/drop-ins with `systemctl cat d2-select-launcher.service`; maintenance procedures are in the controller guide.

```bash
# Read-only queries
systemctl status d2-select-launcher.service --no-pager
systemctl cat d2-select-launcher.service
journalctl -u d2-select-launcher.service -f
```

Launcher reports: `~/deployment-logs/d2-select-launcher/exit-*.txt`. An active service does not mean hardware readiness. After installed configuration changes, restart the listener to reload its environment only while control is stopped. See [Troubleshooting](TROUBLESHOOTING_CN.md) for logs, raw output, and unconfirmed exits.

## Parameters

| Parameter | Default and Meaning |
|---|---|
| `mode` | `rl`; alternatively `stand` |
| `keyboard_enable` | true for normal entry, false for headless entry |
| `joystick_profile` | `xbox`; alternatively `literadio4`; manual launch rejects `auto` |
| `sys_joystick_device` | Empty by default; profile selects `/dev/input/d2-gamepad` or `/dev/input/d2-literadio4`; explicit override supported |
| `test` / `simulate` / `simulate_rt` / `check_config` | All false; simulate_rt requires simulate |
| `duration_s` | 0 means unlimited duration |
| `config` / `motion_config` / `mapping_config` / `policy_bundle` | Empty lets the bridge choose installed configuration/model; current default motion is `d2_motion_v1.yaml`, see [Baseline](CURRENT_STATE_CN.md) |
| `csv_output` | Explicit CSV path; empty RL uses deployment-logs, empty stand writes no CSV |
| `events` / `fault` | Software simulation only, for offline acceptance |

Launch sets OMP/OPENBLAS single-threaded. ONNX Runtime uses built install RPATH; ordinary ROS setup suffices without an extra environment script.

## Input and Navigation

Keyboard reads control-terminal `/dev/tty`, supporting SSH -t and tmux without xterm.
Retains 0, 1, 9, P, WASD/QE, Space, x/Esc; controller retains A, B, RB+Up, LB+X, and stick mapping.
Keyboard N or release of Xbox X alone toggles navigation. X confirmation waits for release so both X→LB and LB→X trigger damping only.

LiteRadio 4 has no navigation toggle. Manual mode is default; receiving Twist neither stands up, enters RL, nor selects navigation. Navigation applies x/y/yaw only in RL, sharing keyboard/controller target limits ±2 m/s, ±1 m/s, ±2 rad/s. Smoothing uses the current motion configuration's `velocity_control`; see [Velocity Processing](VELOCITY_CONTROL_CN.md).
Switching clears old targets; RL entry also waits for new external input. During navigation, manual velocity keys/sticks do not override external velocity; stand-up, return-to-stand, lie-down, damping, and exit remain available.
Twist freshness uses receiver monotonic time; non-finite values are invalid commands. After 300 ms without updates, targets zero and existing deceleration/ReturnStand returns to Stand. An already requested lie-down is not overwritten. Input remains locked; resumed publication does not automatically take over. Re-enable via N/X, then enter RL with 1/RB+Up. P enters existing damping and exits navigation.

No independent keyboard node, keyboard heartbeat, `/joy`, or custom message/service package. Existing controller-reader local fault checks remain. A detached tmux process keeps running; process survival is not operator presence.

## ROS Feedback and Logs

| Interface | Type and Meaning |
|---|---|
| `/cmd_vel` | geometry_msgs/Twist; reads only linear.x/y and angular.z; other axes are not executed |
| `/joint_states` | sensor_msgs/JointState; measured q/dq/tau for 12 joints, approximately 50 Hz |
| `/imu/data` | sensor_msgs/Imu; valid orientation and body-frame angular velocity, frame base_link, approximately 50 Hz; no acceleration measurement, marked covariance[0]=-1 |
| `/diagnostics` | diagnostic_msgs/DiagnosticArray; FSM, ready, running, mode, input source, navigation timeout, requested/applied velocity, faults; immediate on changes, otherwise 1 Hz |
| `/rosout` | ROS logs; state transitions, operations, and faults |

Feedback comes from actual control-thread snapshots. Stale snapshots are not republished as new data; stand has no IMU publisher. Software mode explicitly reports simulation=true in diagnostics.
ROS executor/DDS use ordinary scheduling, preferably CPU 0–3. Fixed-size latest snapshots and bounded event queues connect them to control threads; the control loop never calls ROS publish/spin.

Terminal retains D2 colored status and same-line progress; CSV retains lite asynchronous implementation. Interactive launch displays directly to the control terminal while plain-text events also go to launch logs. Non-TTY output has no ANSI. Progress refreshes are not published to rosout.
Launch prints its log directory. After STOP/parameter restoration, native control writes `d2-exit-report.txt`. Abnormal exit or a missing success report makes launch exit nonzero without automatic restart. Ctrl+C waits for native cleanup before closing ROS.

## RL Runtime Exceptions Enter Existing Passive Damping

RL runtime protection exceptions clear velocity requests, stop the policy, and enter existing `Passive`, adding no FSM state. These include motor-feedback timeout, overheating, faults, abnormal mode, speed/torque/position violations, invalid IMU, CAN send failure, control-loop timeout, invalid control data, and ROS-thread exit. Disconnected/faulty motors receive individual STOP requests; remaining fresh, healthy motors reuse pure damping (Kp=0, target velocity=0, feedforward torque=0, Kd at most 3, constrained by speed/torque limits). **No additional time limit applies: continue until exit is requested or damping cannot be maintained; use Ctrl+C in manual control or Select/SA through the launcher.** Exit performs STOP, confirmation, and restoration, retaining the fault exit code.

During damping, each motor is checked for 20 ms feedback freshness, faults/mode, temperature, speed, measured torque, and enabled position limits. New faults/send failures immediately exclude that motor and request STOP. Excluded motors are never re-enabled even if communication recovers; controller/navigation input cannot resume RL. Pure motor damping does not require IMU/ROS, so healthy motors may continue despite those failures. Ctrl+C, launcher/other exit signals, damping-loop deadline >10 ms, inability to read/send, or no healthy motors triggers STOP. An explicitly nonzero `duration_s` still limits total runtime; default 0 has no duration limit.

This shared exit applies only after RL hardware initialization. Startup qualification, normal exit, and stand entry are unchanged. Damping only slows joints; it does not control lie-down or guarantee smooth ground contact after losing leg support. Actual effects require field verification.

Terminal and available `/diagnostics` report faults. CSV `Passive` fault rows record per-motor feedback age, `damping_mask` (planned damping), and `transmitted_mask` (kernel-accepted sends), using existing joint-order bits 0–11. Kernel acceptance does not prove motor receipt; final STOP confirmation is still checked.

Motor fault/abnormal mode (code 3) additionally prints `raw motor fault sources` when entering damping. `motor_faults` separately records latest nonzero Type2 fault bits, latched Type21 fault, and their ages, avoiding confusion between protocol-specific meanings of `2`. This diagnostic history does not drive protection. Type2 bit 1 means overcurrent; Type21 fault bit 1 means driver-chip fault. Detailed driver causes require vendor-supported diagnostic interfaces.

## Offline Acceptance

```bash
ctest --test-dir build/d2_deploy --output-on-failure
ctest --test-dir build/rl_sar --output-on-failure
python3 -B scripts/test_d2_ros2_integration.py --output-dir /tmp/d2-ros2-check-$(date +%s)
python3 -B scripts/test_d2_gamepad_integration.py --output-dir /tmp/d2-gamepad-check-$(date +%s)
```

ROS2 integration tests use isolated ROS domains/software backends and real terminal keys through PTYs, verifying velocity sources, timeout/re-enable, feedback, logs, window size, Ctrl+C, and terminal restoration. Controller integration uses simulation-only FIFO fixtures. These do not establish physical-motor or wireless-loss acceptance.
