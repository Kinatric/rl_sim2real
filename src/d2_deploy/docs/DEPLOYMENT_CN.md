# RK3576 D2 Deployment and D2W Extension

> Maintainer reference. See [Field Operations](OPERATIONS_CN.md) for daily use, [Log Troubleshooting](TROUBLESHOOTING_CN.md) for faults, and the [Onboard Baseline](CURRENT_STATE_CN.md) for current defaults/models. Dated sections record changes at that time, not current full-scope real-robot acceptance.

Working directory: `/home/navbot/project/rl_sim2real`. Target: ROS 2 Jazzy, ARM64, headless CPU inference.
Initial deployment results: `ACCEPTANCE_CN.md` in this directory. Current layout and common entry points: project root README.
Source inventory and initial inference results: this directory's `evidence/`. Current version, revalidation, and logs: workspace `log/`.
Historical measurements: `/home/navbot/deployment-logs/retained-hardware-20261006/`; old-directory cleanup records: Git commit `36a046c`.

## Environment, Configuration Checks, and Maintenance Builds

The builds below update generated artifacts. Run only after control and other builds exit; these are not daily startup steps. A new board requires ROS 2 Jazzy, build tools, and `libmodbus-dev`; see [Dependencies](../../../library/packages/README.md) for offline ONNX packages.

```bash
cd /home/navbot/project/rl_sim2real
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 pkg executables rl_sar
ros2 pkg executables d2_deploy

# Check configuration/model only; do not open CAN/IMU or enable motors
ros2 launch rl_sar rl_real_d2.launch.py test:=true check_config:=true
ros2 launch rl_sar rl_real_d2.launch.py mode:=stand test:=true check_config:=true

# Production configuration has not completed hardware acceptance; native exit code 2 and nonzero launch exit are expected
ros2 launch rl_sar rl_real_d2.launch.py check_config:=true
ros2 launch rl_sar rl_real_d2.launch.py mode:=stand check_config:=true

# Pure software interface tests, not MuJoCo physics simulation
ros2 launch rl_sar rl_real_d2.launch.py simulate:=true duration_s:=5
ros2 launch rl_sar rl_real_d2.launch.py mode:=stand simulate:=true duration_s:=5

# Rebuild (temporary 4 GiB swap, single-threaded, removed afterward)
sudo bash scripts/build_with_swap_d2.sh
bash scripts/verify_d2.sh
```

The unified entry point may also run directly:

```bash
ros2 run rl_sar rl_real_bridge --robot d2 --mode rl --test --check-config
ros2 run rl_sar rl_real_bridge --robot d2 --mode stand --simulate --duration-s 5
ros2 launch rl_sar rl_real_d2.launch.py test:=true check_config:=true
```

`rl_real_bridge` replaces itself with the D2 program through `execv`, leaving one control process with the same PID, standard input, and signal path.
It does not fall back to Unitree or unimplemented robots. ROS launch provides complete control; SSH/tmux keyboard input reads /dev/tty directly. See [Single-Node ROS2](ROS2_CN.md).

`--test` alone enters real-hardware testing and may enable motors; it is not read-only. This acceptance used only `--test --check-config` or `--simulate`.
This deployment does not include hardware-motion acceptance. Production startup remains constrained by configured `commissioned` and watchdog acceptance records; RL also requires IMU calibration.

## RL Feedback Speed Limit (2026-10-03)

At the user's choice, all twelve joints in `hardware_rl31500.yaml` and `rl31500_simulation.yaml` use `max_velocity_rad_s` of 50 rad/s. Runtime checks use absolute feedback speed. This is a protection threshold, not a command to move at 50 rad/s. Standalone stand/lie configuration retains its original values.
The policy entry validates speed thresholds as finite, positive, and within existing CAN encoding range (50 rad/s). Other limits, torque, temperature, communication, and IMU checks remain unchanged. Only software verification was performed; this does not establish real-robot acceptance at that speed.

## Standalone Stand/Lie Without IMU (2026-10-03)

`ros2 launch rl_sar rl_real_d2.launch.py mode:=stand test:=true` uses only twelve-motor feedback, without opening the IMU serial port or checking IMU calibration, freshness, quaternion, or body tilt. RL IMU reading/validation remains enabled.
Legacy stand YAML retains IMU, IMU-thread, and tilt fields for compatibility, but the stand/lie entry ignores them and also permits omission. Stand CSV retains IMU columns, using zero timestamps and `imu_connected=0` to indicate nonuse.
CAN/feedback freshness, faults, joint limits, speed, torque, temperature, control timeouts, STOP, and parameter restoration remain checked. Unfilled motor fields and motor-acceptance gates in production `hardware_stand.yaml` still block startup without `--test`.

## USB Controller

RL and standalone stand/lie use in-process controller reading through `rl_real_d2_headless.launch.py`; `sys_joystick_device` selects the device. See the [Controller Guide](GAMEPAD_CN.md) for tmux, CAN initialization, and button combinations.

## Terminal Keys

Hardware acceptance remains pending; use `--simulate` to inspect these interactions. `0` enters stand-up/standing, `9` lies down,
`P/p` enters passive damping, and `x`, Esc, or Ctrl+C exits with existing stop cleanup.
In RL, `1` enters policy from Stand. W/S, A/D, and Q/E adjust forward/back, lateral, and yaw requests;
Space zeros velocity requests. Standalone stand/lie does not run a locomotion policy.

## Directory Conventions

Workspace top level retains `src/` (six onboard packages plus independently built `d2_sim`), `policy/` (policies/reference samples), `library/` (project runtimes), and `scripts/` (build/launch/check tools).
colcon uses `build/`, `install/`, and `log/`; these generated directories and extracted inference runtimes are excluded from Git. Pinned onboard ONNX Runtime packages and SHA256 manifests in `library/packages/` are committed with source. After cloning, run `python3 -B scripts/prepare_d2_deps.py` offline, or let `scripts/build_d2.sh` prepare them automatically.
Deployment documentation is in `src/d2_deploy/docs/` and installed with D2; the original top-level `deployment/` is archived.
Regenerate the installed environment at standard paths; do not simply rename old `install_d2/` and reuse it.

## Architecture and D2W Integration

| Package | Responsibility |
|---|---|
| robot_core | Variable-actuator-count hardware interfaces and shared FSM/logging foundations |
| robstride_can | Original RS06 encoding, feedback parsing, and SocketCAN library |
| atom_imu | Atom protocol, serial access, and standalone ROS diagnostic node |
| d2_deploy | D2 motions, policy, configuration, and real/software backend adapters |
| rl_sar | Unified entry point and single-node ROS2 control launch |
| yde_bms | Independent RS485 battery acquisition and ROS diagnostics |

`robot_core::HardwareInterfaceBase` descriptions, states, commands, lifecycle, and per-actuator send results are used on D2's actual runtime path.
State/command coordinates use joint- or wheel-side SI units: rad, rad/s, Nm; PD gains apply on the same coordinate side.
The D2 adapter converts commands to motor coordinates and calls the original RS06 backend, retaining startup position alignment, parameter verification, STOP confirmation, and restoration.
Control buffers are allocated at initialization. Feedback temperature, faults, drive mode, timestamps, and CAN health are fully retained.
The original D2 snapshot has no acceleration field, so shared state uses `acceleration_valid=false`; zero-fill is not treated as a valid measurement.

The interface defines leg-joint/wheel types and position PD, velocity, and passive-damping modes. D2 declares only position PD/damping and strictly requires 12 leg joints.
Shared-interface tests use 12, 16, and 20 fake actuators including wheels; these do not mean real D2W is deployed.

Future D2W needs actual wheel-motor protocols/limits, actuator mapping, wheel-leg motion flows, model dimensions/observation layout, and policy validation data.
Register D2W with the unified entry after adding its adapter/control entry. Multiple bridge processes are unnecessary, and D2's 450→12 model cannot be reused directly.

## Current Configuration and Historical Sources

Current default motion file: `d2_motion_v1.yaml`; active policy is identified by actual SHA256. See the [Onboard Baseline](CURRENT_STATE_CN.md) for complete verification, hardware-check switches, and validation scope. `d2_mujoco.yaml` remains a separate configuration, no longer the bridge default. Deployment does not link MuJoCo; standalone simulation builds separately.

Initial port sources: `yongqingzs/rl_sim2real` commit `0f59f5f2fbcc04e72ae6ec6aa2662fcb6aadea10` and `lixiang/D1_rl_sar` commit `b85f2cc007c016e5c0f2bf4755c79dce7ca6e843`. Source manifests/initial inference records are in `evidence/`; the 31500 source-model hash there is not the current active-model hash.

Production `commissioned`, IMU calibration, and pending watchdog acceptance flags do not automatically change after software success. Supervised tests use explicit test configurations. After calibration/model replacement, recheck directions, zero offsets, joint order, and acceptance conditions.

## IMU Angular-Velocity Direction Correction on Current Board 138

In the 2026-10-03 fall logs, X/Y angular velocities inferred using the control program's quaternion convention
were opposite to received gyro X/Y, while Z generally agreed. At the user's request, software input was corrected directly:
`imu.gyro_sign: [-1, -1, 1]` in `hardware_rl31500.yaml` negates raw X/Y angular velocity.
This occurs before mounting rotation `mount_rpy`; quaternion, acceleration, joint directions, and software zeros remain unchanged.
If omitted, the field defaults to `[1, 1, 1]`; only three `+1` or `-1` values are allowed. It is not a unified mounting rotation.
Enabled only for current real-robot RL configuration. Stand mode still opens no IMU, and MuJoCo does not enable the correction.
Startup prints `IMU gyro_sign (sensor XYZ)=-1,-1,1`; RL CSV `wx/wy/wz` records corrected body angular velocities.
The independent read-only probe retains raw diagnostic semantics and does not automatically apply this correction.
This round only built/deployed; at the user's request, no new tests or real motion were run. Fall causes and correction effectiveness remain unaccepted on hardware.

## Acceptance and Logs

`verify_d2.sh` runs software only: selected onboard-package tests, 160 offline reference cases, 100 repeated inferences, configuration checks, software state transitions, and fault injection.
Reference tolerance: `abs(actual-expected) <= 1e-5 + 1e-4*abs(expected)`.
Passing tests establishes only their software assertions. Current RL runtime faults may enter Passive fault damping and wait for exit. See [ROS2 Exception Handling](ROS2_CN.md); historical normal-exit descriptions must not replace current fault interpretation.

Independent maintenance checks use `scripts/imu_readonly.py` and `scripts/can_readonly.sh`, separately from motor control. The latter sends no motor frames but requires initially DOWN interfaces and changes interface state/listen-only; it is not a nonintrusive runtime query.
CAN listening uses listen-only for 10 seconds per channel, prohibits frame transmission, and restores DOWN afterward. No received frames does not prove healthy motor communication.
The standalone Atom diagnostic node's onboard parameters are `src/atom_imu/config/rk3576.yaml`, loaded after installation by the matching launch file.
The standalone IMU diagnostic node cannot share the data serial port with real control.

Current board 138 runs RT kernel `6.1.75-rt16-navbot`. Offline latency, real-time permission tests, and software-backend success do not replace motor-connected timing, watchdog, and motion acceptance.

## Backups and Rollback

Complete 2026-09-30 backups, old source/SDK/runtime copies, and directory-reorganization backups were removed on 2026-10-06 according to the confirmed inventory.
Original archive-restoration commands are no longer available; current Git history, policies, dependencies, and build/install directories remain.
System `librknnrt.so` was unchanged by cleanup; initial system-dependency change logs remain at
`/home/navbot/deployment-logs/retained-hardware-20261006/first-deployment-20260930/logs/dependencies-d2.log`。

For source rollback, stop control/build processes, preserve current changes, select the intended Git version, and redeploy through the normal build workflow.
Independently verify joint mapping, zero offsets, models, and hardware protection. Retained measurement records are not installation packages to overwrite the current environment.
System dependencies, serial groups, and realtime limits are not automatically undone by source rollback; system rollback requires its own corresponding backup.
Historical measurements remain at `/home/navbot/deployment-logs/retained-hardware-20261006/`.
