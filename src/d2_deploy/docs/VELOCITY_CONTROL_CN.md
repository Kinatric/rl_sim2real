# Controller, Keyboard, and Navigation Velocity Processing (2026-10-08, Response V2)

This update fixes the input layer's long tail: the old implementation used 0.5 m/s² for both acceleration and deceleration, continuing nonzero commands for approximately 4 seconds after release at 2 m/s. Input processing is now separate from the policy, with startup modes `linear` and `ruckig`. Linear zeros commands over 100 ms; Ruckig 0.15.3 generates velocity S-curves, taking at most 1 second after full release/reversal and finishing sooner at low speed. Actual body stopping is handled by the current policy. See the [V2 Report](RESPONSE_V2_20261008.md) for parameters, comparisons, and deployment criteria.

Implementation: `include/d2/velocity_control.hpp` and `include/d2/velocity_inputs.hpp`. Real-robot `RL31500` and standalone MuJoCo share these layers, the policy FSM, and `bounded_target`. The old class name is retained for compatibility and does not identify the current training iteration.

## Configuration and Behavior

This section records Response V2 parameters. The current onboard bridge defaults to `config/d2_motion_v1.yaml`; standalone simulation and explicit overrides may use `config/d2_mujoco.yaml`. See the [Current Baseline](CURRENT_STATE_CN.md) for actual entry points and hashes. Parameters are validated at startup, not hot-reloaded; historical values below do not replace the effective configuration.

| Item | Default |
|---|---|
| Independent axis limits | Forward/back ±2 m/s, lateral ±1 m/s, yaw ±2 rad/s |
| Acceleration | x/y 0.5 m/s², yaw 1 rad/s² |
| Same-direction deceleration / release | `linear`: at most 100 ms; `ruckig`: replans partial release, zeros full release/reversal within 1 second |
| Reversal | Each axis decelerates to zero, holds zero command at least 20 ms, then accelerates oppositely |
| Deadzone and curve | 0.05; after remapping, `(1-expo)*u + expo*u³`, expo=0.5 per axis, preserving full-stick output |
| Centered takeover | Velocity sticks centered continuously for 100 ms; excludes mode-combination buttons such as RB and D-pad |
| A/B stopping | After command zeroing, hold RL zero command for 1 second, then perform the original stand/lie transition |
| Navigation timeout | 300 ms; latch stop and return to Stand; manual re-selection required |

V2 configuration: `acceleration: [0.5, 0.5, 1]`, `deceleration: [3, 1.5, 3]`, `acceleration_jerk: [5, 5, 10]`, `deceleration_jerk: [15, 7.5, 15]`, `stop_timeout_seconds: 1.0`, `joystick_expo: [0.5, 0.5, 0.5]`. Expo defaults to zero, accepts 0–1, and applies only to controllers; keyboard, navigation, and physical-velocity simulation events are not remapped. Linear-axis units are m/s² and m/s³; yaw uses rad/s² and rad/s³. `deceleration_seconds: 0.1` applies only to linear mode.

Ruckig uses three independent one-dimensional velocity planners, replanning only when targets change and continuing from current output velocity/acceleration. Renewed input first smoothly removes existing deceleration before applying startup acceleration, avoiding slow cancellation from small startup jerk. Partial release replans normally without a zeroing deadline. Only full release or reversal starts each axis's 1-second zeroing budget; repeated zero inputs do not extend it, while ordinary renewed input can cancel it. Predicted deadline misses or planning errors use linear fallback and log the reason. Fault fallback and output limits take precedence over jerk continuity. Ruckig velocity mode does not enforce velocity limits, so the outer layer always limits targets/outputs and continues from the actual constrained state at a boundary.

Startup setting: `velocity_control.mode: linear|ruckig`; no runtime hot switching. YAML changes require restart. Ruckig source is pinned in `library/ruckig`; shared CMake rules force static compilation and disable cloud, examples, Python, and upstream tests. No network service is required.

All three axes may simultaneously reach full scale; no combined limit is applied. Axes are independent. Repeated identical targets do not restart trajectories, and new zero targets during full release/reversal do not extend deadlines. During A/B stopping, neither sticks nor navigation can restart motion. P/LB+X and faults still immediately enter existing damping protection.

Controller axes use a shared SPSC triple-buffer latest-value mailbox. Button edges retain FIFO and original priority: damping, lie-down, stand, RL, navigation. USB initialization first completes centering. After motor preparation, only a brief new-snapshot acquisition and old-button clearing occur; the motor loop never blocks waiting for the operator. Centering for RL entry, remote re-entry, and navigation handback occurs inside the control loop.

Source switching first decelerates, then establishes a new input-time boundary when deceleration completes, discarding commands queued before/during the switch. Handback from navigation requires renewed stick centering; keyboard requires new keystrokes. Timestamp validation uses monotonic time after snapshot acquisition to avoid misclassifying concurrent publication as future input.

## Model, Interfaces, and Logs

This update pins the existing 31000 export, SHA256:

`a749be09cec7a10d73ae33d43076fe28ceccee38f102236317bde2085f07dc45`

Hardware and MuJoCo verify loaded bytes against shared `policy_sha256` and validate float32 `history[1,450] → action[1,12]`. Hardcoded iteration metadata is not required. Model, observation scaling, 10-frame history, policy PD, and training task are unchanged. History shifts by existing rules and is not cleared on stick release.

ROS `Twist` is unchanged. Existing CSV fields remain, with appended `input_source`, `input_stamp_ns`, `input_gate`, `stop_reason`, and three `velocity_phase_*` fields. Added fields include `velocity_mode`, `cmd_ax/ay/aw`, `velocity_plan_us_*`, `velocity_fallback_*`, `velocity_fallback_count_*`, and `velocity_clamps_*`. Planning time is each axis's latest planning duration in microseconds; counters reset with control state. Hardware also records `joystick_reader_stamp_ns`, `joystick_event_stamp_ns`, and `wireless_link_status`.

`wireless_link_status` explicitly remains `unknown`: a joydev thread heartbeat proves only that the reader runs, and last-event time cannot establish wireless connectivity while a stick is held. USB disconnects and reader stalls retain existing fault handling.

Standalone MuJoCo adds `--input joystick|keyboard`, `--joystick-device`, `--velocity-events time:vx:vy:yaw,...`, `--friction`, and `--hardware-config`. Automated velocity events use physical units, model continuously published state, and pass through the same centering gate/processor. The real controller Reader applies deadzone/expo mapping exactly once first. `--hardware-config` reads only joint-protection parameters; standalone simulation has no CAN/IMU backend.

## Build and Regression

Run in Linux:

```sh
./build.sh -mj
ctest --test-dir build_sim --output-on-failure \
  -R 'joystick_reader|d2_velocity_control|d2_ruckig_velocity|d2_gamepad|d2_navigation|d2_shared_controller|sim_contract|model_check|sim_terrain'
ctest --test-dir build_sim --output-on-failure -R '^velocity_(dynamics|preplan)$'
```

`velocity_preplan` replays all 9 retained planning-stage failures using the same native controller and criteria. For slower V2 startup, original release times are shifted 3 seconds later, preserving phase and original failure records. The complete dynamics matrix can also run directly:

```sh
./build_sim/velocity_regression log/response_v2/common-v2.json --common
./build_sim/velocity_regression log/response_v2/full-v2.json
# With previous source and YAML saved, the same measurement program can build a baseline comparison:
python3 src/d2_sim/tests/build_response_baseline.py build_input/response_v2_baseline
./build_input/response_v2_baseline/velocity_regression log/response_v2/common-v1.json --common --config build_input/response_v2_baseline/v1.yaml
```

`--common` runs 384 common-operation cases. `--velocity-mode` is a simulation/regression startup override; hardware uses shared YAML. Default release is at second 13 plus phase offset, requiring a stable target command for at least 1 second. Body stopping requires horizontal speed <0.1 m/s and yaw <0.15 rad/s for 0.3 seconds, reporting interval start and confirmation separately.

`--quick` runs only 12 smoke cases and cannot replace the full matrix. Any dynamics failure returns exit code 1, retaining all cases without expected-failure or skip markings. `real_robot_full_range_accepted` remains false; simulation success never automatically establishes real-robot acceptance.

Software tests include the actual Reader thread and a FIFO joydev test double, checking that release snapshots stay current after a reader pause exceeding old queue capacity, short button edges, sustained stick input, and USB disconnect. The double is active only in explicitly `--simulate` processes with a specified FIFO and is not installed.

See the [V2 Report](RESPONSE_V2_20261008.md) for comparisons, failures, and response curves. Installation status follows the V2 deployment record. Software/simulation success is not full-scope real-robot acceptance; deployment performs configuration checks without automatically starting physical motion.

Older research/reports are available at Git commit `36a046c`. `ruckig-validation-20261007.json` remains the V2 report generator's historical baseline; regression failure fixtures are retained.

## Design References

- [Nav2 Velocity Smoother](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_velocity_smoother/): separate acceleration/deceleration settings; closed-loop smoothing requires timely odometry. This robot lacks reliable measured body linear velocity, so processing is open-loop at the command layer.
- [Walk These Ways command profile](https://github.com/Improbable-AI/walk-these-ways/blob/master/go1_gym_deploy/utils/command_profile.py): separates operator velocity targets from policy execution. The 100 ms value here comes from this robot/model's simulation, not a universal quadruped parameter.

- [Official Ruckig 0.15.3 Velocity Example](https://github.com/pantor/ruckig/blob/v0.15.3/examples/05_velocity.cpp): this implementation uses a pinned version, independent axes, and entirely local velocity trajectories.
