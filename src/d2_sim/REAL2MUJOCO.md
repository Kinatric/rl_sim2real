# D2 Real-Robot Motion Mapping: STOP CAN / Direction Verification

```bash
cd /home/navbot/project/rl_sim2real
CMAKE_BUILD_PARALLEL_LEVEL=1 ./build.sh -mj
./scripts/real2mujoco_d2.sh
```

On Windows, connect to 192.168.0.138 using MobaXterm SSH, start the X server, and enable X11-Forwarding.
In that SSH terminal, first run `xclock` to verify window display, then run the command above. Preserve the DISPLAY set automatically by SSH.
Use only with the controller stopped and the robot supported. The tool sends ordinary STOP, removing motor drive force;
then slowly move each leg by hand. The corresponding window joint should move in the same direction. Do not simultaneously run stand/lie, policies, motor services, or zeroing tools.

## Display and Protocol

- Independent entry point, separate from policy physics simulation in `sim_d2.sh`. No ROS or ONNX inference.
- The final send boundary permits only ordinary STOP from host ID 0 (type 4, all-zero data) and mechPos
  parameter `0x7019` queries (type 17). It does not enable motors or send MIT control, parameter writes, fault clearing, or zeroing commands.
- STOP is sent once per second; angles are queried at 50 Hz only after stopped feedback. Exit sends STOP again and releases all CAN / serial locks.
- Shares the controller's `/tmp/d2-can-canN.lock` and motor-tool `rs06-canN.lock` files in their runtime directories;
  known controller processes are also checked before startup. Occupied locks reject startup.
- Updates MuJoCo `qpos` by joint name, calls only `mj_forward`, and performs no physics integration; body position is fixed at `(0,0,0.4)`.
  Atom IMU synchronizes orientation but cannot display actual room-relative robot translation.
- The terminal shows original `raw`, model `q`, current multi-turn alignment `turns`, full-turn correction count `turn_updates`, faults, STOP confirmation, and data status.
  The window shows each joint's status. After 200 ms without updates, the last pose is retained and marked MISSING/STALE.
  Initial poses for unread joints are display placeholders, not real measurements.

## Wiring and Direction Configuration

Uses `src/d2_deploy/config/d2_mapping.yaml`, leg order FL / FR / RL / RR:

| Leg | CAN | hip / thigh / calf ID | direction |
|---|---|---|---|
| Front left FL | can1 | 1 / 2 / 3 | -1 / -1 / -1 |
| Front right FR | can0 | 1 / 2 / 3 | -1 / +1 / +1 |
| Rear left RL | can2 | 1 / 2 / 3 | +1 / -1 / -1 |
| Rear right RR | can3 | 1 / 2 / 3 | +1 / +1 / +1 |

Model-angle formula: `q = direction × (aligned_raw - offset_rad) / external_ratio`.
At startup, model joint ranges select a unique multi-turn feedback alignment, kept only in memory.
By default, discrete full-turn feedback jumps are corrected during operation. The previous reading must be valid within 200 ms, and raw-angle change must be
an integer multiple of 2π plus a residual no greater than 0.25 rad. The new turn count must place the angle within the model range/reading tolerance
and keep model-angle change within `0.25/external_ratio` rad of the previous value.
Only then is `turns` updated and `turn_updates` incremented; original `raw` is unchanged.
A full turn accumulated through continuous physical rotation is not mistaken for a feedback jump; unalignable or truly out-of-range values are not clipped.
Add `--fixed-turns` to retain D1's original fixed startup-turn behavior for raw-jump comparisons.
`TURN_ALIGNMENT_ERROR` means the pose cannot be uniquely aligned; inspect configuration and mechanical posture.
The current `calibrated: false` displays UNCALIBRATED. This tool does not automatically calibrate or rewrite configuration;
verify CAN, IDs, and positive directions before using the existing calibration procedure.

Calf `feedback_tolerance_rad: 0.01` also drives display hints: outside the strict model range but within reading
tolerance, display `LIMIT_TOLERANCE` without changing model limits or feedback angles. Only beyond tolerance is
`OUT_OF_URDF_LIMIT` shown. For example, calf `q=-2.723` is within tolerance of lower limit `-2.72`.
Front-right thigh `q=3.853` becomes `-2.430` after subtracting 2π; neither lies within `[-1.57,3.49]`.
Full-turn correction cannot replace direction/zero-offset checks for this pose.

Dedicated IMU display configuration: `src/d2_deploy/config/d2_mapping_imu.yaml`.
`mount_rpy` is body_from_imu in radians, applied once; startup orientation is not automatically zeroed.
Rotate the body to check roll / pitch / yaw separately. For a different device path, use
`--imu-device /dev/serial/by-id/<actual-device>`; add `--no-imu` to inspect legs only.

## CAN Preparation

The tool only checks interfaces and does not automatically configure them. On initial board 138 deployment, can0..can3 were all DOWN.
After stopping the original controller, run the following on DOWN interfaces requiring configuration:

```bash
for bus in can0 can1 can2 can3; do
  sudo ip link set "$bus" type can bitrate 1000000 fd off restart-ms 0
  sudo ip link set "$bus" up
done
ip -details link show type can
```

Requires classic CAN, 1 Mbps, MTU 16, UP, and ERROR-ACTIVE.
If an interface is already UP and compliant, run the tool directly; do not reconfigure a live bus.

## Validation Without Hardware Access

```bash
./scripts/real2mujoco_d2.sh --check-model
./scripts/real2mujoco_d2.sh --preview             # Synthetic motion, explicitly labeled OFFLINE PREVIEW
./scripts/real2mujoco_d2.sh --preview --auto-close
./scripts/real2mujoco_d2.sh --preview --headless --duration 2
ctest --test-dir build_sim -R '^d2_mapping' --output-on-failure
```

`--scene XML` replaces the scene; default flat terrain supports mapping checks.
The camera uses official-window mouse controls. This entry has no stand/lie, policy, or physics-run keys.
Close the window or use Ctrl+C to exit. `--headless --duration 10` supports stopped-state terminal diagnostics;
without `--preview`, it still sends STOP and angle queries.

Automated tests cover STOP/query allowlisting, feedback host and CAN/ID distinction, STOP confirmation, invalid/stale data,
direction/zero offset/gear ratio, multi-turn alignment, model coordinates, and IMU rotation axes. Offline preview does not establish correct wiring.
Physical acceptance requires an operator to move all 12 joints individually, rotate the body, and observe the correspondence.

## Rollback

Exiting the tool restores access to original entry points; motor parameters, zero positions, policies, and controller configuration are unchanged.
Temporary pre-deployment source backups from 2026-10-03 were removed on 2026-10-06 according to the confirmed inventory; current source and history are retained in project Git.
For source rollback, first preserve current changes, verify configuration, choose a Git version, and rebuild. Generated libraries/build directories remain Git-ignored.

## 2026-10-03 Deployment Acceptance Record

- WSL x86_64 and board 138 ARM64 both built and installed successfully using existing MuJoCo 3.3.7.
- All 252 mapping checks passed, including raw CAN protocol, 12 joints, directions/offsets, multi-turn alignment,
  stale freezing, UI-reset retention, native IMU decoding/CRC/duplicate timestamps, and mounting orientation.
- Model checks, hardware-free preview, and existing `sim_contract` / `model_check` regressions passed.
- Board 138 correctly rejected startup for DOWN CAN, controller ownership, duplicate mapping, and invalid durations.
- Windows MobaXterm X11 checks exercised preview window, camera, preview label, close-to-exit, and terminal Ctrl+C.
  Exit logs confirmed physics time 0; preview opened no CAN/IMU.
- During source deployment, all 13 pre-existing modified/untracked files retained identical SHA-256 values; nothing was deployed to board 172.
  Final rechecking found concurrent updates to README, CAN ID script/tests, and motor-tool docs, plus a new CAN ID test;
  these were not changed or reverted here. Temporary pre-deployment backups were removed on 2026-10-06.
- Manual correspondence and positive-direction checks for all 12 physical joints, plus IMU mounting direction, still await field verification.
  CAN interfaces remained DOWN and no physical frames were sent. The device path was confirmed present; real-feedback acceptance was not claimed.
- Existing physical-simulation failures at 0.1 commands are outside this entry point. The policy and its acceptance results were unchanged.

## 2026-10-03 Full-Turn Jump Review

Verified latest LAN D1 commit `910626ceee9620acf41a66b76f68d862afee19c3`:
its current implementation selects turns at startup; four historical `+2π` zero offsets were removed after re-zeroing.
This change retains existing offsets and adds discrete full-turn alignment plus calf reading-tolerance hints to the independent display entry.
Tests add D1 measured power-cycle samples, positive/negative/multiple-turn discrete jumps, small-motion and direction preservation,
rejection of corrections from stale samples, continuous physical full turns, fixed-turn comparisons, and user-log range diagnosis.
WSL x86_64 and board 138 ARM64 both built/installed successfully; 310 mapping checks plus model/offline-preview tests passed.
This was software-sample validation only; no real-device reads or motor commands were started.
