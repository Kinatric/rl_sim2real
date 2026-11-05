# Current Onboard Baseline and Validation Scope

[Documentation Index](README.md) · [Field Operations](OPERATIONS_CN.md)

Verified on 2026-10-15. Device: `192.168.0.138`; source directory: `/home/navbot/project/rl_sim2real`; Git HEAD at verification: `1884b1b`. Source commits, installed files, and machine service configuration are three distinct layers; HEAD alone does not represent the entire deployment state.

## Current Entry Points and Configuration

| Item | Verified Result |
|---|---|
| Platform | RK3576 / ARM64 / ROS 2 Jazzy, CPU ONNX inference |
| Daily entry point | `d2-select-launcher.service` → `rl_real_bridge --ros` → native control process |
| Controller | Installed drop-in specifies `--joystick-profile auto`; omitting the script argument still defaults to xbox |
| Default motion configuration | Bridge source defaults to `install/share/d2_deploy/config/d2_motion_v1.yaml`; explicit arguments may override it |
| Policy location | Source: `policy/d2_active/policy.onnx`; installed: `install/share/d2_deploy/policy/d2_active/policy.onnx` |
| Policy SHA256 | `a749be09cec7a10d73ae33d43076fe28ceccee38f102236317bde2085f07dc45` |
| Hash consistency | Both model files are byte-identical; source and installed `d2_motion_v1.yaml` specify this hash |
| Control and policy rates | Current defaults: control 200 Hz, policy 50 Hz |
| CAN mapping | can0=FR, can1=FL, can2=RL, can3=RR; hip/thigh/calf on each bus use IDs 1/2/3 |

The old active-policy README described a 'link to 31500'. At verification, the active file was standalone, with a hash different from the source 31500 model's `c0f9a44d…`. References to '31000' in other READMEs do not establish the training iteration. This record identifies the model by its actual hash; iteration provenance remains outstanding. The interface remains float32[1,450] → float32[1,12]. Inference validation was not rerun during documentation reorganization.

`d2_mujoco.yaml` is a retained configuration; its name or old documentation does not make it the current bridge default. See simulation documentation for the standalone MuJoCo configuration. Historical release materials `releases/d2-motion-v1.0/` are no longer in the working tree. They predate later dual-controller changes and do not represent the complete current service state.

## Known Limitations

Following the user's final choice, stand-up testing, real-robot RL, and corresponding software simulation configurations all use
`check_calf_feedback_limits: false`. Calf feedback tolerance remains `0.06 rad`, but does not participate in checks while disabled.
Hip/thigh feedback-angle checks and target limits, speed, torque, temperature, and communication protections for all joints remain.
The enabled angle-check branch still covers replay of the field front-right calf reading `-2.73594824046 rad`.

The current `adaptive_ruckig_simple` lie-down mode does not require trustworthy height estimates to enter, continue, or reverse into another motion;
valid feedback, measured stability conditions, trajectory limits, and motion deadlines are still checked. This change does not fix height-estimation drift itself.

Software validation passed for neutral-stick RL with an 800 ms report timeout, Passive state, and report recovery during exit.
One software scenario with sustained nonzero input on all three axes failed to maintain stability for 100 ms after deceleration and entered the existing fault protection;
this does not establish normal lie-down validation in every motion state. Separate real-robot records show normal lie-down, STOP, and configuration restoration after input timeout.

Startup time-synchronization jumps were traced to the CAN timestamp converter's 20 ms rejection window, potentially causing feedback timeout.
The 2026-10-14 implementation record preserves existing protection and does not fix this time-sync conflict; this work only reorganizes documentation. The upstream cause of intermittent Bluetooth stream loss also remains unresolved.

## Read-Only Log Observations in This Review

Sampled historical sessions show `Enable confirmed: 12/12`, `Ready for SD`, Stand / RL states, and `stopped=1 parameters_restored=1`, followed by waiting for a new SA action. These establish only the recorded session's results; this documentation work did not start real-robot motion.

`Select lie-down completed: trajectory and unloading commands sent; STOP next` differs from `joint settling and unloading confirmed` in other branches. Neither should be uniformly interpreted as verified body-ground contact. While the launcher is idle, `Auto input timeout ... owner=None` means it owns no running session; it does not establish motor connection loss during motion.

## Maintenance Checks

The following commands only read files and service definitions; they do not run control:

```bash
cd /home/navbot/project/rl_sim2real
git log -1 --oneline
git status --short
systemctl cat d2-select-launcher.service
sha256sum policy/d2_active/policy.onnx   install/share/d2_deploy/policy/d2_active/policy.onnx
grep -n policy_sha256 src/d2_deploy/config/d2_motion_v1.yaml   install/share/d2_deploy/config/d2_motion_v1.yaml
```

If configurations differ, retain the differences for maintainers. Do not overwrite models or alter protection thresholds just to make checks 'pass'.
