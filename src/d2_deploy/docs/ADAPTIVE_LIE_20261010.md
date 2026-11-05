# D2 Current-Posture Adaptive Lie-Down: Implementation and Acceptance

> Historical record: results, parameters, and commands apply to the dates and scenarios recorded here. See [Field Operations](OPERATIONS_CN.md) for current procedures and the [Onboard Baseline](CURRENT_STATE_CN.md) for current configuration and validation scope. Original acceptance conclusions are retained, not presented as current full-scope acceptance.

Date: 2026-10-10. Default `lie_down.mode: adaptive_ruckig`. Implemented and verified with isolated builds, software regression, and MuJoCo. No real-robot motion was started. Software success does not establish field-motion acceptance.

## Behavior

B → necessary RL step deceleration → continuously stable feedback for 100 ms → current-position command takeover → Ruckig descent → feedback settled for 200 ms → 800 ms unloading → Passive.

- B removes the fixed 1 s wait and 2 s ReturnStand; A retains the original return-to-stand behavior.
- Stability thresholds: zero velocity command, all measured joint speeds ≤0.5 rad/s, IMU angular-speed norm ≤0.25 rad/s, tilt ≤15°. Wait at most 2 s after command zeroing; timeout enters existing fault handling without forced descent. These are stability proxies, not measured body linear velocity.
- Standalone stand mode retains its no-IMU interface and checks only joint feedback; RL and MuJoCo share the complete IMU criteria. No IMU is silently enabled for stand mode.
- The first frame inherits the last actually sent, limited per-joint q/dq/Kp/Kd. Measured q/dq supports health, stability, and settling checks without zeroing load-bearing position error. Descent retains entry gains and the existing torque envelope; Ruckig dq feeds PD.
- Fixed-size 12-joint Ruckig 0.15.3 position trajectory, 5 ms cycle, local single-target calculation. Phase synchronization is preferred, falling back to Ruckig time synchronization when necessary. Target v/a and initial a are zero (the existing non-lie interface has no nonzero acceleration command). Entire-trajectory position extrema are prechecked; out-of-range trajectories are rejected, not repaired by clipping targets.
- After actual trajectory completion, error ≤0.15 rad and speed ≤0.5 rad/s must persist for 200 ms before unloading, with at most 2 s waiting. Timing no longer assumes fixed 2.6 s descent; the total request limit is 12 s.
- Repeated B does not restart. Ordinary input is locked from braking through unloading; P damping, disconnects, feedback faults, and existing watchdogs retain priority. Mid-motion Select/low-battery takeover reuses the trajectory and settling result without resetting timing.
- Measured dq is written to shared Context; per-joint limited q/dq/Kp/Kd is retained. Added braking, stability, descent, settling, unloading, completion logs, trajectory duration, and planning time. Terminal progress waits for actual settling instead of declaring completion at an old fixed time.
- Model, policy reference angles, observations, action scale, and inference remain unchanged. A and RL may still have different natural standing heights.

## Final Parameters and Candidate Revision

Joint order: FL/FR/RL/RR, hip/thigh/calf per leg:

```yaml
lie_down:
  mode: adaptive_ruckig
  lie_pose_rad: [0.50, 1.10, -2.60, -0.50, 1.10, -2.60, 0.50, 1.10, -2.60, -0.50, 1.10, -2.60]
  max_velocity: [0.6, 0.8, 0.9, 0.6, 0.8, 0.9, 0.6, 0.8, 0.9, 0.6, 0.8, 0.9]
  max_acceleration: [1.2, 1.6, 1.8, 1.2, 1.6, 1.8, 1.2, 1.6, 1.8, 1.2, 1.6, 1.8]
  max_jerk: [6, 8, 9, 6, 8, 9, 6, 8, 9, 6, 8, 9]
```

The only retained parameter change from the plan is terminal hip abduction from ±0.30 to ±0.50 rad. Thigh remains 1.10 and calf −2.60 rad; startup `rest_pose_rad` is unchanged.

The initial ±0.30/1.10/−2.60 pose with RL entry gains 25/0.5 produced approximately 0.164 rad settling error and failed, with approximately 0.044 rad actual calf-limit violation. Higher support gains and changed calf/thigh endpoints still failed to robustly cover starting postures. Larger hip abduction passed the full matrix with entry gains retained, so gain-boost experiments were removed from final source. This endpoint is a dynamics-validated candidate; actual mechanical clearance and landing behavior still require field checks.

## MuJoCo Results

MuJoCo 3.3.7, ONNX Runtime 1.22.0, current 31000 model, SHA256 `a749be09cec7a10d73ae33d43076fe28ceccee38f102236317bde2085f07dc45`. Uses the actual Engine, shared controller, limits, delay, and training motor model, not a separate simplified kinematic controller.

**50/50 new-flow cases passed**, plus 2 old-flow comparisons. Every new case avoided ReturnStand, had zero first-frame q/dq/Kp/Kd difference, and required no descent-target clipping. v/a/jerk, actual joint limits, and torque envelopes were checked each step.

| Scenario (20 ms delay) | Height at B | Descent Start | Trajectory Duration | B to Completion |
|---|---:|---:|---:|---:|
| Old RL | 31.65 cm | 3.000 s | Fixed 2.6 s | 6.600 s |
| New zero-speed RL | 31.65 cm | 0.100 s | 2.440 s | 3.540 s |
| New A standing | 28.87 cm | 0.100 s | 1.925 s | 3.025 s |
| New high stance | 31.99 cm | 0.100 s | 2.145 s | 3.245 s |
| New low stance | 25.41 cm | 0.100 s | 1.700 s | 2.800 s |
| New B after forward 0.5 m/s | 31.40 cm | 0.610 s | 2.445 s | 4.055 s |

Coverage: forward/back ±0.5 m/s, lateral ±0.3 m/s, yaw ±0.6 rad/s; 3 request phases per direction and 0/20 ms delay; A/RL and high/low stances; total mass/inertia scaled 0.85/1.20 and friction 0.6/1.2; initial 3° roll offset; repeated B, A/policy input locking, and stand/lie again after completion. Mass tests uniformly scale the system, not qualify arbitrary payload mounting.

Full matrix: descent wait 0.100–0.835 s, or 0.470–0.835 s for moving-direction cases; trajectories 1.700–2.645 s; maximum actual joint-limit violation **0.004761 rad** (threshold 0.01), peak actual torque **16.786 Nm**, maximum tilt **13.786°**, maximum upward movement after descent starts **3.32 mm**. Stationary zero-speed RL had no upward movement.

### Physical Limitations That Must Be Retained

Ruckig constrains commanded joint kinematics, not actual body acceleration or ground impact. Peak total support force was approximately **562 N** for new zero-speed RL versus **215 N** for the old flow; the new matrix maximum was approximately **614 N**. These are summed model contact-support forces, not measured local body-impact loads. New zero-speed RL peak actual joint speed was approximately 1.94 rad/s, potentially above target speed limits, reflecting closed-loop dynamics tracking differences.

An additional 50-case matrix with lower v/a/jerk also passed. Zero-speed RL support force fell to approximately 442 N, but the full-matrix maximum remained approximately 606 N, so ground-impact issues cannot be claimed resolved. Defaults retain planned joint limits. Supervised field work should focus on impact, clearance, and actual tracking; no field motion was performed here.

![Height, Torque, Contact, and Phase Comparison](adaptive-lie-comparison-20261010.png)

![All Joint Targets and Feedback](adaptive-lie-joints-20261010.png)

Per-case values: `adaptive-lie-validation-20261010.json`. Raw CSV, failed candidates, and reduced-limit comparisons are local at `D:/data/rk3576/tmp/adaptive-lie-20261010/`; the final matrix is in `release-matrix/`.

## Software and ARM64 Validation

- All 14 local software/contract tests passed, including 100 random initial joint trajectories, nonzero entry command velocity, first-frame continuity, entry gains throughout, stability/settling/total timeouts, feedback NaN, repeated requests, Select takeover during descent/settling/unloading, P priority, restart cycles, and legacy regression.
- Fault injection exposed abnormal re-entry where switching to P after settling timeout executed GetDown once more. Passive is now requested before the old state's Run. A dedicated regression ensures the fault path reaches existing healthy-motor damping hold.
- Isolated onboard build at `/tmp/d2-adaptive-lie-20261010.QNFFXS` compiled `rl_real_d2` and `rl_real_d2_stand` with static Ruckig. Configuration checks and 10 native input/trajectory/control/exit/display tests passed. Maximum final planning time over 100 trajectories: **129.208 μs**, not a real-time worst-case proof. Final 5 low-battery/fault-exit and 4 phased Select-takeover checks passed, all software-only without hardware access.
- Existing `sim_physics` repeat stand/lie, 60 s zero-speed RL, and post-motion stand-up passed. The full test still fails **policy tracking for +0.1 m/s lateral and ±0.1 rad/s turning**. Legacy mode reproduces exactly: pre-B q, body height, measured velocity, and command velocity differences are zero. No policy changes or relaxed thresholds.
- The simplified onboard software backend does not model gravity or feet. Low-battery `stand-normal` passed; `rl-normal` could not remain stable for 100 ms and correctly performed the 2 s stability timeout, healthy-motor damping hold, and STOP. This case still reports failure against its original success expectation, not normal RL lie-down success; stability thresholds were not relaxed. Normal dynamic RL exit is supported by MuJoCo and shared-controller tests.

## Reproduction and Rollback

Onboard candidate entry point (for field personnel; retain the original installation and Select launcher service):

```bash
bash /home/navbot/project/rl_sim2real/log/adaptive-lie-20261010/test-rl.sh
```

After startup, A stands up, RB + Up enters RL, and B lies down once stationary. This independent entry exits with Ctrl+C; LB + X damping has priority. The Select service still points to the original installed version. Startup refuses if another controller runs. Candidate binaries/configuration are in sibling `candidate/`, logs in `field/`, and source backups in `before-*.tar.gz`. Field acceptance remains pending; first observe stationary lie-down impact and clearance.

After enabling `BUILD_TESTING` in standalone simulation CMake, historical command templates follow. Replace `<sim-build>` and `<output-dir>`; do not paste these placeholders unchanged:

```text
cmake --build <sim-build> --target rl_sim_mujoco_d2 d2_adaptive_lie_test adaptive_lie_regression
ctest --test-dir <sim-build> -R 'd2_adaptive_lie|adaptive_lie_dynamics' --output-on-failure
<sim-build>/adaptive_lie_regression <output-dir>
python3 src/d2_sim/tests/adaptive_lie_report.py --results <output-dir> --output src/d2_deploy/docs
```

CLI comparison: add `--lie-mode legacy` to simulation startup. Shared-configuration rollback: set `lie_down.mode` to `legacy` for the next launch. Original `lie_seconds`, `lie_hold_seconds`, `lie_release_seconds`, and ReturnStand remain. Do not replace binaries while motion is running.

## References

[Official Ruckig](https://github.com/pantor/ruckig) online/offline calculation and synchronization; [Official MoveIt Trajectory Smoothing](https://moveit.picknik.ai/humble/doc/examples/time_parameterization/time_parameterization_tutorial.html) on Ruckig's scope; consistency of observation reference angles and action reconstruction in [Official Unitree Deployment](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/deploy_real/deploy_real.py). The implementation respects these boundaries rather than changing policy reference angles to eliminate A/RL height differences.
