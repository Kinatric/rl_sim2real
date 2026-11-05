# Mixed Terrain and Zero-Velocity Policy Drift Correction

> Historical analysis: results apply to the model and terrain of 2026-10-02, not acceptance of the current active model. See the [Baseline](../d2_deploy/docs/CURRENT_STATE_CN.md) for current onboard identity.

2026-10-02, WSL Ubuntu-24.04 x86_64. Baseline commit `9c967da`. Board 172 and the D1 project were unchanged.

## Terrain Selection

Combines steps, ramps, random blocks, and stepping stones commonly used for quadrupeds. Types reference the [Official Unitree MuJoCo terrain_tool](https://github.com/unitreerobotics/unitree_mujoco/tree/main/terrain_tool) and [Isaac Lab ROUGH_TERRAINS_CFG](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab/isaaclab/terrains/config/rough.py). This independently built lightweight scene fits D2 dimensions; it neither copies a large training map nor requires Isaac Lab.

| Location | Geometry |
|---|---|
| Around origin | Empty 3×3 m flat area for stand/lie and zero-command tests |
| +X, initially ahead of robot | Three 5 cm steps with 30 cm treads, a 60 cm platform, then descending steps |
| +Y | Ramp with 1.8 m horizontal length and 25 cm rise, approximately 7.9° |
| −Y | 35 rubble blocks, 1–5 cm high, using a fixed random seed |
| −X | 15 stepping stones, 4–6 cm high, with 5 cm gaps and ground beneath |

All obstacles have physical collisions; ray tests check heights and collision flags. The robot, meshes, joints, and actuators are shared by including `scene_flat.xml`, without duplicating robot physics. The new generator uses only the Python standard library and seed 31500.

`./scripts/sim_d2.sh` defaults to mixed terrain; `--terrain flat` selects flat ground. The GUI uses a wider initial camera view, with mouse zoom/rotation still available.

## Drift Diagnosis and Change

The reported issue occurred after pressing 1 to enter policy mode with zero velocity commands. Ordinary Stand and zero-command RL were run separately, measuring simulation seconds 10–65 after settling. Original Stand barely moved (approximately 0.013 mm body displacement over 55 seconds). Original RL maintained four-foot contact but continuously produced tangential foot sliding and yaw.

Applied MuJoCo's recommended elliptic friction cone and noslip postprocessing with fixed settings `cone="elliptic" impratio="10" noslip_iterations="10"`. Official documentation describes this as suppressing slow slip from soft contacts, at additional computational cost and unsuitable where well-defined inverse dynamics is required: [Preventing slip](https://mujoco.readthedocs.io/en/3.3.7/modeling.html#preventing-slip). This project uses only forward dynamics. The change alters contact-solver assumptions; it is not measured hardware-friction calibration.

No command-dependent contact changes, friction increases, foot locking, or policy replacement were used. The policy remained in RL at 50 Hz throughout zero-command checks. PD, four-step delay, 5 ms timestep, mass, and collision geometry were unchanged. Use `scene_flat_legacy.xml` for the original-model comparison.

| Metric Over 55-Second Steady Interval | Before | After |
|---|---:|---:|
| Net body translation | 19.016 mm | 2.446 mm |
| Absolute yaw change | 8.390° | 0.136° |
| Worst horizontal foot bounding range | 87.511 mm | 0.233 mm |
| Mean tangential contact-point speed | 3.837 mm/s | 0.000183 mm/s |
| Maximum body tilt | 3.315° | 1.281° |

Foot range is the diagonal of the world-xy bounding box of the foot collision-sphere center, not displacement of a material contact point. Contact-point Jacobians also record tangential velocity to distinguish sphere rolling from material-point slip. CSV positions and velocities are sampled at discrete steps. Flat terrain and the mixed terrain's central region produce the same results. Small body-posture adjustments remain; mathematical immobility is not claimed.

## Walking and Acceptance Scope

After slip reduction, several directions barely step at 0.1 commands. Some original low-speed response included sliding, so lower speed alone does not indicate motor failure. Nevertheless, tracking still fails: **this work did not fix the 31500 policy's low-speed tracking**, nor replace or retrain the policy.

Each 0.3 command lasts 10 seconds, using the mean over seconds 6–9. Actual foot lift-off is required to exclude translation caused solely by sliding:

| Direction | Command | Measured Mean Velocity |
|---|---:|---:|
| Forward / backward | +0.3 / −0.3 m/s | +0.2740 / −0.2493 m/s |
| Left / right | +0.3 / −0.3 m/s | +0.2594 / −0.2484 m/s |
| Left / right turn | +0.3 / −0.3 rad/s | +0.2529 / −0.2380 rad/s |

All six directions showed foot lift-off. Maximum tilt was 6.803°, torque 18.349 Nm, always within the speed envelope; speed protection triggered zero times, and the robot lay down normally afterward.

A separate mixed-terrain straight step traversal at 0.3 m/s ran for 35 simulation seconds, reaching x=4.980 m (steps occupy x=1.55–3.65 m). Maximum body height was 0.484 m and tilt 12.725°. Final state was Stand with four-foot contact. This validates one basic route, not ramps, rubble, stepping stones, or every policy speed.

Six of seven CTests passed: original model/inference contracts, download protection, model loading, new terrain collision, new zero-command drift, and new six-direction walking at 0.3. In the original `sim_physics`, three stand/lie cycles, 60-second zero commands, and post-policy stand/lie passed, but 0.1 tracking still failed; original criteria and nonzero exit code were retained.

The WSLg window process started, ran, and exited on schedule. Windows desktop automation returned `GetCursorPos: Access denied (0x80070005)`, and resumed capture produced only a black screen. Visual camera and interactive-reset checks were not completed; no desktop permissions were bypassed.

## Evidence and Reproduction

Compact JSON: `evidence/terrain-*.json`; full CSV/logs: `log/mujoco/terrain-drift/`, `log/mujoco/zero-drift/`, and `log/mujoco/locomotion-smoke/`. Original integration evidence is retained without overwriting.

```bash
./build.sh -mj
./scripts/sim_d2.sh
./scripts/sim_d2.sh --terrain flat
ctest --test-dir build_sim --output-on-failure
```

Terminal 0 stands up and 1 enters policy mode. Press W three times for 0.3 m/s forward; terminal Space zeros commands. Window Space pauses. Terminal 0 exits policy into static standing; 9 lies down and P enables damping.
