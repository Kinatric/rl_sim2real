# D2 MuJoCo Simulation

The 2026-10-08 [Controller Response V2 Comparison](../d2_deploy/docs/RESPONSE_V2_20261008.md) retains the first implementation as a baseline. Both versions are operated after the target command has remained stable for at least 1 second, recording the start of body settling and the time at which it is confirmed separately.

Standalone WSL/Linux simulation uses MuJoCo 3.3.7 and ONNX Runtime 1.22.0 CPU, reusing the lightweight project's D2 input processing, control state machine, joint-target protection, and active policy. The policy is identified by the SHA256 in the selected configuration; see the [Baseline](../d2_deploy/docs/CURRENT_STATE.md) for the current onboard identity. ROS is not required. The simulation process does not open CAN, serial ports, or connections to the onboard system.

## Build and Launch

Run from the project root:

```bash
./build.sh -mj
./scripts/sim_d2.sh
```

`./build.sh --mujoco` is equivalent. Official runtime libraries are downloaded on the first run, then verified and reused. Linux `x86_64` and `aarch64` automatically select their respective MuJoCo and ONNX CPU packages. If system development dependency checks fail, the required apt commands are listed; the script does not modify system libraries. The original onboard build workflow without arguments remains unchanged.

Dependency directory: `library/sim_deps/linux-<architecture>/{mujoco-3.3.7,onnxruntime-1.22.0}`; archives are cached in `cache/` under the same directory. Download scripts in the source tree centrally pin URLs and SHA-256 hashes. Archives and ELF architectures are verified before installation, and extracted directories are checked against file manifests. Network or verification failures do not replace existing runtime libraries. Dependencies, `build_sim/`, `install_sim/`, and logs are excluded from Git.

```bash
./scripts/sim_d2.sh --check-model
./scripts/sim_d2.sh --headless --auto-cycle --cycles 3 --output log/mujoco/stand.csv
./scripts/sim_d2.sh --headless --duration 75 --events '1.1:0,5:1,66:9' --output log/mujoco/rl.csv
ctest --test-dir build_sim --output-on-failure
```

Both `--duration` and `--events` use simulation seconds. `--headless` requires a duration or automatic stand-up/lie-down cycles. `--scene`, `--config`, `--policy-bundle`, and `--motor-config` explicitly select resources. Mismatched inputs produce errors rather than automatically falling back to another model.

## Terrain and Zero-Velocity Drift

The launch script loads a mixed terrain course by default: a central 3×3 m flat area, 5 cm steps, an approximately 7.9° ramp, 1–5 cm rubble blocks, and low stepping stones.

```bash
./scripts/sim_d2.sh                  # Mixed terrain; the robot starts on the central flat area
./scripts/sim_d2.sh --terrain flat   # Flat terrain
./scripts/sim_d2.sh --terrain course # Explicitly select mixed terrain
```

Terrain types reference the [Official Unitree Terrain Tool](https://github.com/unitreerobotics/unitree_mujoco/tree/main/terrain_tool) and [Isaac Lab rough terrains](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab/isaaclab/terrains/config/rough.py). This project independently generates lightweight geometry without an additional SDK. Run `python3 scripts/generate_sim_terrain.py` to regenerate the same scene. `--scene` still accepts custom XML; when multiple terrain/scene arguments are provided, the last one wins. Running the simulation binary directly still defaults to flat terrain for compatibility with existing automated acceptance tests.

Slow foot sliding under the zero-velocity policy has been reduced with fixed contact-solver settings: `cone=elliptic, impratio=10, noslip_iterations=10`. Joints are not frozen and control does not switch to static standing; the policy still runs at 50 Hz, with unchanged friction coefficients, policy file, PD settings, and delay. In historical 31500 tests, the horizontal foot-motion range over a 55-second steady-state interval decreased from approximately 87.5 mm to 0.233 mm. Results for the current model require a new validation report.

**Small-command limitation:** The current 31000 model does not step reliably in some directions at 0.1 m/s or 0.1 rad/s; negative turning at 0.3 rad/s also failed the original tracking threshold. In policy mode, pressing terminal `W/S/A/D/Q/E` three times corresponds to ±0.3; the terminal Space key resets commands to zero. Space in the window pauses simulation, so check keyboard focus. Press terminal `0` for purely static standing.

To reproduce the old contact model, use `--scene src/d2_sim/models/scene_flat_legacy.xml` from the project root. This restores the old slow sliding and is for comparison only. See the [Terrain and Drift Correction Record](TERRAIN_DRIFT.md).

## Interaction

Terminal keys: `0` stands up, `1` enters policy mode after standing, `9` exits policy mode and lies down, and `P` enables damping. `W/S` controls forward/backward motion, `A/D` lateral motion, and `Q/E` turning; Space resets velocity commands to zero. Velocity ranges match the real robot: forward/backward ±2 m/s, lateral ±1 m/s, and turning ±2 rad/s, with simultaneous full-scale commands allowed. Response V2 Ruckig commands reach zero within at most 1 second after full stick release, finishing earlier at low speeds. The linear comparison mode uses 100 ms; reversals include a 20 ms zero hold. After A/B zeroing, the RL zero command is held for 1 second.

Window controls: mouse for camera adjustment, Space to pause/resume, Backspace to reset, and Right Arrow to single-step. Close the window or press terminal Ctrl+C to exit. Note the different Space-key functions in the window and terminal. The window defaults to 30 FPS with an independent physics clock; WSLg software rendering is also supported.

## Model and Control Conventions

- Scene physics data comes from `src/d2_sim/tests/fixtures/training_d2.xml`, with a total mass of 16.1086 kg. Visual meshes come from the existing D1 project and are display-only, with no effect on collisions or mass calculations. Provenance is summarized in `models/PROVENANCE.json`.
- Physics/control runs at 200 Hz and the policy at 50 Hz. Observations have 450 dimensions and actions 12; history is ordered term-major, oldest-first. Body velocity uses MuJoCo's `XBODY` frame to avoid accidentally using the principal-inertia frame.
- The state machine and inference implementation in `src/d2_deploy/include` are reused. Old project policy headers are not copied, and real-motor zero offsets and direction mappings are not applied.
- Torque is limited to 36 Nm and constrained by the speed envelope in `motor.yaml`. Output-side armature=0.012 and friction=0.01 are applied only once. The default target delay is 4 steps (20 ms), adjustable with `--delay-steps 0..4`. This is an existing project assumption, not a measured hardware delay.
- The training MuJoCo runtime's 50 rad/s speed protection is retained, with activations recorded as `speed_clips`. Acceptance reports display this count; results with protection triggered must not be treated as unconstrained physical behavior.
- Pausing does not advance policy history. Reset clears the physics state, state machine, actions, history, and delay queue. `--initial-stand` is for diagnostics only and does not replace acceptance testing from a lying pose.
- `policy_enabled: false` in the shared `d2_mujoco.yaml` is the original stand-up/lie-down configuration contract. This entry point enables key 1 after verifying the actual current policy against `policy_sha256`; it does not identify the model by an old directory name.

## Acceptance Testing

CTest includes download/cache/failure protection, model loading, 160 ONNX reference cases, observation frames and history, 200/50 Hz clocks, pause/reset, three stand-up/lie-down cycles, 60 seconds of zero commands, and low-speed policy tests in six directions. Physics tests use steady-state windows based on simulation time. Full CSV files and `summary.json` are written to `log/mujoco/acceptance/`.

See [ACCEPTANCE.md](ACCEPTANCE.md) for the initial integration record, and [TERRAIN_DRIFT.md](TERRAIN_DRIFT.md) and `evidence/` for historical 31500 terrain and drift records.

See [Velocity Control](../d2_deploy/docs/VELOCITY_CONTROL.md) for current input processing, parameters, and regression commands.
See [Response V2 Validation](../d2_deploy/docs/RESPONSE_V2_20261008.md) for the new-version comparison and all failing conditions.
The `velocity_dynamics` CTest reports dynamics failures as failures; `--quick` does not replace the full matrix. Full-scope acceptance testing on the real robot remains incomplete.

## Current Policy and Shared Resources

Only `policy/d2_active` is shipped. Default motor parameters are in `src/d2_sim/config/motor.yaml`; the script and direct binary launch use the same default path, which can still be overridden with `--motor-config`. The structural reference XML is retained for physics-consistency tests. The 31500 inference samples and V4-specific tests have been removed; general control, model-identity, and simulation tests remain. All paths are relative to the repository root.

`evidence/` and old acceptance records are evidence for their respective historical versions, not acceptance results for the current model.

## Kinatric licensing

Kinatric-owned software contributions are GPL-3.0-or-later; Kinatric-owned hardware designs are CERN-OHL-W-2.0. Original third-party terms remain applicable. See [repository coverage](../../LICENSING.md), [full license texts](../../LICENSES/) and [third-party notices](../../THIRD_PARTY_NOTICES.md).
