# MuJoCo Integration Acceptance Record

> Historical acceptance record: old model paths, hashes, and test results below apply only to the version at that time. Only d2_active is currently shipped; this record is not current acceptance evidence.

> This page records initial integration at 9c967da. See [TERRAIN_DRIFT.md](TERRAIN_DRIFT.md) for later terrain corrections. Models, link arrangements, and results apply only to the historical version; see the [Baseline](../d2_deploy/docs/CURRENT_STATE_CN.md) for the current onboard model.

Date: 2026-10-02. Integration builds and runs, but full acceptance still has one physical-tracking failure and some window interactions awaiting manual confirmation. It is not marked fully passed.

## Environment and Provenance

- Implementation environment: WSL Ubuntu-24.04, `/home/lookc4/project/rl_sim2real`, Linux x86_64; GCC 13.3, C++20, WSLg/llvmpipe software rendering.
- Board 172 source was only inspected read-only and downloaded; simulation was neither deployed nor run there. Verified HEAD: `f5391dd475f226f5415249e21adb1596ad5366aa`. The WSL copy preserved onboard uncommitted motor-tool and documentation changes. ARM64 build artifacts were not copied.
- Active model: `policy/d2_active/policy.onnx -> ../d2_moe_cts_31500/policy.onnx`. SHA-256: `c0f9a44ddf209b593dafb7b4e52e857e17a196bbf4bb8a9aa6f8100bb6832170`.
- Verified shared libraries: MuJoCo 3.3.7 and ONNX Runtime 1.22.0 CPU, loaded from project-local `library/sim_deps/linux-x86_64/`. Download URLs and both architecture SHA-256 values are pinned in `scripts/download_sim_deps.sh`.
- Training XML and visual-mesh provenance/hashes: `models/PROVENANCE.json`. Window sources come from the matching official MuJoCo package; LodePNG commit and license: `third_party/lodepng/`.
- The original D1 project was unchanged. Existing no-argument onboard builds and `--simulate` software-test semantics were unchanged. The new entry point opens no hardware.

## Download and Build

Completed first download, verification, build, and installation of official x86_64 packages. `-mj`/`--mujoco` support repeat builds with dependency reuse. Controlled download tests passed initial installation, cache recovery, offline reuse, network failure, SHA failure, and wrong-ELF-architecture protection. Fault injection used temporary directories and a mock downloader without damaging production runtimes. For aarch64, only release-package mappings and pinned checksums were verified; no build/run was performed.

The standalone CMake project requires no ROS, LibTorch, CUDA, or robot SDK. Build logs contain no project compilation warnings. System-library prechecks and installation guidance work; required dependencies were already present in this WSL environment.

## Automated Acceptance

Full command: `ctest --test-dir build_sim --output-on-failure`. Three of four tests passed. `sim_physics` failed because low-speed forward response was insufficient; its exit code remains nonzero.

| Check | Result |
|---|---|
| Download/cache/failure protection | Passed |
| Model loading, library versions, policy hash, joint/actuator name mapping | Passed |
| Mass, inertia, center of mass, joint ranges/axes, collision positions/sizes/orientations versus training model | Passed; total mass 16.1086 kg |
| 160 existing ONNX reference cases | Passed; tolerance `1e-5 + 1e-4 × abs(reference)` |
| 450-dimensional history layout, body frame/projected gravity, four-step delay, 200/50 Hz timing | Passed |
| Pause does not advance physics/policy history; reset clears FSM/history/actions/delay | Passed engine tests |
| Three consecutive stand/lie cycles | Passed; all four feet remained in contact during the final standing second each time |
| 60 seconds of zero commands | Passed; RL state lasted 60.565 seconds; maximum tilt 3.3662° |
| Output torque constrained by speed envelope each step | Passed; zero speed-protection activations in all scenarios |
| Six-direction low-speed tests and stand/lie after exit | Stable motion and subsequent stand/lie passed; low-speed forward tracking failed |

Worst values in the final standing second across three cycles: tilt 0.92051° (required <10°), joint error 0.10935 rad (<0.15), joint speed 0.000211 rad/s (<0.5). Peak output torques: stand/lie 11.3765 Nm, zero commands 13.8942 Nm, motion 14.3730 Nm. No non-finite states or MuJoCo numerical resets.

The model retains training joint limits. Soft simulation limits exceeded bounds by up to approximately 0.04234 rad during initial lying-pose contact. This was recorded, not hidden by changing limits or directly editing joint positions.

### Low-Speed Tests and Older-Version Comparison

Each command lasts 10 seconds; mean body velocity is taken over seconds 6–9. The test's minimum response criterion is same-direction speed >0.02 and absolute error <0.2. This is an engineering criterion for this test; the original plan specified no low-speed tracking tolerance. Turning uses rad/s; other axes use m/s.

| Axis and Command | MuJoCo 3.3.7 | Older 3.2.7 | New-Version Criterion |
|---|---:|---:|---|
| vx +0.1 | +0.014421 | +0.014412 | Failed |
| vx −0.1 | −0.042840 | −0.043417 | Passed |
| vy +0.1 | +0.055294 | +0.017129 | Passed |
| vy −0.1 | −0.042468 | −0.038612 | Passed |
| wz +0.1 | +0.045114 | +0.049679 | Passed |
| wz −0.1 | −0.065386 | −0.071403 | Passed |

The older-version comparison uses D1's existing simulation binary, the same 31500 policy/control configuration, and the new scene's physics data, changing only lighting syntax for 3.2.7 compatibility and mesh paths. Weak low-speed forward response also exists in the old baseline and cannot be attributed solely to migration to 3.3.7 or network weights. No policy replacement, retraining, or tuning was used to conceal results.

## Window Acceptance Scope

- The WSLg window displays D2 correctly and runs continuously in policy mode. Display refresh is set to 30 FPS, with scene-light shadows disabled.
- Actual window Space pause was verified: simulation time near 214.81 seconds, inference count 10492, and CSV size stopped increasing.
- Sending SIGINT to the standalone window process returned 0 and logged resource release. This validates the Ctrl+C signal-handler path, not the physical keyboard combination.
- After camera dragging, Windows desktop automation returned `GetCursorPos ... Access denied (0x80070005)`. No permission bypass was attempted. Camera controls, window Backspace reset, Right Arrow single-step, close button, and actual Ctrl+C remain for manual checking. Engine reset was already automated.
- A separate physics thread schedules by simulation time. 30 FPS is a refresh target, not a guarantee on every software-rendering setup. Log tails record actual steps, wall time, and real-time ratio; paused time counts toward wall time.

## Reproduction and Deliverables

```bash
cd /home/lookc4/project/rl_sim2real
./build.sh -mj
./scripts/sim_d2.sh
ctest --test-dir build_sim --output-on-failure
```

Code entry: `src/d2_sim/`; download/build/launch scripts: `scripts/download_sim_deps.sh`, `scripts/build_sim.sh`, `scripts/sim_d2.sh`. Source and compact acceptance evidence are delivered; downloaded runtimes, build/install directories, and full logs are Git-ignored.

Compact evidence is in `evidence/`. Regenerable full records are in `log/mujoco/`: `build.log`, `rebuild.log`, `contracts.log`, `acceptance/{summary.json,*.csv,*.log}`, `comparison_3_2_7/summary.json`, `gui.log`, `gui_sigint.json`, and `ldd.txt`.
