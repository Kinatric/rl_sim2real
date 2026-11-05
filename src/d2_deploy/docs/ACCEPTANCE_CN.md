# D2 Deployment Acceptance Record (2026-09-30)

> Historical record: results, parameters, and commands apply to the dates and scenarios recorded here. See [Field Operations](OPERATIONS_CN.md) for current procedures and the [Onboard Baseline](CURRENT_STATE_CN.md) for current configuration and validation scope. Original acceptance conclusions are retained, not presented as current full-scope acceptance.

> Historical record: this document retains initial deployment results from 2026-09-30. Kernel state and test data apply only to that version. See [Real-Time Optimization](REALTIME_CN.md) for the current RT system and merged CAN / IMU changes.

Deployment target: `navbot@192.168.0.172:/home/navbot/project/rl_sim2real`.
Current branch: `main` (`rk3576-d2-bridge` at acceptance). See `evidence/source-manifest.json` for pinned source commits and SHA256.

Values below describe only initial deployment. Software revalidation after directory reorganization is available at Git commit `36a046c`.

## Completed

| Item | Measured Result |
|---|---|
| Native ARM64 Release build | Five packages succeeded; single-threaded; temporary 4 GiB swap removed |
| Entry points | rl_real_bridge, rl_real_d2, and rl_real_d2_stand discoverable through ROS |
| Dynamic linking | AArch64; no missing libraries for the three entry points; standalone stand/lie does not link ONNX |
| Single-process dispatch | Same-PID, terminal-input, SIGTERM, and exit-code tests passed |
| Shared interfaces | Passed 12/16/20 fake actuators, leg/wheel modes, wrong lengths, unsupported modes, and send failures |
| D2 adapter | SI-coordinate conversion, RS06 frame comparison, temperature/fault/timestamp, stop and restoration results preserved |
| Five-package tests | colcon: 23 tests, 0 errors, 0 failures, 1 skipped |
| Software control | Stand/lie and RL/ReturnStand transitions, exit, and fault cleanup passed |
| Configuration checks | Supervised-test and software configurations returned 0; production pending-acceptance configuration returned 2, without opening hardware |
| Real-time permissions | CPU 4/5 affinity, FIFO 60, and mlockall succeeded in a new SSH session |
| 60-second read-only IMU | 12001 samples, 200.001 Hz, finite with increasing timestamps, mean quaternion norm 1 |
| Passive CAN listening | 10 seconds per channel on four channels; TX increment 0, RX 0, all DOWN afterward |
| System RKNN libraries | Checksums unchanged from before deployment; not replaced |

The only skipped test was upstream `Protocol.RecordedAtomCapture`, which requires the original 10014-frame capture not supplied here.
Other Atom protocol tests, pseudo-terminal stream-loss/reconnection tests, and a real 60-second IMU read passed.

The initial CAN listening attempt exited immediately because candump's `-L/-e` combination was incompatible; it is marked invalid and retained separately.
Official results use `-L`, require timeout exit code 124 and the full listening duration; the first attempt must not count as acceptance evidence.

## ONNX Model and Timing

Model: D2 31500, float32 history[1,450] → action[1,12]; SHA256:
`c0f9a44ddf209b593dafb7b4e52e857e17a196bbf4bb8a9aa6f8100bb6832170`。

- All 160 reference cases passed `atol=1e-5, rtol=1e-4`. Maximum absolute error `1.23977661e-5` satisfies the combined tolerance.
- CPU 5, single-threaded, 100 repeated inferences: all outputs finite; maximum repeat difference 0.
- Latency: minimum 1.2165 ms, mean 1.2428 ms, P50 1.2370 ms, P95 1.2740 ms, maximum 1.3172 ms.
- Model loading and startup inference totaled 151.16 ms before control, outside the control cycle.
- 18-second software RL flow: 3601 log samples, including Prepare/GetUp/Stand/Warmup/Blend/RL/ReturnStand/GetDown/Passive.
- Maximum observed inference duration: 11.306 ms; maximum observed observation-to-action end-to-end duration: 15.276 ms; maximum motor-loop lateness: 0.433 ms.
- 14-second standalone stand/lie software flow: 2800 samples, maximum lateness 0.327 ms.

Fault injection covers feedback loss, CAN interruption, motor faults, stale IMU, send failure, slow inference, and stuck inference.
Inference timeouts retain source behavior: return to Passive, then exit normally after STOP/restoration. Communication faults exit abnormally with cleanup.
The original 20 ms inference/observation deadline, 60 ms action timeout, and 10 ms control-loop lateness threshold were not relaxed.

IMU message age: P99 3.573 ms, maximum 7.541 ms; details in `logs/imu-readonly.json`.

## Environment Changes and Explicitly Unaccepted Items

System dependencies already existed. APT only updated OpenSSL-related `libssl-dev`, `libssl3t64`, and `openssl` from
`3.0.13-0ubuntu3.15` to `3.0.13-0ubuntu3.16`. No full-system upgrade or removal was performed.
Added navbot to dialout and added `/etc/security/limits.d/90-navbot-d2.conf`.

Read-only configuration diagnostics gained a separate flag to list unaccepted watchdog items; that flag prohibits motion through `qualify_motion()`.
Real startup still uses the original acceptance and operating conditions. Joint calibration and safety switches were not automatically changed after software acceptance.

No motors were enabled, CAN frames sent, motor parameters queried/written, zeroing performed, real control started, or boot autostart added.
No CAN frames were received, so **motor communication, real motion, hardware watchdogs, and real-time behavior under load remain unaccepted**.
D2W completed only shared-interface extension tests, with no wheel-motor driver, wheel-leg policy, or real-device validation.
The kernel at this time was ordinary Linux; timing results apply only to this software test.

## Evidence and Rollback

The complete 2026-09-30 project backup and old deployment environment were removed on 2026-10-06 according to the confirmed inventory. The original archive rollback entry point is no longer available.
Initial deployment IMU and read-only CAN measurements are retained at:

`/home/navbot/deployment-logs/retained-hardware-20261006/first-deployment-20260930/logs/`

`logs/imu-readonly.json`, IMU logs, and read-only CAN records in this document refer to the directory above; failed CAN listening attempts are also retained.
Old builds, software tests, and system deployment backups are no longer guaranteed to be fully retained. Static provenance and initial inference results in this directory's `evidence/` are unchanged.
Later reorganized `reports/` remain at `/home/navbot/deployment-logs/retained-hardware-20261006/project-cleanup-20261005/archived-project/log/reports/`.
See `DEPLOYMENT_CN.md` for source rollback and rebuild instructions.
