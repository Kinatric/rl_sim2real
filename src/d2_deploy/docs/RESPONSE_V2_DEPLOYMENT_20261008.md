# Controller Response V2 Deployment (2026-10-08)

> Historical record: results, parameters, and commands apply to the dates and scenarios recorded here. See [Field Operations](OPERATIONS_CN.md) for current procedures and the [Onboard Baseline](CURRENT_STATE_CN.md) for current configuration and validation scope. Original acceptance conclusions are retained, not presented as current full-scope acceptance.

Updated `/home/navbot/project/rl_sim2real` on **192.168.0.138** at **2026-10-08T09:15:03.672979+08:00**.

Deployed V2 code, unified YAML, statically linked ARM64 programs, and tests/reports. No real-robot motion was started and no motor-control service was started or stopped. No active control process was detected before or after deployment. The next launch through the existing entry point loads the new version.

## Effective Changes

- Slow startup: acceleration `[0.5,0.5,1]`, jerk `[5,5,10]`.
- Gentle stopping: deceleration `[3,1.5,3]`, jerk `[15,7.5,15]`, with a 1-second command-zeroing fallback deadline.
- Stick expo `[0.5,0.5,0.5]`, deadzone 0.05; full ranges remain ±2/±1/±2.
- Partial stick release does not consume the stopping budget for a later full release.
- Model 31000, PD, observation history, buttons, startup/lie-down poses, and hardware configuration remain unchanged.

## Validation

Software 9/9; ARM RL/Stand static builds and configuration checks for both modes passed. Common release/reversal/stand cases each passed 96/96, with no new falls or protective stops. B lie-down retained 10 joint-limit failures in the original category. Full matrix: 1082/1224; command checks: 1224/1224; normal-trajectory fallback count: zero. See the [Validation Report](RESPONSE_V2_20261008.md) for full results.

Installed RL and Stand configuration checks and `test:=true check_config:=true` checks for both modes of the original `rl_real_d2_headless.launch.py` passed. Each installed file was SHA256-verified; protected configuration and model hashes were unchanged.

| File | SHA256 |
|---|---|
| `install/lib/d2_deploy/rl_real_d2` | `80255279b3c68dc1f26eba8be2148a38ac176b037d6bc90c17c634f52632c5d4` |
| `install/lib/d2_deploy/rl_real_d2_stand` | `55235f69172e9b80ecac65371d939668df708ddff7b2f64ee272cdd8836af57b` |
| `install/share/d2_deploy/config/d2_mujoco.yaml` | `cb437d791a7daaa21b6afa2244b345abc8d98595a033371abe99736220aa01d9` |
| Current 31000 model | `a749be09cec7a10d73ae33d43076fe28ceccee38f102236317bde2085f07dc45` |

## V1 Rollback Bundle

Onboard directory: `/home/navbot/deployment-logs/response-v2-20261008.6F15Cr`.

- `before.tar.gz`: pre-update V1 binaries, configuration, and replaced source/documentation files.
- `before.tar.gz.sha256`, `before-manifest.json`: archive and original-file verification; null values identify files newly added in this update.
- `deployment.json`: installation inventory and SHA256; `protected-manifest.json`: unchanged hardware configuration and models.
- `original-launch-rl.log`, `original-launch-stand.log`: read-only configuration-check results through the original launch entry points.

Before rollback, confirm control has exited, then restore original archived files according to `before-manifest.json`; files introduced by this update may be removed. Verify original hashes and run the same `check_config:=true` checks without automatically starting real hardware. Earlier deployment records and backups remain in `/home/navbot/deployment-logs/ruckig-20261007.0sWeSK`.

**Full-scope real-robot acceptance has not passed.** This delivery passed the input-layer gate; field feel still needs hands-on confirmation. High-speed combination and lie-down failures in the full matrix were neither hidden nor marked as passes.
