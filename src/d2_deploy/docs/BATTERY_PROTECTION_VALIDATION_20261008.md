# Low-Battery Protection Deployment and Acceptance (2026-10-08)

> Historical record: results, parameters, and commands apply to the dates and scenarios recorded here. See [Field Operations](OPERATIONS_CN.md) for current procedures and the [Onboard Baseline](CURRENT_STATE_CN.md) for current configuration and validation scope. Original acceptance conclusions are retained, not presented as current full-scope acceptance.

## Delivery Status

Deployed to `192.168.0.138:/home/navbot/project/rl_sim2real`. Hardware RL and stand-only entry points enable protection by default: two consecutive valid SOC samples ≤5% latch lie-down/exit; restart requires two consecutive fresh valid samples ≥8%. Runtime communication loss only warns. Lie-down faults retain damping on healthy motors until manual stop.

Source was synchronized file by file, preserving existing local and onboard uncommitted changes; no commit was created. Installed binaries match tested build artifacts by SHA256. Production thresholds are restored to 5%/8%, with no temporary acceptance thresholds retained. Linux, the battery service, and controller launch listener continue running; motion has exited.

## Software Validation

- Onboard ARM64 build passed; battery-decision and FSM unit tests passed both onboard and in WSL x86_64.
- All 19 non-integration CTests passed, covering existing FSM, feedback-fault damping, velocity control, controller input, transport, inference, configuration, and new battery decisions.
- Registered `d2_battery_integration` finally passed in 145.23 seconds across 12 scenarios, all using software backends in localhost ROS domain 188; no fake battery levels were published to real-robot topics.
- All 17 launcher regression tests passed. Installed RL and stand entry points both passed `--test --check-config --input joystick --headless`; this opens no CAN/IMU and enables no motors.

| Integration Scenario | Result |
|---|---|
| Stand startup at low charge, RL startup without battery data, startup without ROS | All rejected before entering the motion loop |
| Normal low-battery exit in stand and RL | Lie-down completed; STOP and parameter restoration succeeded |
| Runtime battery communication loss and recovery | Warning only; recovery cleared communication warning |
| Trigger in Passive or during an existing lie-down | No extra posture motion; lie-down timer not restarted |
| Joint non-settling in stand/RL, RL feedback fault | Fault damping entered; manual stop worked |
| STOP confirmation failure | Abnormal exit; no successful normal-stop claim |

Normal RL scenarios also verified deceleration from nonzero velocity and that stand-up, RL, navigation, and velocity input cannot cancel a latched exit. Unit tests cover exactly 5%/8%, NaN, missing/duplicate/out-of-order/stale data, sample-sequence jumps, and persistent latching.

Initial integration encountered configuration-fixture, ROS byte-field parsing, and observation-deadline issues under normal scheduling. After fixing fixtures and using `--simulate-rt` with the board's existing CPU/FIFO configuration, the full rerun passed without relaxing control deadlines.

Onboard report: `build/battery-protection/d2_deploy/battery-integration/results.json`; per-scenario `.log`, `.exit`, and `.csv` files are in the same directory.

## Supervised Real-Robot Acceptance

On-site personnel confirmed the physical battery switch was on, charger disconnected, and robot on ground suitable for safe lie-down. Existing Select/A controls ran the RL entry point in Stand, without entering RL walking. Actual BMS charge declined naturally; temporary stop/start thresholds were 96.5%/96.8%. Initial 97.0%/97.4% settings were adjusted after Select canceled startup and idle charge declined. Changes and original configurations were backed up.

Times below are onboard UTC (add 8 hours for Beijing time):

| Time | Event and Evidence |
|---|---|
| 07:32:35 | Two consecutive startup battery checks passed; entered Passive |
| 07:32:40 | On-site A press completed stand-up; entered Stand |
| 07:33:04 | Two low-battery confirmations; latched at SOC 96.47%, entered GetDown |
| 07:33:07 | Joint settling and unloading completed; `lie_completed=1`, `stopped=1`, `parameters_restored=1` |
| 07:33:08 | Normal `exit_code=0`; launcher waited for a new Select, with no automatic restart |
| 07:34:52–57 | Another on-site Select press; SOC 96.09% below temporary startup threshold; rejected after 5 seconds, logging `no motor enabled` |

CSV shows **3.605 seconds** from trigger to lie-down completion. This starts from Stand and excludes RL deceleration/ReturnStand time. The settling-confirmation window contains 41 samples, maximum joint-target error approximately **0.030 rad**, and maximum speed approximately **0.242 rad/s**, meeting 0.15 rad / 0.5 rad/s / 0.2 s settings. Peak motor temperature was 38°C; CAN errors, drops, and send failures were all 0, with no lost log frames.

On-site personnel reported: **'Lay down smoothly and reached the ground.'** Feedback thresholds alone do not prove ground contact; that conclusion comes from field observation.

Raw CSV: `/home/navbot/deployment-logs/d2-real-rl31500/8493366689643.csv`, SHA256 `291bb90e2a644abe95eea8471e1accf01c2247ed9ce0d32173382ab02a18dfe5`. Field logs, threshold backups, and statistics: `/home/navbot/deployment-logs/battery-field-20261008/`.

## Restoration and Deployment Traceability

Both production hardware configurations use `enabled: true`, `stop_percentage: 0.05`, `start_percentage: 0.08`, and `confirm_samples: 2`. Restored RL configuration SHA256 is `2750d2139751add2fbe7b07fa6190c4e5ad8988c12e339b339b008f1f0093ff9`, matching pre-test state. Stand configuration SHA256 is `2169876595c2a623a2cfa112ae8cc34d085096f4bd4ca20794ba3f89c395fede`; it was not temporarily changed.

Production binaries:

- `install/lib/d2_deploy/rl_real_d2`：`413eec6cefbddc91d65e7ace8fb75710af96ddb5d828660b23c8875487f08f05`
- `install/lib/d2_deploy/rl_real_d2_stand`：`a2e3ebc63e6b8b7f8f27500fb7873d39a905a1b211c31cdac547bf8b306961e4`

Pre-deployment installed-file backups: `/home/navbot/deployment-logs/battery-protection-20261008T072347.028174Z/`; `deployment.json` records before/after checksums. Only the controller launch listener was briefly stopped and restored; the battery service was not restarted. After acceptance, `d2-battery.service` retained PID 2100 and battery topics kept updating. After production configuration restoration, SOC was 96.02%, no motion process existed, and the listener remained waiting.

## Validation Scope

This completed real-robot stand-to-lie exit and startup-rejection checks using temporary thresholds at high charge. RL walking deceleration, the stand-only executable, and exceptional branches passed isolated software tests, not individual real-motion/fault-injection tests in this round. The battery was not discharged to 5%. Low-charge estimation error, margin under low-voltage load, and different ground conditions require further field evidence; high-charge acceptance does not establish all of these.
