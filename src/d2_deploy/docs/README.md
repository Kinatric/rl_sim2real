# D2 Documentation Index

[Back to Project Home](../../../README.md) · [Current Onboard Baseline](CURRENT_STATE.md)

## Field Operations

| Scenario | Documentation |
|---|---|
| First-time operation or daily startup | [Field Operations: From Power-On to Exit](OPERATIONS.md) |
| Controller selection, buttons, and reconnection | [Xbox / LiteRadio 4](GAMEPAD.md) |
| Set motor mechanical zero positions | [Motor Zeroing](MOTOR_TOOLS.md#zero) |
| Assign IDs to new motors in batches, resolve conflicts, and recover | [CAN ID Setup](MOTOR_TOOLS.md#can-id) |
| Live logs, fault diagnosis, and evidence export | [Logs and Troubleshooting](TROUBLESHOOTING.md) |
| Battery startup requirements, runtime alerts, and lie-down behavior | [Battery Protection](BATTERY_PROTECTION.md) |

## Maintenance and Development

- [Deployment, Dependencies, Build, Rollback, and Package Structure](DEPLOYMENT.md)
- [ROS2 Parameters, Topics, Navigation, and Control Exceptions](ROS2.md)
- [Velocity Processing](VELOCITY_CONTROL.md) · [CAN / IMU Real-Time Pipeline](REALTIME.md)
- [MuJoCo Simulation](../../d2_sim/README.md) · [Real-Robot Joint Mapping](../../d2_sim/REAL2MUJOCO.md) · [Terrain Drift Analysis](../../d2_sim/TERRAIN_DRIFT.md)
- [RobStride CAN](../../robstride_can/README.md) · [Atom IMU](../../atom_imu/README.md) · [Battery Node](../../yde_bms/README.md)
- [Current Policy](../../../policy/d2_active/README.md) · [Offline Dependencies](../../../library/packages/README.md)

## Historical Validation and Evidence

These records apply only to their respective dates, configurations, and scenarios. They do not establish current full-scope acceptance on the real robot.

- [Initial Deployment Acceptance, 2026-09-30](ACCEPTANCE.md)
- [Response V2 Validation](RESPONSE_V2_20261008.md) · [Deployment](RESPONSE_V2_DEPLOYMENT_20261008.md) · [Failure Records](RESPONSE_V2_FAILURES_20261008.md)
- [Battery Protection Acceptance, 2026-10-08](BATTERY_PROTECTION_VALIDATION_20261008.md)
- [Adaptive Lie-Down Implementation and Validation, 2026-10-10](ADAPTIVE_LIE_20261010.md)
- [Simulation Acceptance](../../d2_sim/ACCEPTANCE.md) · [Battery Node Acceptance](../../yde_bms/ACCEPTANCE.md)
- [Documentation Reorganization Record](DOCUMENTATION_CHANGES_20261015.md)

The old directory organization and removed research materials can be viewed at Git commit `36a046c`. Historical release materials under `releases/d2-motion-v1.0/` were untracked at the time and are no longer in the working tree; they are not an installation-package entry point.

## Reading and Maintenance Conventions

The text preceding each command block states whether it is read-only, opens hardware, changes interfaces, or writes to motors. Cross-check current parameters against the source, the actual installed configuration, and the runtime entry point. If conflicts cannot be resolved, record the differences instead of guessing the version.

This directory is installed to `install/share/d2_deploy/docs/` by the package's existing CMake configuration. Relative links across packages and to the repository root follow the source-tree layout. Start from the root README for complete navigation; this documentation update does not rebuild installed copies.

The organization draws on the dependency and feature navigation in [rl_sar](https://github.com/fan-ziqi/rl_sar) and the step-by-step workflow in the [Unitree Real-Robot Deployment Guide](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/deploy_real/README.md). Devices, commands, and button mappings come from this project rather than being copied from upstream.

## Validation After Policy Cleanup

Only d2_active is currently shipped. `scripts/verify_d2.sh` uses the installed current model and 1200 frames of reference data, producing `active-policy-regression.log/json`. Historical `inference.json` and 31500 model records in evidence remain unchanged and are not current acceptance results. General control and protection tests are retained; V4-specific tests have been removed.

## Kinatric licensing

Kinatric-owned software contributions are GPL-3.0-or-later; Kinatric-owned hardware designs are CERN-OHL-W-2.0. Original third-party terms remain applicable. See [repository coverage](../../../LICENSING.md), [full license texts](../../../LICENSES/) and [third-party notices](../../../THIRD_PARTY_NOTICES.md).
