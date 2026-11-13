# D2 Control Software

RK3576 / ROS 2 Jazzy. All launch entry points use `rl_sar`. `rl_real_d2` uses CAN, IMU, and CPU ONNX; `rl_real_d2_stand` handles standalone stand-up/lie-down motions without reading the IMU or linking ONNX Runtime. Shared hardware interfaces are in `robot_core`, and the D2 adapter requires twelve leg joints.

## Field Documentation

- [Field Operations: From Power-On to Exit](docs/OPERATIONS.md)
- [Xbox / LiteRadio 4 Controllers](docs/GAMEPAD.md)
- [Motor Zeroing](docs/MOTOR_TOOLS.md#zero) · [CAN IDs](docs/MOTOR_TOOLS.md#can-id)
- [Log Inspection, CAN / Motor Connection Loss, and Common Faults](docs/TROUBLESHOOTING.md)
- [Current Configuration, Policy Hash, and Scope of Validation](docs/CURRENT_STATE.md)
- [Complete Documentation Index](docs/README.md)

## Configuration Checks

Run from the project root. These commands do not open CAN/IMU devices:

```bash
source scripts/env_d2.sh
ros2 launch rl_sar rl_real_d2.launch.py test:=true check_config:=true
ros2 launch rl_sar rl_real_d2.launch.py mode:=stand test:=true check_config:=true
```

Using `test:=true` alone accesses real hardware. Pending hardware acceptance indicators remain in place; passing software checks does not establish full-scope acceptance on the real robot. The default motion configuration, active model, and differences in their provenance are documented in the [Current Baseline](docs/CURRENT_STATE.md).

## Maintenance and Development

[Deployment and Rollback](docs/DEPLOYMENT.md) · [ROS2 Interfaces](docs/ROS2.md) · [Velocity Control](docs/VELOCITY_CONTROL.md) · [Low-Battery Protection](docs/BATTERY_PROTECTION.md) · [MuJoCo Simulation](../d2_sim/README.md)

The README and docs in this directory are installed to `install/share/d2_deploy/` by the existing CMake configuration. Editing source documentation does not automatically update installed copies.

## Kinatric licensing

Kinatric-owned software contributions are GPL-3.0-or-later; Kinatric-owned hardware designs are CERN-OHL-W-2.0. Original third-party terms remain applicable. See [repository coverage](../../LICENSING.md), [full license texts](../../LICENSES/) and [third-party notices](../../THIRD_PARTY_NOTICES.md).
