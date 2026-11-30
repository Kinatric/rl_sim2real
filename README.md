# rl_sim2real: Kinatric D2

ROS 2 Jazzy / ARM64, with support for D2 stand-up and lie-down motions, CPU-based ONNX policies, Xbox / LiteRadio 4 remote control, keyboard and navigation control, battery monitoring, and standalone MuJoCo simulation.

Onboard directory: `/home/navbot/project/rl_sim2real`. Repository: [Kinatric/rl_sim2real](https://github.com/Kinatric/rl_sim2real). Documentation last verified: 2026-10-15.

## Field Operations

| Task | Start here |
|---|---|
| Power on, start, stand up, walk, lie down, and exit | [Field Operations Manual](src/d2_deploy/docs/OPERATIONS.md) |
| Check Xbox / LiteRadio 4 controls and automatic selection rules | [Controller Guide](src/d2_deploy/docs/GAMEPAD.md) |
| Set motor zero positions | [Motor Zeroing Procedure](src/d2_deploy/docs/MOTOR_TOOLS.md#zero) |
| Set CAN IDs, resolve conflicts, and resume interrupted setup | [CAN ID Setup Procedure](src/d2_deploy/docs/MOTOR_TOOLS.md#can-id) |
| Inspect logs and troubleshoot CAN / motor connection loss or startup failures | [Logs and Troubleshooting](src/d2_deploy/docs/TROUBLESHOOTING.md) |
| Verify the current configuration, model, and scope of validation | [Current Onboard Baseline](src/d2_deploy/docs/CURRENT_STATE.md) |
| Find deployment, ROS2, simulation, and historical acceptance records | [Complete Documentation Index](src/d2_deploy/docs/README.md) |

## Most Common Log Command

```bash
journalctl -u d2-select-launcher.service -f
```

Ctrl+C only closes this log viewer. An `active` service status only indicates that the listener is running; after startup, wait for `Ready for A` or `Ready for SD` before operating the robot. For a normal shutdown, verify `stopped=1 parameters_restored=1` and the report for that shutdown. See [Field Operations](src/d2_deploy/docs/OPERATIONS.md) for details.

## Configuration Checks

The following commands only check the configuration and model; they do not open CAN/IMU devices:

```bash
cd /home/navbot/project/rl_sim2real
source scripts/env_d2.sh
ros2 launch rl_sar rl_real_d2.launch.py test:=true check_config:=true
ros2 launch rl_sar rl_real_d2.launch.py mode:=stand test:=true check_config:=true
```

Using `test:=true` on its own accesses real hardware; it is not a simulation switch. Full-scope hardware acceptance testing is still incomplete, and existing acceptance status indicators remain unchanged.

## Development and Maintenance

- [Dependencies, Build, and Rollback](src/d2_deploy/docs/DEPLOYMENT.md) · [Offline Dependency Packages](library/packages/README.md)
- [ROS2 Interfaces](src/d2_deploy/docs/ROS2.md) · [MuJoCo Simulation](src/d2_sim/README.md)
- [Battery Node](src/yde_bms/README.md) · [Low-Battery Protection](src/d2_deploy/docs/BATTERY_PROTECTION.md)

`src/` contains six onboard packages and the standalone simulation, `scripts/` contains tools, `policy/` contains models, and `library/` contains dependencies. `build*/install*/log*/` directories contain generated artifacts. Documentation in the source tree can be read immediately after editing; installed copies are updated during the next regular build. There is no need to restart services to view documentation.

## License

Kinatric-owned software and firmware contributions are licensed under **GPL-3.0-or-later**. Kinatric-owned robot hardware designs and associated manufacturing documentation are licensed under **CERN-OHL-W-2.0**, subject to the file coverage in [LICENSING.md](LICENSING.md). Third-party material retains its original licenses and attribution; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Both full license texts are included in [licenses/](licenses/). Kinatric-owned trained policy weights are also GPL-3.0-or-later; see the coverage table and provenance requirements.

PCB designs and PCB source files are proprietary and excluded from the hardware license grant. Native CAD part and assembly files remain private; published mechanical files are exports. See [LICENSING.md](LICENSING.md) for coverage.
