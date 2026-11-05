# RobStride CAN Protocol and SocketCAN Library

Provides RS06 frame encoding/decoding, SocketCAN communication, and offline tests for the protocol and hardware-zeroing scripts, supporting current D2 stand-up/lie-down motions, joint demonstrations, and zeroing tools.

Run hardware-free checks from the project root:

```bash
ctest --test-dir build/robstride_can --output-on-failure
python3 -B scripts/test_rs06_zero.py
```

See the [Motor Zeroing / CAN ID Manual](../d2_deploy/docs/MOTOR_TOOLS_CN.md) for current entry points and procedures. See the [Troubleshooting Manual](../d2_deploy/docs/TROUBLESHOOTING_CN.md) for logs and CAN / motor connection-loss diagnosis. The old `real_d2_stand.sh` and `README_D2_ZERO_CN.md` are no longer entry points.

Configuration checks do not open hardware: from the project root, run `source scripts/env_d2.sh`, then `ros2 launch rl_sar rl_real_d2.launch.py mode:=stand test:=true check_config:=true`. Using only `test:=true` enters real-hardware testing.

The old `rs06_bench`, `test_d2_rs06.sh`, `test_d2_four_motors.sh`, and four-motor reciprocating, speed, and IMU-coupled experiments were retired on 2026-09-23. Their source, configuration, tests, and documentation are archived at `deliverables/cleanup-20260923/robot-before.tar.gz` in the Windows workspace. See the cleanup report in the same directory for the archive inventory and recovery steps. Restoring old functionality also requires restoring the corresponding CMake/package.xml files and rebuilding; copying old executables alone is insufficient.
