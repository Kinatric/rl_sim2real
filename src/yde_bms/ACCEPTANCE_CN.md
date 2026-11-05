# Battery RS485 Implementation and Acceptance Record

Acceptance dates: 2026-10-07–2026-10-08 (Beijing time). Target:
`navbot@192.168.0.138:/home/navbot/project/rl_sim2real`。

## Deployed Components

- ROS 2 Jazzy, ARM64, kernel `6.1.75-rt16-navbot`.
- Independent `yde_bms` package, C++17 / rclcpp / libmodbus, read-only function codes 03/04.
- Both `libmodbus-dev` and `libmodbus5`: `3.1.10-1ubuntu1`.
- Physical device: `/dev/ttyS8`, 9600 / 8N1, slave 1, function code 04, automatic transmit/receive direction.
- Device reported 12 series cells, 3 Ah design capacity, one NTC, and all nine extended registers readable.
  Full-charge capacity is learned by the BMS; 2.9 Ah was read on October 8 and is not forced to equal design capacity.
- `/battery/state` and `/diagnostics` run independently of motion. No BMS writes, MOS control, or motion-protection actions were added.
- Local and onboard files were merged individually, preserving unrelated uncommitted changes. Onboard backups of the three original integration files are at
  `log/bms-deploy/before-1791362061474849448/`。

Final node binary SHA-256:

```text
6f8f26865bc653b34c8c90465024c14010dd8b89bb9b69036d22abf4c9e8a928
```

## Software Validation

| Check | Result | Record |
|---|---|---|
| Final battery-package unit and PTY integration tests | Passed; colcon: 8 tests, 0 errors, 0 failures, 0 skipped | `log/bms-deploy/final-retest-20261008.log` |
| October 7 full-project verification entry point | Passed; 157 Python tests; package summary: 64 tests, 0 errors, 0 failures, 1 existing skip | `log/reports/verify-d2-20261007T084106Z.log` |
| Initial 10-second physical-device subscription | 10 samples, approximately 0.9997 Hz, 0 communication errors | `log/bms-deploy/initial-10s.json` |
| Serial release, service recovery, restart after abnormal process exit | Passed; controller-selection service PID remained unchanged | `log/bms-deploy/service-check.json` |

Unit tests cover negative current/temperature, SOC and capacity units, series-cell count, invalid values, and protection states.
PTY tests use the actual C++ node and libmodbus, covering fragmented frames, CRC errors, wrong addresses, truncated frames,
Modbus exceptions, unsupported individual extended registers, duplicate startup, timeouts, device replacement, recovery, and shutdown.
Tests assert that all transmitted frames use only 03/04 and reject write-function configurations. Diagnostics continue without data;
the 3-second staleness threshold appeared within 3.3 seconds in tests, and recovery completed within 10 seconds.

The final version corrected extended-read scheduling: the next read is scheduled from the sampling-cycle start, avoiding query duration
adding an extra full sampling period. The corresponding period regression passed. Battery-package tests were rerun afterward.
The full-project verification record reflects the project on October 7, not acceptance of subsequent changes to other features.

## Boot and Services

When work resumed on October 8, the board had rebooted once. Read-only checks confirmed:

- `d2-battery.service` was enabled / active / running.
- It started approximately 10.09 seconds after boot, with no abnormal restarts at inspection (`NRestarts=0`).
- Runs as navbot / dialout, CPU0–3, normal scheduling, nice 5; logs to journal.
- The controller-selection service was also running; battery startup does not depend on motion.

Evidence: `log/bms-deploy/boot-check-20261008.json`. The board's wall clock was not yet synchronized at boot;
the record retains raw systemd times. Startup order and elapsed time since boot use monotonic time.
No additional controller reboot or physical-motion program startup was performed for this acceptance.

## Final-Version Continuous Run

Completed 1800 seconds of independent subscription monitoring using `scripts/battery_monitor.py`:
2026-10-08 08:47:10–09:17:11 Beijing time, total observation duration 1800.90 seconds.
Final report: `log/bms-deploy/soak-final-20261008.json`; progress is in the same-named `.log`.
This observer only subscribes to ROS messages and does not open the serial port.

| Metric | Result |
|---|---|
| Complete / passed | `complete=true` / `passed=false` |
| Battery samples / diagnostic messages | 1796 / 1752 |
| Mean publication rate | 0.99739 Hz |
| Median / maximum sample interval | 1.00001 s / 5.25042 s |
| Increasing timestamps / invalid samples | Yes / 0 |
| Communication errors / timeouts / CRC errors | 2 / 2 / 0 |
| Final state | Connected, latest error empty, normal reads |
| Final battery data | 48.83 V, -0.30 A, 92.66%, 26.8 °C, 12 series cells |

This run did not meet the observer's requirements of zero communication errors, no stale diagnostics, and maximum interval below 2.5 seconds.
Therefore, **software and recovery mechanisms were validated, but strict real-device stability failed**; full acceptance cannot be claimed.

The October 7 old-version observation was intentionally stopped during the scheduling correction and lasted only 640 seconds;
`complete=false` in `soak-1800s.json` is an incomplete record, not evidence of a 30-minute pass.

### Intermittent Timeouts on October 8

The user confirmed no battery, RS485 wiring, or robot-switch operations around 09:10.
Two response timeouts occurred during this observation. Original logs (Beijing time):

| Time | Event |
|---|---|
| 09:10:11.597 | Read of temperature register decimal 80 / `0x0050` timed out; recovery began |
| 09:10:12.997 | Diagnostics became STALE; new valid battery samples stopped |
| 09:10:13.097 | After reconnecting, metadata read at decimal 99 / `0x0063` timed out |
| 09:10:15.697 | Valid reads resumed; diagnostics returned to OK |

Recovery took approximately 4.1 seconds from the first error. The service neither exited nor was restarted by systemd.
Afterward, only the battery node held `/dev/ttyS8` (locking and libmodbus handles in the same process);
UART statistics reported no framing errors/overruns, and contemporaneous kernel logs had no relevant events.
This evidence does not establish the timeout root cause and cannot support a zero-error stability pass.
The default full-response timeout remains 500 ms; acceptance was not changed by increasing timeouts or ignoring errors.

Raw evidence: `log/bms-deploy/runtime-journal-20261008.log`,
`log/bms-deploy/timeout-investigation-20261008.json`。
Further diagnosis requires bus transmit/receive timing and BMS state at the time of failure.

## Physical Tests Not Yet Performed

- Cross-check with a multimeter or vendor host software: deferred at the user's request.
- Physical RS485 unplug/replug and charging conditions: not performed; simulated serial tests currently cover disconnect/reconnect and signed-value parsing.
- Physical robot controller start/stop motion: not triggered for battery acceptance; service isolation and software flows were verified.

See [README.md](README.md) for commands, parameters, data semantics, and rollback.
