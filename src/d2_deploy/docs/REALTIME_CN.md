# 200 / 500 Hz Real-Time Pipeline Optimization (2026-10-02)

Motor commands still default to 200 Hz. `command_hz` accepts only 200 or 500, corresponding to 5 ms and 2 ms; the ONNX policy independently remains at 50 Hz. 500 Hz is a configurable capability awaiting real-robot acceptance, not proof that the current hardware loop achieves it.

`real_time` supports `motor_cpu: 4, motor_priority: 60, policy_cpu: 5, can_rx_cpu: 6, can_rx_priority: 70, imu_cpu: 7, imu_priority: 65`. The four CAN receive threads share a CPU and priority, processing at most 128 frames per turn and yielding to equal-priority threads when the budget is exhausted. CAN / IMU affinity and FIFO setup must complete before pre-enable preparation. Pure-software backends do not configure these hardware threads or real-time permissions.

CAN feedback uses `SO_TIMESTAMPNS` kernel receive times conservatively converted to monotonic time. Frames older than 20 ms, missing/future timestamps, or frames during clock-jump quarantine do not refresh feedback. This measures only queuing after kernel receipt, not USB, MCU, or CAN-wire latency; bounded firmware/driver queues and bench measurements are still required. New timestamps are rejected for at least 20 ms after a clock jump, while existing feedback timeouts still stop control.

Missed control periods are skipped, never replayed in catch-up bursts. Short PI mutex locks protect each bus's three-motor snapshot. bus-off, TX timeout, unavailable sockets, and send failures still trigger STOP. Other CAN diagnostics and drop counters no longer permanently lock transmission; actual feedback-age and motor-fault checks remain active. No automatic re-enabling occurs.

Feedback / IMU timeout remains 20 ms, control lateness 10 ms, policy deadline 20 ms, and action timeout 60 ms. Motor `canTimeout=2000` means 100 ms (RS06 260713 manual: 20000 means 1 s). It is still written and read back before enabling, and original parameters are restored only after STOP confirmation. Joint directions, zero positions, mechanical limits, temperature, torque, and tilt switches retain their existing settings.

CSV and terminal output use background threads. Full log queues, open failures, and disk-write failures only drop logs and increment warning counters. Stand-up/lie-down programs may explicitly set `--output FILE` on hardware or in simulation; no file log is added by default. CSV adds `motor_period_ns`, `wake_lateness_ns`, and `feedback_age_ns`; exit summaries add `cycles`, `skipped_cycles`, `log_dropped`, and `log_ok`. Before sending, the same monotonic timestamp rechecks the 10 ms period deadline and 20 ms feedback age so snapshots that aged during computation cannot generate commands. Feedback age here remains software-backend or kernel-receive age, not hardware end-to-end latency.

The following validation does not open CAN / IMU or enable motors:

```bash
source scripts/env_d2.sh
ctest --test-dir build/d2_deploy --output-on-failure
python3 scripts/software_acceptance.py "$PWD" "$PWD/log/rt-baseline-200"
python3 scripts/rt_software_acceptance.py "$PWD"
```

Pure-software measurements may explicitly add `--simulate-rt`, which requires `--simulate` and cannot be combined with `--fast`. It still creates only `SimBackend`, but the main control thread uses configured CPU/FIFO/mlock settings, while the RL policy thread uses its configured CPU and explicit SCHED_OTHER/0. Default `--simulate` requests no real-time privileges. Display/CSV writers are created before raising the main thread's priority. This measures control-code scheduling, not CAN / IMU or motor acceptance.

```bash
python3 scripts/software_acceptance.py "$PWD" "$PWD/log/rt-profile-200" --simulate-rt
python3 scripts/rt_software_acceptance.py "$PWD" --simulate-rt
```

This explicit measurement mode requires the configured CPUs and mlock/FIFO permissions. The 500 Hz script also reads `/proc` to verify main-thread CPU4/FIFO60, policy CPU5/SCHED_OTHER, and locked memory, retaining thread evidence. Test scripts use deployment-default CPU assignments; update acceptance expectations when changing affinity configuration.

Added regression coverage includes stale kernel-queued packets, forward/backward clock jumps, future/missing timestamps, CAN error classification, 200/500 Hz skipped periods, receive-startup failure, bounded-log overflow/failure, 500 Hz software flows, and an independent 50 Hz policy. Real motors, USB disconnection, watchdogs, and end-to-end latency require separate acceptance. Existing RT scheduling tests and software simulation cannot replace real IMU/CAN consumption validation.

## Shared IMU Reader and Time Correction

This work retains the running `6.1.75-rt16-navbot` kernel without reflashing or changing generic cdc_acm / TTY / xHCI drivers. Control remains CPU4/FIFO60, policy CPU5/SCHED_OTHER, CAN RX CPU6/FIFO70, and IMU CPU7/FIFO65. Existing runtime tools temporarily set shared USB IRQ CPU6/FIFO80 and CPU frequency, restoring them on exit. PM QoS 0 remains explicitly optional at runtime.

D2 and the standalone ROS node share `atom_imu::Reader`. Fixed-capacity parsing permits at most 16 reads per cycle and a 1 ms processing budget, committing the latest valid sample only after draining the current queue. Overruns do not refresh health time; incomplete frames are retained and the thread blocks for 1 ms to prevent continuous FIFO CPU monopolization. Mounting transforms occur outside the PI lock; only samples, connection state, and counters are copied inside.

`Snapshot.imu_stamp` is estimated monotonic sample time. Added fields are `imu_receipt_ns`, `imu_device_us`, `imu_sequence`, and `imu_connected`. Receive age and estimated sample age both use the existing 20 ms deadline; runtime, pre-send, pre-enable, and policy observation-age checks retain both times. The D2 hardware adapter forwards metadata from the same read without fetching another snapshot. Device and host are not hardware-synchronized; estimated sample age cannot be claimed as absolute sampling latency.

Device-time wraparound is unwrapped normally. Duplicate frames, bad CRCs, non-finite values, and invalid quaternions are discarded and counted. Drift correction is limited to 2000 ppm based on elapsed time; correction toward fresher times requires drained input, receive intervals below 20 ms, and residuals no greater than 2 ms. Backlogs and interrupted streams cannot re-anchor to 'now'. Hard I/O faults or device-time resets terminate the D2 receive thread and mark the connection unavailable through the existing fault exit; no automatic reconnection resumes motion. The ROS diagnostic node permits explicit resynchronization. A single overrun or bad frame only increments counters and does not directly stop operation before 20 ms is exceeded.

RL and stand-up/lie-down CSV files append `imu_receipt_age_ns`, `imu_sample_age_ns`, `imu_device_us`, `imu_sequence`, and `imu_connected`. Formatting and disk writes run in the background; logging failures retain warning counts. The exit summary's `imu` object contains receive, CRC, invalid, discarded, duplicate, overrun, reset, and I/O-error counters.

The standalone read-only measurement entry point uses production `d2::Imu`, CPU7/FIFO65 reception, and CPU4/FIFO60 consumption at 200 Hz. It opens only the specified IMU data serial port, with no CAN/motor backend. It cannot share the port with a ROS IMU node or real D2 control. The example requires existing real-time privileges; outer runtime tools manage and record IRQ, frequency, and PM QoS conditions:

```bash
source scripts/env_d2.sh
ros2 run d2_deploy imu_readonly_probe \
  --device /dev/serial/by-id/usb-XRobot_Atom_Dual_IMU_XRobot-IMU-V5.2-34002C001657484835393620-if00 \
  --duration-s 600 --output /home/navbot/deployment-logs/imu-readonly-example
```

`d2_imu_health_test` feeds shared-reader results through PTYs into D2 snapshots and actual health checks, covering fragmented/bad/duplicate frames, both ages, pre-enable rejection, device reset, and hard disconnection. `d2_hardware_adapter_test` covers round-tripping the new metadata; software fault injection also supports `imu_receipt_stale`, `imu_disconnect`, and `imu_clock_reset`. These tests do not establish real-robot performance or motion acceptance; actual measurements are assessed through separate records in the delivery directory.

Since 2026-10-03, the standalone stand-up/lie-down entry point creates no IMU receive thread, reads no IMU serial port, and performs no IMU or tilt checks. This page's IMU reception and freshness rules apply to RL and standalone IMU diagnostics.
