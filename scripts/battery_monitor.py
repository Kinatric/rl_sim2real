#!/usr/bin/env python3
"""Subscribe only: measure an already running battery node without opening hardware."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import statistics
import time
import rclpy
from sensor_msgs.msg import BatteryState
from diagnostic_msgs.msg import DiagnosticArray


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration-s', type=float, default=1800)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not math.isfinite(args.duration_s) or args.duration_s < 1:
        parser.error('duration must be finite and >=1 second')
    rclpy.init()
    node = rclpy.create_node('battery_acceptance_observer')
    arrivals, stamps, invalid = [], [], []
    first = latest = None
    latest_comm = {}
    levels = {}
    diag_count = 0
    started = time.monotonic()
    start_utc = datetime.now(timezone.utc).isoformat()

    def battery(msg):
        nonlocal first, latest
        arrival = time.monotonic()
        arrivals.append(arrival)
        stamps.append(msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)
        latest = dict(voltage=msg.voltage, current=msg.current, soc=msg.percentage,
                      charge_ah=msg.charge, capacity_ah=msg.capacity, design_capacity_ah=msg.design_capacity,
                      temperature_c=msg.temperature, cells=len(msg.cell_voltage), cell_voltage=list(msg.cell_voltage))
        if first is None:
            first = latest.copy()
        if not (math.isfinite(msg.voltage) and msg.voltage > 0 and math.isfinite(msg.current)
                and 0 <= msg.percentage <= 1 and len(msg.cell_voltage) >= 3):
            invalid.append(dict(elapsed_s=arrival-started, values=latest))

    def diagnostics(msg):
        nonlocal latest_comm, diag_count
        for status in msg.status:
            if status.name == 'battery/communication':
                latest_comm = {v.key: v.value for v in status.values}
                diag_count += 1
                if arrivals:
                    level = status.level[0] if isinstance(status.level, bytes) else int(status.level)
                    levels[str(level)] = levels.get(str(level), 0) + 1

    node.create_subscription(BatteryState, '/battery/state', battery, 10)
    node.create_subscription(DiagnosticArray, '/diagnostics', diagnostics, 10)
    next_progress = started + 10
    interrupted = False
    try:
        while not arrivals or time.monotonic() - arrivals[0] < args.duration_s:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if not arrivals and now - started > 15:
                raise RuntimeError('No battery samples within 15 seconds')
            if arrivals and now - arrivals[-1] > 10:
                raise RuntimeError('Battery publishing stopped for more than 10 seconds')
            if now >= next_progress:
                print(json.dumps(dict(elapsed_s=round(now-started, 1), samples=len(arrivals),
                                      battery=latest, communication=latest_comm), ensure_ascii=False), flush=True)
                next_progress = now + 60
    except (KeyboardInterrupt, RuntimeError) as exc:
        interrupted = True
        invalid.append({'observer_error': str(exc)})
    finally:
        end = time.monotonic()
        intervals = [b-a for a,b in zip(arrivals, arrivals[1:])]
        complete = bool(arrivals) and end-arrivals[0] >= args.duration_s
        passed = (complete and not interrupted and len(arrivals) >= args.duration_s * .9 and
                  bool(intervals) and .9 <= statistics.median(intervals) <= 1.1 and max(intervals) < 2.5 and
                  all(b>a for a,b in zip(stamps, stamps[1:])) and not invalid and
                  int(latest_comm.get('communication_errors', -1)) == 0 and
                  set(levels).issubset({'0'}) and diag_count >= args.duration_s * .8)
        report = dict(start_utc=start_utc, end_utc=datetime.now(timezone.utc).isoformat(),
                      requested_duration_s=args.duration_s, elapsed_s=end-started, complete=complete, passed=passed,
                      samples=len(arrivals), diagnostics=diag_count, communication_levels=levels,
                      interval_median_s=statistics.median(intervals) if intervals else None,
                      interval_max_s=max(intervals) if intervals else None,
                      publish_hz=(len(arrivals)-1)/(arrivals[-1]-arrivals[0]) if len(arrivals)>1 else None,
                      increasing_timestamps=all(b>a for a,b in zip(stamps, stamps[1:])),
                      first=first, last=latest, final_communication=latest_comm, invalid=invalid)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
        print(json.dumps(report, ensure_ascii=False), flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
