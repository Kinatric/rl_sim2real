#!/usr/bin/env python3
"""Read-only ROS acceptance subscriber; same Reliable QoS as D1."""
import argparse
import json
import math
import statistics
import time
import rclpy
from sensor_msgs.msg import Imu


def main():
    args = argparse.ArgumentParser()
    args.add_argument('--seconds', type=float, default=60)
    args.add_argument('--out', required=True)
    opt = args.parse_args()
    rclpy.init(); node = rclpy.create_node('atom_acceptance_observer')
    rows = []
    def receive(msg):
        q = msg.orientation
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        a = msg.linear_acceleration
        g = msg.angular_velocity
        vals = [q.w,q.x,q.y,q.z,a.x,a.y,a.z,g.x,g.y,g.z]
        rows.append((time.monotonic(), stamp, (time.time_ns()-stamp)/1e6,
                     math.sqrt(sum(x*x for x in vals[:4])),
                     math.sqrt(a.x*a.x+a.y*a.y+a.z*a.z),
                     all(math.isfinite(x) for x in vals)))
    node.create_subscription(Imu, '/imu/data', receive, 10)
    end = time.monotonic()+opt.seconds
    while time.monotonic()<end:
        rclpy.spin_once(node, timeout_sec=.05)
    def stats(v):
        v=sorted(v)
        return dict(min=v[0],max=v[-1],mean=statistics.mean(v),p99=v[int(.99*(len(v)-1))])
    assert len(rows)>2, 'No IMU messages'
    result = dict(samples=len(rows), hz=(len(rows)-1)/(rows[-1][0]-rows[0][0]),
                  finite=all(r[5] for r in rows),
                  increasing_stamps=all(b[1]>a[1] for a,b in zip(rows,rows[1:])),
                  age_ms=stats([r[2] for r in rows]),quat_norm=stats([r[3] for r in rows]),
                  acceleration_mps2=stats([r[4] for r in rows]),
                  host_interval_ms=stats([(b[0]-a[0])*1000 for a,b in zip(rows,rows[1:])]))
    with open(opt.out, 'w') as f: json.dump(result,f,indent=2)
    print(json.dumps(result,indent=2))
    node.destroy_node(); rclpy.shutdown()
    assert 180 < result['hz'] < 210
    assert result['finite'] and result['increasing_stamps']
    assert result['age_ms']['p99'] < 30 and result['age_ms']['max'] < 100
    assert abs(result['quat_norm']['mean']-1) < 1e-5


if __name__ == '__main__': main()
