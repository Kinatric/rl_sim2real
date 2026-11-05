"""Physical IMU read only; no controller, motor commands or IMU commands."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
root=Path(sys.argv[1]).resolve()
logs=root/'log'
logs.mkdir(parents=True, exist_ok=True)
env=dict(os.environ,ROS_DOMAIN_ID='87',ROS_LOCALHOST_ONLY='1')
node_log=(logs/'imu-node-readonly.log').open('w')
node=subprocess.Popen([str(root/'install/lib/atom_imu/atom_imu_node'),'--ros-args','--params-file',str(root/'install/share/atom_imu/config/rk3576.yaml')],env=env,stdout=node_log,stderr=subprocess.STDOUT)
try:
    time.sleep(1)
    if node.poll() is not None:raise RuntimeError('IMU node exited; see imu-node-readonly.log')
    with (logs/'imu-observer-readonly.log').open('w') as log:
        result=subprocess.run(['/usr/bin/python3',str(root/'src/atom_imu/test/observe.py'),'--seconds','60','--out',str(logs/'imu-readonly.json')],env=env,stdout=log,stderr=subprocess.STDOUT,timeout=75)
    if result.returncode:raise RuntimeError('IMU acceptance failed; see imu-observer-readonly.log')
    print((logs/'imu-readonly.json').read_text())
finally:
    if node.poll() is None:
        node.send_signal(signal.SIGINT)
        try:node.wait(timeout=5)
        except subprocess.TimeoutExpired:node.kill();node.wait()
    node_log.close()
