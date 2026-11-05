"""Exercise only config checks and explicit software backends."""
import json
import csv
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

root = Path(sys.argv[1]).resolve()
options = sys.argv[2:]
rt_options = ['--simulate-rt'] if '--simulate-rt' in options else []
paths = [arg for arg in options if arg != '--simulate-rt']
assert len(paths) <= 1, 'usage: software_acceptance.py ROOT [LOG_DIR] [--simulate-rt]'
bridge = root / 'install/lib/rl_sar/rl_real_bridge'
logs = Path(paths[0]).resolve() if paths else root / 'log/software'
logs.mkdir(parents=True, exist_ok=True)
records = []

def run(name, arguments, expected=0, seconds=45, needle=None):
    # Mandatory safe operation, independent of all callers.
    assert '--check-config' in arguments or '--simulate' in arguments
    start = time.monotonic()
    runtime_options = rt_options if '--simulate' in arguments and '--simulate-rt' not in arguments else []
    result = subprocess.run([str(bridge), '--robot', 'd2', *arguments, *runtime_options], stdin=subprocess.DEVNULL, text=True, capture_output=True, timeout=seconds)
    text = result.stdout + result.stderr
    (logs / (name+'.log')).write_text(text)
    if result.returncode != expected or (needle and needle not in text):
        raise RuntimeError(f'{name}: expected {expected}, got {result.returncode}; see {logs / (name+".log")}')
    records.append(dict(name=name, code=result.returncode, duration_s=time.monotonic()-start))

for mode in ['rl', 'stand']:
    run(mode+'-test-config', ['--mode', mode, '--test', '--check-config'])
    run(mode+'-formal-pending', ['--mode', mode, '--check-config'], expected=2)
    run(mode+'-software-config', ['--mode', mode, '--simulate', '--check-config'])
    run(mode+'-rt-software-config', ['--mode', mode, '--simulate', '--simulate-rt', '--check-config'])
    run(mode+'-rt-needs-simulation', ['--mode', mode, '--simulate-rt', '--check-config'], expected=2, needle='requires --simulate')

run('stand-rt-rejects-fast', ['--mode', 'stand', '--simulate', '--simulate-rt', '--fast', '--duration-s', '1', '--check-config'], expected=1, needle='requires real monotonic time')

run('stand-output-config', ['--mode', 'stand', '--test', '--check-config', '--output', str(logs/'config-check-unused.csv')])
assert not (logs/'config-check-unused.csv').exists(), 'config check opened the log/hardware path'

run('stand-cycle', ['--mode','stand','--simulate','--duration-s','14','--events','1.2:0,8:9', '--output',str(logs/'stand-cycle.csv')], needle='stopped=1 parameters_restored=1')
run('rl-cycle', ['--mode','rl','--simulate','--duration-s','18','--events','1.2:0,8:1,11:0,14:9', '--output',str(logs/'rl-cycle.csv')], needle='stopped=1 parameters_restored=1')
for fault in ['feedback_drop','bus_disconnect','motor_fault','send_fail']:
    run('fault-'+fault,['--mode','stand','--simulate','--duration-s','3','--fault',fault], expected=1, needle='fault cleanup stopped=1 parameters_restored=1')
for fault in ['imu_stale','imu_receipt_stale','imu_disconnect','imu_clock_reset']:
    run('stand-rejects-'+fault,['--mode','stand','--simulate','--duration-s','0.6','--fault',fault], expected=1, needle='fault cleanup stopped=1 parameters_restored=1')
    run('rl-rejects-'+fault,['--mode','rl','--simulate','--duration-s','0.6','--fault',fault], expected=1, needle='fault cleanup stopped=1 parameters_restored=1')
with (logs/'stand-cycle.csv').open() as stream:
    rows=list(csv.DictReader(stream))
assert rows and all(row['imu_connected']=='1' for row in rows), 'adaptive stand requires valid IMU'

for fault in ['slow_inference','stuck_inference']:
    run('fault-'+fault,['--mode','rl','--simulate','--duration-s','14','--events','1.2:0,8:1','--fault',fault, '--output',str(logs/(fault+'.csv'))], expected=0, needle='policy fault:')
    with (logs/(fault+'.csv')).open() as stream:
        rows=list(csv.DictReader(stream))
    reasons=[row['protection_reason'] for row in rows if row['protection_reason']]
    assert any('20ms' in reason or '60ms' in reason for reason in reasons), (fault,reasons)
    assert any(row['state']=='Passive' and row['protection_reason'] for row in rows), fault

for name, required in [('stand-cycle',{'GetUp','Stand','GetDown','Passive'}),('rl-cycle',{'Stand','Warmup','Blend','RL','ReturnStand','GetDown'})]:
    with (logs/(name+'.csv')).open() as stream:
        states={row['state'] for row in csv.DictReader(stream)}
    assert required.issubset(states),(name,states)

process = subprocess.Popen([str(bridge),'--robot','d2','--mode','stand','--simulate',*rt_options,'--duration-s','30'], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
time.sleep(.8);process.send_signal(signal.SIGTERM)
output,_ = process.communicate(timeout=5)
(logs/'signal-exit.log').write_text(output)
assert process.returncode == 0 and 'stopped=1 parameters_restored=1' in output
records.append(dict(name='signal-exit',code=process.returncode))
(logs/'summary.json').write_text(json.dumps(records,indent=2))
print(json.dumps(records,indent=2))
