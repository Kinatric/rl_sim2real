"""Exec identity, stdin and signal tests using a fake program; no hardware."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile

executable = str(Path(sys.argv[1]).resolve())
with tempfile.TemporaryDirectory() as directory:
    prefix = Path(directory)
    marker = prefix / 'share/ament_index/resource_index/packages/d2_deploy'
    marker.parent.mkdir(parents=True); marker.touch()
    (prefix / 'share/d2_deploy').mkdir()
    bin_dir = prefix / 'lib/d2_deploy'; bin_dir.mkdir(parents=True)
    script = '''#!/usr/bin/python3
import json,os,signal,sys
if "--duration-s" in sys.argv:
    signal.signal(signal.SIGTERM,lambda *_: sys.exit(23))
    print("ready",flush=True)
    signal.pause()
else:
    print(json.dumps(dict(pid=os.getpid(),args=sys.argv[1:],stdin=sys.stdin.readline().strip())))
'''
    for name in ['rl_real_d2', 'rl_real_d2_stand']:
        target = bin_dir / name; target.write_text(script); target.chmod(0o755)
    env = dict(os.environ, AMENT_PREFIX_PATH=str(prefix))
    command = [executable, '--robot', 'd2', '--mode', 'rl', '--test', '--check-config']
    process = subprocess.Popen(command, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    output, error = process.communicate('terminal-input\n', timeout=5)
    assert process.returncode == 0, error
    result = json.loads(output)
    assert result['pid'] == process.pid and result['stdin'] == 'terminal-input'
    config = result['args'][result['args'].index('--config')+1]
    assert config.endswith('hardware_rl31500.yaml')
    assert result['args'][result['args'].index('--motion-config')+1].endswith('/config/d2_motion_v1.yaml')
    assert '--test' in result['args'] and '--check-config' in result['args']
    process = subprocess.Popen([executable, '--robot', 'd2', '--mode', 'stand', '--simulate', '--duration-s', '5'], env=env, stdout=subprocess.PIPE, text=True)
    assert process.stdout.readline().strip() == 'ready'
    process.send_signal(signal.SIGTERM); assert process.wait(timeout=3) == 23
    for mode in ['stand', 'rl']:
        result = subprocess.run([executable, '--robot', 'd2', '--mode', mode, '--simulate', '--simulate-rt', '--check-config'], env=env, input='', capture_output=True, text=True, timeout=3)
        assert result.returncode == 0, result
        forwarded = json.loads(result.stdout)['args']
        assert '--simulate' in forwarded and '--simulate-rt' in forwarded
        config = forwarded[forwarded.index('--config')+1]
        assert config.endswith('simulation.yaml'), config
        assert forwarded[forwarded.index('--motion-config')+1].endswith('/config/d2_motion_v1.yaml')
        for override in ['d2_mujoco.yaml', 'custom motion.yaml']:
            result = subprocess.run([executable, '--robot', 'd2', '--mode', mode,
                                     '--motion-config', override, '--check-config'],
                                    env=env, input='', capture_output=True, text=True, timeout=3)
            assert result.returncode == 0, result
            forwarded = json.loads(result.stdout)['args']
            assert forwarded.count('--motion-config') == 1
            assert forwarded[forwarded.index('--motion-config')+1] == override
    for arguments in [[], ['--robot', 'd2w', '--mode', 'rl'], ['--robot', 'unknown', '--mode', 'rl'], ['--robot', 'd2'], ['--robot', 'd2', '--mode', 'rl', '--test', '--simulate'], ['--robot', 'd2', '--mode', 'stand', '--simulate-rt'], ['--robot', 'd2', '--mode', 'rl', '--simulate-rt']]:
        result = subprocess.run([executable, *arguments], env=env, capture_output=True, text=True, timeout=3)
        assert result.returncode == (0 if not arguments else 2), result
    print('PASS: same PID, stdin, SIGTERM/exit code, default config and unsupported robot rejection')
