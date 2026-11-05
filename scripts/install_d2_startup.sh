#!/usr/bin/env bash
# Run once with sudo. Re-running updates the same files and .bashrc block.
set -euo pipefail
if [[ $EUID != 0 ]]; then
  echo 'Run: sudo bash scripts/install_d2_startup.sh' >&2
  exit 1
fi
_d2_startup_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
install -o root -g root -m 0755 "$_d2_startup_dir/d2_can_init.py" /usr/local/sbin/d2-can-init
install -o root -g root -m 0644 "$_d2_startup_dir/d2-can.service" /etc/systemd/system/d2-can.service
install -o root -g root -m 0644 "$_d2_startup_dir/d2-select-launcher.service" /etc/systemd/system/d2-select-launcher.service
systemd-analyze verify /etc/systemd/system/d2-can.service /etc/systemd/system/d2-select-launcher.service

/usr/bin/python3 - <<'PY'
from pathlib import Path
import os
import shutil
import tempfile
import time

path = Path('/home/navbot/.bashrc')
if path.is_symlink():
    raise SystemExit('Refusing to replace a symlinked .bashrc')
begin = '# >>> rl_sim2real ROS environment >>>'
end = '# <<< rl_sim2real ROS environment <<<'
block = '''# >>> rl_sim2real ROS environment >>>
if [ -r /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
fi
if [ -r /home/navbot/project/rl_sim2real/install/setup.bash ]; then
    source /home/navbot/project/rl_sim2real/install/setup.bash
fi
# <<< rl_sim2real ROS environment <<<'''
before = path.read_text()
if before.count(begin) > 1 or before.count(end) > 1 or before.count(begin) != before.count(end):
    raise SystemExit('Malformed D2 environment markers in .bashrc; existing file preserved')
if begin in before:
    start = before.index(begin)
    stop = before.index(end) + len(end)
    if stop < start:
        raise SystemExit('Malformed D2 environment block')
    after = before[:start] + block + before[stop:]
else:
    after = before.rstrip('\n') + '\n\n' + block + '\n'
if after == before:
    print('.bashrc: environment block already current')
else:
    backup = path.with_name('.bashrc.backup-d2-' + time.strftime('%Y%m%dT%H%M%S') + '-' + str(time.time_ns()))
    shutil.copy2(path, backup)
    info = path.stat()
    os.chown(backup, info.st_uid, info.st_gid)
    descriptor, temporary = tempfile.mkstemp(prefix='.bashrc.d2-', dir=path.parent)
    try:
        with os.fdopen(descriptor, 'w') as stream:
            stream.write(after)
            os.fchmod(stream.fileno(), info.st_mode & 0o777)
            os.fchown(stream.fileno(), info.st_uid, info.st_gid)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
    print('.bashrc updated; backup: ' + str(backup))
PY
bash -n /home/navbot/.bashrc
systemctl daemon-reload
systemctl enable --now d2-can.service
systemctl --no-pager --full status d2-can.service
systemctl enable --now d2-select-launcher.service
systemctl --no-pager --full status d2-select-launcher.service
