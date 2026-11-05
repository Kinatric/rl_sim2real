#!/usr/bin/env bash
# Software validation only. Physical checks have separate explicit scripts.
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source "$root/scripts/env_d2.sh"
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
mkdir -p "$root/log/reports"
exec > >(tee "$root/log/reports/verify-d2-$(date -u +%Y%m%dT%H%M%SZ).log") 2>&1
cd "$root"
python3 -B -m unittest discover -s scripts -p 'test_*.py' -v
ros2 pkg executables rl_sar
ros2 pkg executables d2_deploy
ros2 pkg executables yde_bms
for program in install/lib/rl_sar/rl_real_bridge install/lib/d2_deploy/rl_real_d2 install/lib/d2_deploy/rl_real_d2_stand; do
  file "$program"
  dependencies=$(ldd "$program")
  printf '%s\n' "$dependencies"
  [[ "$dependencies" != *'not found'* ]]
done
[[ $(ldd install/lib/d2_deploy/rl_real_d2_stand) != *onnxruntime* ]]
colcon --log-base log test --base-paths src/robot_core src/robstride_can src/atom_imu src/yde_bms src/d2_deploy src/rl_sar \
  --build-base build --install-base install --merge-install --executor sequential --return-code-on-test-failure --event-handlers console_direct+ \
  --ctest-args --output-on-failure
colcon --log-base log test-result --test-result-base build --verbose
taskset -c 5 install/lib/d2_deploy/d2_legacy_policy_regression "$root/install/share/d2_deploy/policy/d2_active" "$root/install/share/d2_deploy/tests/fixtures/active_legacy.f32" | tee "$root/log/reports/active-policy-regression.log"
python3 - "$root/log/reports" <<'PY'
import json, pathlib, sys
reports = pathlib.Path(sys.argv[1])
for line in reversed((reports / 'active-policy-regression.log').read_text().splitlines()):
    try:
        result = json.loads(line)
    except json.JSONDecodeError:
        continue
    (reports / 'active-policy-regression.json').write_text(json.dumps(result, indent=2) + '\n')
    break
else:
    raise RuntimeError('Missing active policy regression result JSON')
PY
python3 "$root/scripts/software_acceptance.py" "$root"
sha256sum /usr/lib/librknnrt.so
ip -brief link show type can
free -h
