#!/usr/bin/env bash
set -euo pipefail
[[ $(id -u) == 0 ]] || { echo 'Use sudo bash scripts/build_with_swap_d2.sh'; exit 2; }
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
[[ $(realpath "$root") == /home/navbot/project/rl_sim2real ]] || exit 2
exec 9>/run/lock/rl-sar-lite-build.lock
flock -n 9 || { echo 'Another build is active.'; exit 2; }
swapfile=/var/tmp/rl-sar-lite-d2-build.swap
[[ ! -e "$swapfile" ]] || { echo "Inspect existing $swapfile before rebuilding."; exit 2; }
build_pid=
cleanup() {
  local code=$?
  trap - EXIT INT TERM
  if [[ -n "$build_pid" ]] && kill -0 "$build_pid" 2>/dev/null; then
    kill -TERM -- "-$build_pid" 2>/dev/null || true
    wait "$build_pid" || true
  fi
  if awk -v name="$swapfile" 'NR>1 && $1==name {found=1} END {exit !found}' /proc/swaps; then
    swapoff "$swapfile" || { echo "Swap retained for recovery: $swapfile"; exit 30; }
  fi
  rm -f -- "$swapfile"
  exit "$code"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
umask 077
fallocate -l 4G "$swapfile"
chmod 600 "$swapfile"
mkswap "$swapfile"
swapon "$swapfile"
setsid runuser -u navbot -- bash "$root/scripts/build_d2.sh" &
build_pid=$!
wait "$build_pid"
build_pid=
