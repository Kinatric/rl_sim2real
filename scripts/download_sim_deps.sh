#!/usr/bin/env bash
# Official binary releases. No global library installation or ROS dependency.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
[[ $# == 0 ]] || { echo 'Usage: download_sim_deps.sh' >&2; exit 2; }
[[ $(uname -s) == Linux ]] || { echo 'MuJoCo build supports Linux x86_64/aarch64.' >&2; exit 2; }
case "$(uname -m)" in
  x86_64|amd64)
    arch=x86_64; ort_arch=x64; elf='Advanced Micro Devices X86-64'
    mj_sha=1895a2f71e86d9a6026703ebdc1fae32af07792805ac56f9a73abceca30dbe1c
    ort_sha=8344d55f93d5bc5021ce342db50f62079daf39aaafb5d311a451846228be49b3
    ;;
  aarch64|arm64)
    arch=aarch64; ort_arch=aarch64; elf=AArch64
    mj_sha=c8de78480d62973a89fa91e64d11b4e6003be173d17a71fe16a72f1f106b0755
    ort_sha=bb76395092d150b52c7092dc6b8f2fe4d80f0f3bf0416d2f269193e347e24702
    ;;
  *) echo "Unsupported CPU architecture: $(uname -m)" >&2; exit 2 ;;
esac
for tool in curl tar sha256sum readelf flock; do
  command -v "$tool" >/dev/null || { echo "Missing $tool. Install: sudo apt install curl tar coreutils binutils util-linux" >&2; exit 2; }
done
base="$root/library/sim_deps/linux-$arch"
mkdir -p "$base/cache"
exec 9>"$base/.download.lock"
flock 9
staging=''
cleanup() { [[ -z "$staging" ]] || rm -rf -- "$staging"; }
trap cleanup EXIT
valid_tree() {
  local dir=$1 library=$2 header=$3
  [[ -f "$dir/$header" && -f "$dir/$library" && -f "$dir/.files.sha256" ]] &&
    LC_ALL=C readelf -h "$dir/$library" | grep -Fq "$elf" &&
    (cd "$dir" && sha256sum --quiet -c .files.sha256)
}
prepare() {
  local name=$1 version=$2 archive=$3 url=$4 sha=$5 library=$6 header=$7
  local dest="$base/$name-$version" cached="$base/cache/$archive"
  if [[ -f "$dest/.archive.sha256" && $(cat "$dest/.archive.sha256") == "$sha" ]] && valid_tree "$dest" "$library" "$header"; then
    echo "[deps] Reuse $dest"; return
  fi
  if [[ ! -f "$cached" ]] || ! printf '%s  %s\n' "$sha" "$cached" | sha256sum --status -c -; then
    echo "[deps] Download $archive"
    curl --fail --location --retry 3 --connect-timeout 20 --max-time 900 --silent --show-error "$url" -o "$cached.part"
    printf '%s  %s\n' "$sha" "$cached.part" | sha256sum -c -
    mv -- "$cached.part" "$cached"
  fi
  staging=$(mktemp -d "$base/.install-$name.XXXXXX")
  tar -xzf "$cached" --strip-components=1 -C "$staging"
  [[ -f "$staging/$header" && -f "$staging/$library" ]] || { echo "Incomplete archive: $archive" >&2; exit 1; }
  LC_ALL=C readelf -h "$staging/$library" | grep -Fq "$elf" || { echo "Wrong ELF architecture: $archive" >&2; exit 1; }
  if [[ $name == mujoco ]]; then
    grep -Eq '^#define mjVERSION_HEADER +337([[:space:]]|$)' "$staging/include/mujoco/mujoco.h" &&
      [[ -f "$staging/simulate/simulate.cc" ]] || { echo 'MuJoCo version/UI source mismatch' >&2; exit 1; }
  else
    [[ $(cat "$staging/VERSION_NUMBER") == "$version" ]] || { echo 'ONNX Runtime version mismatch' >&2; exit 1; }
  fi
  (cd "$staging" && find include lib -type f -print0 | sort -z | xargs -0 sha256sum > .files.sha256)
  if [[ $name == mujoco ]]; then
    (cd "$staging" && find simulate -type f -print0 | sort -z | xargs -0 sha256sum >> .files.sha256)
  fi
  printf '%s\n' "$sha" > "$staging/.archive.sha256"
  valid_tree "$staging" "$library" "$header"
  # Keep the previous tree until the fully verified replacement is ready.
  local previous=''
  if [[ -e "$dest" ]]; then previous=$(mktemp -d "$base/.previous-$name.XXXXXX"); rmdir "$previous"; mv -- "$dest" "$previous"; fi
  if ! mv -- "$staging" "$dest"; then
    [[ -z "$previous" ]] || mv -- "$previous" "$dest"
    exit 1
  fi
  staging=''
  [[ -z "$previous" ]] || rm -rf -- "$previous"
  echo "[deps] Installed $dest"
}
prepare mujoco 3.3.7 "mujoco-3.3.7-linux-$arch.tar.gz" \
  "https://github.com/google-deepmind/mujoco/releases/download/3.3.7/mujoco-3.3.7-linux-$arch.tar.gz" \
  "$mj_sha" lib/libmujoco.so.3.3.7 include/mujoco/mujoco.h
prepare onnxruntime 1.22.0 "onnxruntime-linux-$ort_arch-1.22.0.tgz" \
  "https://github.com/microsoft/onnxruntime/releases/download/v1.22.0/onnxruntime-linux-$ort_arch-1.22.0.tgz" \
  "$ort_sha" lib/libonnxruntime.so.1.22.0 include/onnxruntime_cxx_api.h
