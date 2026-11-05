# Source from bash; this file does not open hardware or change CAN links.
_d2_load_environment() {
  local _d2_root _d2_nounset=0 _d2_status=0
  _d2_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
  [[ $- != *u* ]] || { _d2_nounset=1; set +u; }
  source /opt/ros/jazzy/setup.bash || _d2_status=$?
  if [[ $_d2_status == 0 ]]; then source "$_d2_root/install/setup.bash" || _d2_status=$?; fi
  if [[ $_d2_status == 0 ]]; then
    export RL_SAR_ROOT="$_d2_root"
    export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
    export LD_LIBRARY_PATH="$_d2_root/library/inference_runtime/onnxruntime/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  fi
  [[ $_d2_nounset == 0 ]] || set -u
  return "$_d2_status"
}
_d2_load_environment
unset -f _d2_load_environment
