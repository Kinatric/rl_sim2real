"""Compile the current regression harness against a preserved previous controller.

Run in WSL/Linux after copying the previous src/d2_deploy/include and
src/d2_sim/src into SNAPSHOT, before editing those sources. This retains the
old implementation while applying identical timing and measurement to both.
"""
import argparse
from pathlib import Path
import shlex
import subprocess

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("snapshot", type=Path)
p.add_argument("--build", type=Path, default=Path("build_sim"))
args = p.parse_args()
root = Path(__file__).resolve().parents[3]
snapshot = args.snapshot.resolve()
build = args.build.resolve()
flags = {}
for line in (build / "CMakeFiles/velocity_regression.dir/flags.make").read_text().splitlines():
    if " = " in line:
        key, value = line.split(" = ", 1)
        flags[key] = shlex.split(value)
obj = snapshot / "regression.o"
engine = snapshot / "src/d2_sim/src/rl_sim_mujoco_d2.cpp"
command = ["/usr/bin/c++"] + flags["CXX_DEFINES"] + [
    '-DD2_REGRESSION_ENGINE="' + str(engine) + '"',
    "-I" + str(snapshot / "src/d2_deploy/include"),
    "-I" + str(snapshot / "src/d2_sim/include"),
] + flags["CXX_INCLUDES"] + flags["CXX_FLAGS"] + [
    "-c", str(root / "src/d2_sim/tests/velocity_regression.cpp"), "-o", str(obj)]
subprocess.run(command, check=True)
link = shlex.split((build / "CMakeFiles/velocity_regression.dir/link.txt").read_text())
replacements = {
    "CMakeFiles/velocity_regression.dir/tests/velocity_regression.cpp.o": str(obj),
    "velocity_regression": str(snapshot / "velocity_regression"),
}
subprocess.run([replacements.get(arg, arg) for arg in link], cwd=build, check=True)
print("Preserved controller compiled:", snapshot / "velocity_regression")
