"""Compile a source snapshot in /tmp using an existing board's dependency flags.

Does not install, start services, or open the hardware backend. Run from an
isolated uploaded source tree: python3 src/d2_deploy/tests/isolated_arm_check.py
--reference /home/navbot/project/rl_sim2real. ROS/ORT must already be installed.
"""
import argparse
import csv
import os
from pathlib import Path
import platform
import re
import shlex
import subprocess


def run(args):
    print("RUN", shlex.join(map(str, args)) if len(args)<20 else str(args[0])+" [dependency flags] "+shlex.join(map(str,args[-5:])), flush=True)
    subprocess.run(list(map(str, args)), check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", type=Path, required=True)
    args = parser.parse_args()
    source = Path(__file__).resolve().parents[3]
    if not source.is_relative_to(Path("/tmp")) or platform.machine() != "aarch64":
        raise RuntimeError("Use an isolated /tmp source tree on the ARM64 board")
    work = source / "build_arm_check"
    work.mkdir(exist_ok=True)
    base = args.reference.resolve()
    os.environ["LD_LIBRARY_PATH"] = "/opt/ros/jazzy/lib:" + str(base / "library/inference_runtime/onnxruntime/lib")
    print("ARCH", platform.machine(), flush=True)
    run(["/usr/bin/c++", "--version"])
    run(["cmake", "-S", source / "library/ruckig", "-B", work / "ruckig",
         "-DCMAKE_BUILD_TYPE=Release", "-DBUILD_SHARED_LIBS=OFF", "-DBUILD_CLOUD_CLIENT=OFF",
         "-DBUILD_TESTS=OFF", "-DBUILD_EXAMPLES=OFF", "-DBUILD_PYTHON_MODULE=OFF"])
    run(["cmake", "--build", work / "ruckig", "-j", "4"])
    static = work / "ruckig/libruckig.a"
    if not static.is_file() or list((work / "ruckig").glob("*.so*")):
        raise RuntimeError("Ruckig must be statically linked")
    flags = {}
    for line in (base / "build/d2_deploy/CMakeFiles/rl_real_d2.dir/flags.make").read_text().splitlines():
        if " = " in line:
            key, value = line.split(" = ", 1)
            flags[key] = shlex.split(value)
    includes = ["-I" + str(source / "src/d2_deploy/include"), "-I" + str(source / "library/ruckig/include")]
    common = ["/usr/bin/c++"] + flags["CXX_DEFINES"] + includes + flags["CXX_INCLUDES"] + flags["CXX_FLAGS"]
    for filename, name in [("ros_interface.cpp", "ros"), ("rl_real_d2.cpp", "rl"), ("rl_real_d2_stand.cpp", "stand")]:
        run(common + ["-c", source / "src/d2_deploy/src" / filename, "-o", work / (name + ".o")])
    run(["ar", "rcs", work / "libd2_ros.a", work / "ros.o"])
    link = shlex.split((base / "build/d2_deploy/CMakeFiles/rl_real_d2.dir/link.txt").read_text())
    link = [str(static) if arg == "ruckig/libruckig.a" else arg for arg in link]
    for name in ["rl", "stand"]:
        replacements = {"CMakeFiles/rl_real_d2.dir/src/rl_real_d2.cpp.o": work / (name + ".o"),
                        "rl_real_d2": work / name, "libd2_ros.a": work / "libd2_ros.a"}
        run([replacements.get(arg, arg) for arg in link] + [static])
    print("ARM_STATIC_LINK_PASS rl and stand", flush=True)
    motion = (source / "src/d2_deploy/config/d2_mujoco.yaml").read_text()
    for mode in ["linear", "ruckig"]:
        config = work / (mode + ".yaml")
        config.write_text(re.sub(r"(?m)^(velocity_control:\s*\n)  mode: .*", r"\g<1>  mode: " + mode, motion))
        run([work / "rl", "--test", "--check-config", "--config", base / "src/d2_deploy/config/hardware_rl31500.yaml",
             "--motion-config", config, "--mapping-config", base / "src/d2_deploy/config/d2_mapping.yaml",
             "--policy-bundle", base / "policy/d2_active"])
    for name in ["velocity_control", "ruckig_velocity", "gamepad", "navigation"]:
        binary = work / (name + "_test")
        run(["/usr/bin/c++", "-std=c++17", "-O2", "-pthread"] + includes +
            [source / "src/d2_deploy/tests" / (name + "_test.cpp"), static, "-o", binary])
        run([binary] + ([work / "response.csv"] if name == "ruckig_velocity" else []))
    with (work / "response.csv").open() as stream:
        costs = [float(row["planning_us"]) for row in csv.DictReader(stream) if row["mode"].startswith("ruckig")]
    print("ARM_CURVE_MAX_PLAN_US", max(costs), flush=True)
    print("ARM_CONFIG_AND_INPUT_TESTS_PASS; no hardware backend opened", flush=True)
    fixtures = source / "src/d2_deploy/config"
    for name, arguments in [
        ("adaptive_lie", [fixtures / "hardware_rl31500.yaml", fixtures / "d2_mujoco.yaml"]),
        ("stand", [fixtures / "stand_simulation.yaml", fixtures / "d2_mujoco.yaml", fixtures / "d2_mapping.yaml"]),
        ("rl31500", [base / "policy/d2_active", fixtures / "hardware_rl31500.yaml", fixtures / "d2_mujoco.yaml", fixtures / "d2_mapping.yaml"]),
        ("select_exit", []), ("battery_guard", []), ("terminal_output", [])]:
        obj = work / (name + "_test.o")
        binary = work / (name + "_test")
        run(common + ["-c", source / "src/d2_deploy/tests" / (name + "_test.cpp"), "-o", obj])
        replacements = {"CMakeFiles/rl_real_d2.dir/src/rl_real_d2.cpp.o": obj,
                        "rl_real_d2": binary, "libd2_ros.a": work / "libd2_ros.a"}
        run([replacements.get(arg, arg) for arg in link] + [static])
        run([binary] + arguments)
    print("ARM_LIE_AND_LEGACY_TESTS_PASS; no hardware backend opened", flush=True)


if __name__ == "__main__":
    main()
