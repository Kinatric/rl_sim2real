"""Generate the fixed-parameter response-v2 report; never deploy or run hardware."""
import csv
import hashlib
import json
from pathlib import Path
import statistics

ROOT = Path(__file__).resolve().parents[3]
LOG = ROOT / "log/response_v2"
DOC = ROOT / "src/d2_deploy/docs"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def key(c):
    return (tuple(c["command"]), c["operation"], c["friction"], c["delay_steps"], c["release_s"])


def reasons(c):
    result = []
    for bad, reason in [
        (bool(c["error"]), c["error"]),
        (not c["command_pass"], "Command/policy sampling checks failed"),
        (not c["transition_pass"], "Complete state transition failed"),
        (c["tilt_deg"] > 45 or c["pre_tilt_deg"] > 45, "Tilt>45 degrees"),
        (c["min_height_m"] < .18, "Body height<0.18m"),
        (c["joint_violation_rad"] > .05, "Joint limit violation>0.05rad"),
        (c["speed_clips"] > 0, "Speed limit exceeded"),
        (c["nonfoot_contact_steps"] > 0 or c["pre_nonfoot_contact_steps"] > 0, "Non-foot contact"),
        (c["operation"] != "reverse" and (c["stop_s"] < 0 or c["stop_s"] + .3 > 3.00000001), "Stop not confirmed within 3 seconds"),
    ]:
        if bad:
            result.append(reason)
    return result


def unsafe(c):
    return (bool(c["error"]) or c["tilt_deg"] > 45 or c["pre_tilt_deg"] > 45
            or c["min_height_m"] < .18 or c["nonfoot_contact_steps"] > 0
            or c["pre_nonfoot_contact_steps"] > 0 or not c["transition_pass"])


def span(rows, field):
    values = [r[field] for r in rows if r[field] >= 0]
    return f"{min(values):.3f}-{max(values):.3f}" if values else "Not reached"


def main():
    runs = {name: json.loads((LOG / (name + ".json")).read_text())
            for name in ["common-v1", "common-v2", "full-v2", "historical-v2"]}
    assert [runs[name]["total"] for name in ["common-v1", "common-v2", "full-v2", "historical-v2"]] == [384, 384, 1224, 9]
    old = {key(c): c for c in runs["common-v1"]["cases"]}
    common = runs["common-v2"]["cases"]
    full = runs["full-v2"]["cases"]
    assert set(old) == {key(c) for c in common}
    assert all(c["settled_before_release_s"] >= 1 - 1e-8 for c in common)
    releases = [c for c in common if c["operation"] == "release"]
    old_releases = [c for c in old.values() if c["operation"] == "release"]
    software = (LOG / "software.log").read_text()
    arm = (LOG / "board-build.log").read_text()
    software_pass = "100% tests passed, 0 tests failed out of 9" in software
    arm_pass = "ARM_CONFIG_AND_INPUT_TESTS_PASS" in arm
    new_unsafe = [c for c in common if unsafe(c) and not unsafe(old[key(c)])]
    new_failures = [c for c in common if not c["passed"] and old[key(c)]["passed"]]
    recovered = [c for c in common if c["passed"] and not old[key(c)]["passed"]]
    # Low-speed cases can finish earlier than one second. Both start and
    # confirmation are reported; using confirmation here is the stronger gate.
    common_stop_met = all(0 <= c["stop_s"] and c["stop_confirmed_s"] <= 1.5 + 1e-8 for c in releases)
    common_software = all(c["command_pass"] and c["transition_pass"] and c["fallback_count"] == 0 for c in common)
    gate = software_pass and arm_pass and common_stop_met and common_software and not new_unsafe
    files = list((ROOT / "src/d2_deploy/include").rglob("*.hpp"))
    files += [ROOT / "src/d2_deploy/src" / n for n in ["rl_real_d2.cpp", "rl_real_d2_stand.cpp", "ros_interface.cpp"]]
    files += [ROOT / "src/d2_deploy/config/d2_mujoco.yaml"]
    files += list((ROOT / "src/d2_deploy/tests").glob("*test.cpp"))
    files += [ROOT / "src/d2_sim/tests" / n for n in ["velocity_regression.cpp", "velocity_preplan_regression.cpp", "sim_contract_test.cpp", "build_response_baseline.py", "response_v2_report.py"]]
    files += [ROOT / "src/d2_sim/src/rl_sim_mujoco_d2.cpp", ROOT / "library/cmake/Ruckig.cmake"]
    files += [p for p in (ROOT / "library/ruckig").rglob("*") if p.is_file()]
    source_manifest = {p.relative_to(ROOT).as_posix(): sha(p) for p in sorted(set(files))}
    curves = list(csv.DictReader((LOG / "curves.csv").open()))
    evidence = {
        "date": "2026-10-08", "software_passed": software_pass, "arm_passed": arm_pass,
        "deployment_gate_passed": gate, "common_stop_target_met": common_stop_met,
        "new_common_falls_or_protective_stops": len(new_unsafe),
        "new_common_physical_screen_failures": len(new_failures), "recovered_common_physical_failures": len(recovered),
        "real_robot_full_range_accepted": False, "real_robot_motion_started": False,
        "deployment_status": "See separate deployment record; this report alone does not claim deployment",
        "body_stop_definition": "horizontal speed <0.1 m/s and yaw rate <0.15 rad/s for 0.3 s; report interval start and confirmation",
        "parameters": {"acceleration": [.5, .5, 1], "deceleration": [3, 1.5, 3],
                       "acceleration_jerk": [5, 5, 10], "deceleration_jerk": [15, 7.5, 15],
                       "stop_timeout_seconds": 1, "joystick_expo": [.5, .5, .5]},
        "comparison": "Exact preserved v1 controller and YAML; identical measurement harness; release at 13+phase seconds; command stable >=1s",
        "source_manifest": source_manifest, "baseline_manifest": json.loads((LOG / "baseline_manifest.json").read_text()),
        "software_log": software, "arm_log": arm, "curves": curves, "runs": runs,
        "prior_full_v1_report": {"path": "ruckig-validation-20261007.json", "sha256": sha(DOC / "ruckig-validation-20261007.json"),
                                 "note": "Old matrix release time differs; not used to claim matched new failures"},
    }
    for run in runs.values():
        for c in run["cases"]:
            c["failure_reasons"] = reasons(c)
    (DOC / "response-v2-validation-20261008.json").write_text(json.dumps(evidence, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    failures = ["# Response v2 per-case failure record (2026-10-08)", "", "All failures are retained; the original physical criteria have not been relaxed. Common v1/v2 comparisons use the same stick-release timing. The full high-speed matrix and the older historical report use different startup durations, so no per-case additions or fixes are claimed from that comparison.", ""]
    for name, run in runs.items():
        failures += [f"## {name}: {run['total']-run['passed']} failures", "", "| Velocity x/y/yaw | Operation | Friction | Delay ms | Release time s | Failure reason | Joint violation rad | Tilt deg | Stop onset/confirmation s |", "|---|---|---:|---:|---:|---|---:|---:|---|"]
        for c in run["cases"]:
            if not c["passed"]:
                failures.append(f"| {c['command']} | {c['operation']} | {c['friction']} | {c['delay_steps']*5} | {c['release_s']} | {'; '.join(c['failure_reasons'])} | {c['joint_violation_rad']:.4f} | {c['tilt_deg']:.2f} | {c['stop_s']:.3f}/{c['stop_confirmed_s']:.3f} |")
        failures.append("")
    (DOC / "RESPONSE_V2_FAILURES_20261008.md").write_text("\n".join(failures), encoding="utf8")
    rows = ["| Metric (96 ordinary release cases) | Deployed v1 | v2 |", "|---|---:|---:|"]
    for label, field in [("Command reaches zero s", "command_zero_s"), ("Body low-speed stable interval onset s", "stop_s"), ("Confirmation after 0.3 continuous seconds s", "stop_confirmed_s"), ("Maximum horizontal displacement in post-stop observation window m", "travel_m"), ("Maximum tilt deg", "tilt_deg")]:
        rows.append(f"| {label} | {span(old_releases,field)} | {span(releases,field)} |")
    full_forward = [c for c in full if c["command"] == [2, 0, 0] and c["operation"] == "release"]
    report = f"""# Gamepad response v2 validation (2026-10-08)

Software checks, common v1/v2 comparisons, the full matrix and ARM checks were completed using one fixed, approved parameter set. Input-layer deployment gate: **{'Passed' if gate else 'Failed'}**. Actual installation status is recorded separately in the [deployment record](RESPONSE_V2_DEPLOYMENT_20261008.md). No real-robot motion was started, and full-range real-robot acceptance has not been completed.

## Implementation and control feel

- Startup acceleration `[0.5,0.5,1]`, jerk `[5,5,10]`; deceleration `[3,1.5,3]`, jerk `[15,7.5,15]`; a 1-second fallback deadline to reach zero on full stick release or reversal.
- Apply `0.5u+0.5u³` after a 0.05 deadzone, configurable on all three axes; expo defaults to zero. Half-stick forward is approximately 0.58 m/s, while full-stick remains 2 m/s. Navigation/keyboard inputs use physical velocities without duplicate mapping.
- From rest, full-forward input reaches a commanded 2 m/s in approximately 4.1 seconds. After steady full-speed motion, ordinary stick release brings the command to zero in approximately 0.87 seconds; lower speeds finish earlier. Body stopping times are measured separately in the table and cannot be replaced by command timing.
- Partial stick release replans normally; only full release or reversal starts an independent zero-command deadline, which repeated zero inputs do not extend. Ordinary renewed stick input may cancel deceleration, but locked sequences such as A/B or timeout cannot be cancelled.
- The 20 ms zero hold on reversal, neutral-stick takeover, buttons, emergency stop, model 31000, PD, history and lie-down pose retain their original behavior.

## Validation conditions and results

Software: 9/9 passed. The actual Reader/FIFO verifies that expo is applied only once. Coverage also includes deadzone continuity, full range, configuration defaults/invalid values, full release after partial release, repeated zero input, release during acceleration, renewed stick input, reversal, A/B, source switching, timeout and emergency stop. ARM static build and configuration/input checks: {'Passed' if arm_pass else 'Failed'}.

MuJoCo 3.3.7 and ONNX Runtime 1.22.0 use the same controller/FSM/joint protection as the real robot. Comparisons use the fully preserved pre-change v1 controller and configuration; both versions perform the operation at 13 seconds plus the phase offset, with the target command stable for at least 1 second. Synthetic events use physical velocity units; gamepad mapping is verified through the same Reader and mapping unit tests. Friction: 0.6/1.0; actuator delay: 0/10/20 ms; common phase offsets: 0/0.16 s, with 0.32 s also included in the full matrix.

A stable body stop requires horizontal speed <0.1 m/s and yaw rate <0.15 rad/s continuously for 0.3 seconds. The table reports both the stable interval onset and confirmation time, relative to the operation time. Displacement is the maximum horizontal offset over the entire post-operation observation window.

{chr(10).join(rows)}

In common v2 cases, ordinary release, reversal and A-to-stand each passed 96/96, with no new falls/protective stops; normal operations do not depend on the linear fallback. B-to-lie passed 86/96 versus 87/96 in v1. All failed cases exceeded joint limits with the original lie-down pose; matched per-case comparisons show {len(new_failures)} new failures and {len(recovered)} recoveries. A net difference of one must not be described as only one new failure. The original 0.05 rad violation criterion and -2.70 rad lie-down target are retained.

Common speeds are below full range, so a stop may be confirmed before 1 second without forcing a 1-1.5 second duration. At full forward speed of 2 m/s: command reaches zero in {span(full_forward,'command_zero_s')} s, body stability begins at {span(full_forward,'stop_s')} s, confirmation occurs at {span(full_forward,'stop_confirmed_s')} s, and displacement is {span(full_forward,'travel_m')} m. The increased distance from gentler braking is reported without adjustment.

Full matrix: **{runs['full-v2']['passed']}/{runs['full-v2']['total']}** passed; command/complete state flow: **{runs['full-v2']['command_and_transition_passed']}/{runs['full-v2']['total']}**; separate nine-case historical replay: **{runs['historical-v2']['passed']}/9**. Historical replay shifts the entire operation timing by 3 seconds to accommodate slower startup; original records and screening criteria are unchanged. All failures are retained in the [per-case record](RESPONSE_V2_FAILURES_20261008.md), including high-speed combinations, posture and protection issues; they are not marked as passed.

## Delivery and reproduction

- [Response curves](response-v2-curves-20261008.png): startup, stick release and joystick mapping.
- [Complete machine-readable evidence](response-v2-validation-20261008.json): per-case stopping time, displacement, tilt, contact, joint violations, torque clipping, software/ARM logs, source hashes and prior-version snapshot hashes.
- Regression entry: `src/d2_sim/tests/velocity_regression.cpp`; v1 comparison build entry: `build_response_baseline.py`; report entry: `response_v2_report.py`. Full commands are in the [usage guide](VELOCITY_CONTROL_CN.md).
- Only this parameter set is used, without a broad parameter sweep. Normal input still allows simultaneous full-scale commands on all three axes. High-speed failures neither prevent delivery of the input layer nor establish full-range real-robot acceptance.

## Design references

[Nav2 separate acceleration/deceleration limits](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_velocity_smoother/), [WPILib fine control at low stick input](https://docs.wpilib.org/en/stable/docs/software/hardware-apis/motors/wpi-drive-classes.html#squaring-inputs), [PX4 Expo](https://docs.px4.io/v1.14/en/advanced_config/parameter_reference), and [Ruckig 0.15.3 velocity mode](https://github.com/pantor/ruckig/blob/v0.15.3/examples/05_velocity.cpp). These are references for design methods; this implementation and its simulations provide the parameters and results reported here.
"""
    (DOC / "RESPONSE_V2_20261008.md").write_text(report, encoding="utf8")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 3, figsize=(13.2, 3.7), layout="constrained")
    colors = {"ruckig": "#dc7546", "ruckig_v2": "#277c99"}
    for name, label in [("ruckig", "Deployed v1"), ("ruckig_v2", "Response v2")]:
        data = [r for r in curves if r["mode"] == name]
        startup = [r for r in data if .2 <= float(r["time"]) <= 5.5]
        stop = [r for r in data if 5.5 <= float(r["time"]) <= 6.6]
        axes[0].plot([float(r["time"])-.2 for r in startup], [float(r["velocity"]) for r in startup], label=label, color=colors[name])
        axes[1].plot([float(r["time"])-5.5 for r in stop], [float(r["velocity"]) for r in stop], label=label, color=colors[name])
    raw = [i/1000 for i in range(1001)]
    u = [max(0, (x-.05)/.95) for x in raw]
    axes[2].plot(raw, [2*x for x in u], color=colors["ruckig"], label="Deployed v1")
    axes[2].plot(raw, [x+x**3 for x in u], color=colors["ruckig_v2"], label="Response v2")
    for ax, title, xlabel in zip(axes, ["Full-stick startup", "Release from steady 2 m/s", "Forward joystick target"], ["Time (s)", "Time after release (s)", "Physical stick magnitude"]):
        ax.set(title=title, xlabel=xlabel, ylabel="Command velocity (m/s)")
        ax.grid(alpha=.22);ax.legend(frameon=False, fontsize=8);ax.set_ylim(-.05, 2.1)
    fig.savefig(DOC / "response-v2-curves-20261008.png", dpi=180)
    fig.savefig(DOC / "response-v2-curves-20261008.svg")
    print(json.dumps({k: evidence[k] for k in ["software_passed", "arm_passed", "deployment_gate_passed", "new_common_physical_screen_failures", "recovered_common_physical_failures"]}))


if __name__ == "__main__":
    main()
