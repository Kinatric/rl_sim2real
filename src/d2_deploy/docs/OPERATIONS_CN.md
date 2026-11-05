# D2 Field Operations: From Power-On to Exit

[Documentation Index](README.md) · [Controller Buttons](GAMEPAD_CN.md) · [Log Troubleshooting](TROUBLESHOOTING_CN.md)

Applies to deployed board 138. Initial installation, parameter changes, and motor calibration belong to maintenance procedures; daily startup requires neither rebuilding nor repeating zero-position / CAN ID setup.

## 1. Before Power-On and Log Preparation

Ensure the body is properly supported, surrounding space permits standing and lying down, and power, all four CAN buses, and the selected controller are correctly connected. Power down for wiring changes as required by the equipment. Ensure no other control session or motor tool owns CAN.

Log in to `navbot@192.168.0.138` and open a dedicated log-viewing terminal. The following checks do not start control or change interfaces:

```bash
cd /home/navbot/project/rl_sim2real
systemctl status d2-select-launcher.service d2-can.service d2-battery.service --no-pager
ip -details -statistics link show type can
journalctl -u d2-select-launcher.service -f
```

Expect can0–can3 to be UP, classic CAN, 1 Mbps, neither LISTEN-ONLY nor LOOPBACK, and without BUS-OFF. `active (exited)` is normal for the one-shot initialization service `d2-can.service`. An UP interface does not mean all twelve motors are online; startup checks are still required.

At boot, the launcher only listens for controller input; it does not automatically enable motors. Neither `active` nor `Gamepad input initialized` means the robot is ready to stand.

## 2. Confirm the Controller for This Session

The current service uses `auto`: Xbox/TGZ has priority, with LiteRadio 4 as fallback. Use `Auto input selection` and `Auto control owner fixed for this run` logs as the authority. Each session retains the same controller until cleanup completes.

If an Xbox wireless controller is off but its USB receiver still appears available, it may retain priority. Do not infer a switch from the controller's appearance alone. See [Automatic Selection](GAMEPAD_CN.md#auto).

## 3. Start, Stand Up, and Enter RL

The following buttons start real hardware control. Startup checks may enable motors and enter Passive damping even before standing.

| Step | Xbox / TGZ | LiteRadio 4 (Mode 1) | Success Indicator |
|---|---|---|---|
| Prepare | Center sticks and D-pad; release other buttons | SA off, SD=0, damping off, SE/SF released | Device selected, no startup rejection |
| Start | Press and release Select | Let the launcher observe SA off, then switch SA on | `Control process started pid=...` |
| Wait for readiness | Keep buttons released | Keep SD=0 | `Ready for A` / `Ready for SD` |
| Stand up | Press A anew | Move SD from 0 to the stand position | FSM reaches `Stand`; stand-up completes |
| Enter RL | Center controls, then RB + D-pad Up | After Stand, center motion sticks, then press SE + SF | `Warmup` → `Blend` → `RL` |
| Move | Use the three motion axes in the button table | Left stick forward/back and left/right; right stick left/right | `req/applied` updates |

Early A presses are not queued; release and press again after Ready. LiteRadio startup does not require centered motion sticks, but entering RL does. Right-stick throttle is excluded from control and centering checks. Stand-only mode cannot enter RL.

Before enabling motors, battery protection requires two consecutive fresh valid samples with SOC ≥8%; missing or insufficient data rejects startup. See [Battery Protection](BATTERY_PROTECTION_CN.md) for runtime behavior. `req/applied` means requested velocity and policy input, not measured robot velocity.

## 4. Lie Down and Exit

For routine operation, release the sticks to zero, then press Xbox B or return LiteRadio SD to 0 to request lie-down. B/SD lie-down alone does not exit the control process.

For a full exit, press and release Xbox Select again, or switch LiteRadio SA off. This cancels startup, directly cleans up ordinary Passive state, or starts a controlled exit during motion. Wait for completion without repeatedly requesting stand-up or startup.

| Log or Field | Interpretation |
|---|---|
| `Remote requested controlled lie-down/exit` | Exit request received; not yet complete |
| `Select lie-down completed` | Controller completed the relevant lie-down branch; STOP follows. This is not independent ground-contact sensing |
| `select_exit_phase=lie_complete` / `controlled_exit_phase=lie_complete` | Lie-down branch completed; a no-motion Passive exit may report `passive_no_lie` |
| `stopped=1 parameters_restored=1` | STOP confirmation and parameter restoration succeeded |
| `Native cleanup confirmed; report=...` | Launcher successfully verified this exit result |
| `waiting for a NEW ...` | Waiting again; restarting requires a new button action |

The current report path is shown by `report=...`, usually under `~/deployment-logs/d2-select-launcher/exit-*.txt`. For anomalies or missing reports, follow [Unconfirmed Exit](TROUBLESHOOTING_CN.md#exit). Software motion completion does not replace field observation of ground contact and body support.

## 5. Faults or Damping Requests

Xbox `LB + X`, the LiteRadio damping switch, and keyboard `P` request damping, not normal lie-down. With feedback faults, healthy motors may retain damping while disconnected motors receive individual STOP requests. Damping does not guarantee posture support.

In fault damping, exit through the current launcher's Select / SA. For manually launched control, use Ctrl+C in its control terminal. **Ctrl+C in the log terminal only closes the log viewer.** Do not start another controller or reinitialize CAN until successful cleanup is confirmed.

## 6. Manual Keyboard Control

See [ROS2](ROS2_CN.md) for manual entry points and ROS parameters. Keyboard `0` stands up, `1` enters RL, `9` lies down, `P` enables damping, WASD/QE adjusts velocity, Space zeros it, and N toggles navigation. x/Esc/Ctrl+C performs exit cleanup without promising completion of a normal lie-down trajectory.
