# Third-party notices

The Kinatric grants in [LICENSING.md](LICENSING.md) do not replace third-party terms. Preserve existing notices and include the applicable license texts with redistributed components.

- `LICENSES/rl_sim2real-upstream-Apache-2.0.txt` preserves the previous root license, including copyright 2024-2025 Ziqi Fan, verbatim. Existing Apache-2.0 headers remain intact.
- `library/ruckig/LICENSE`: MIT, Lars Berscheid; preserve the vendored source and notices.
- `src/d2_sim/third_party/lodepng/LICENSE`: Lode Vandevenne license; preserve verbatim.
- `library/packages/onnxruntime-linux-aarch64-1.22.0.json` records the runtime archive and included license/notices. Preserve those notices with its binaries.
- ROS, MuJoCo and other downloaded/system dependencies retain their own terms.
- `src/d2_sim/models/PROVENANCE.json` records the historical locations and hashes of robot geometry. Kinatric confirms ownership of the D2/D2W robot designs and models; its published design files are CERN-OHL-W-2.0. Movement from an earlier Kinatric repository does not imply third-party ownership. Preserve genuine third-party notices.
- Kinatric confirms that it trained and owns the active ONNX policy identified by SHA256 in `policy/d2_active/README.md`; it is GPL-3.0-or-later. Publish the matching editable checkpoint and applicable training/export code and configuration with the policy release. The exact training iteration is not established by the current records; do not infer it from older model metadata.

This inventory describes the source snapshot, not a certification of every dependency or archive. Review the exact contents of each release, including embedded notices in vendor binaries.

Kinatric confirms ownership of the protocol-based `robstride_can` and `yde_bms` drivers. The Atom driver references [XRobot Atom SDK](https://github.com/xrobot-org/atom-sdk/tree/3947db65e1e00c85283c780c74f01425143bb9e2) for its protocol. Existing Atom Apache-2.0 notices are retained; Kinatric-owned additions remain GPL-3.0-or-later.

## Technical reference attribution

- `src/d2_deploy/docs/ADAPTIVE_LIE_20261010.md` references [Official Unitree Deployment](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/deploy_real/deploy_real.py); retain this upstream attribution.
- `src/d2_deploy/docs/README.md` references [Unitree Real-Robot Deployment Guide](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/deploy_real/README.md); retain this upstream attribution.
- `src/d2_sim/README.md` references [Official Unitree Terrain Tool](https://github.com/unitreerobotics/unitree_mujoco/tree/main/terrain_tool); retain this upstream attribution.
- `src/d2_sim/TERRAIN_DRIFT.md` references [Official Unitree MuJoCo terrain_tool](https://github.com/unitreerobotics/unitree_mujoco/tree/main/terrain_tool); retain this upstream attribution.
