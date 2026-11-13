# Third-party notices

The Kinatric grants in [LICENSING.md](LICENSING.md) do not replace third-party terms. Preserve existing notices and include the applicable license texts with redistributed components.

- `LICENSES/rl_sim2real-upstream-Apache-2.0.txt` preserves the previous root license, including copyright 2024-2025 Ziqi Fan, verbatim. Existing Apache-2.0 headers remain intact.
- `library/ruckig/LICENSE`: MIT, Lars Berscheid; preserve the vendored source and notices.
- `src/d2_sim/third_party/lodepng/LICENSE`: Lode Vandevenne license; preserve verbatim.
- `library/packages/onnxruntime-linux-aarch64-1.22.0.json` records the runtime archive and included license/notices. Preserve those notices with its binaries.
- ROS, MuJoCo and other downloaded/system dependencies retain their own terms.
- `src/d2_sim/models/PROVENANCE.json` identifies imported robot geometry. The exact upstream rights must be confirmed before treating any imported portions as Kinatric-owned hardware.
- The explicit GPL-3.0-or-later grant for the active ONNX policy covers Kinatric-owned rights only. Its README records a hash but leaves the training iteration unconfirmed; confirm ownership and corresponding source before release, and do not infer provenance from an older model metadata file.

This inventory describes the source snapshot, not a certification of every dependency or archive. Review the exact contents of each release, including embedded notices in vendor binaries.

Paths in the inventory above are relative to the [repository root](https://github.com/Kinatric/rl_sim2real), not this package directory.
