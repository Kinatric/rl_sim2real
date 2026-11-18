# Pinned Onboard Dependency Packages

This directory is committed to Git and pushed to the LAN repository so that ARM64 onboard systems can prepare runtime libraries offline after cloning. Extracted files remain in `library/inference_runtime/`, which is excluded by `.gitignore`.

## ONNX Runtime 1.22.0 / Linux AArch64

- Source: [Microsoft ONNX Runtime v1.22.0](https://github.com/microsoft/onnxruntime/releases/tag/v1.22.0).
- `onnxruntime-linux-aarch64-1.22.0.tar.gz`: a deterministic repackaging of the project's existing, deployment-validated ARM64 runtime. It preserves headers, shared libraries, relative symbolic links, licenses, and third-party notices. This is not the original upstream archive; use the archive SHA256 in this directory's manifest.
- `onnxruntime-linux-aarch64-1.22.0.json`: archive SHA256, SHA256 for all regular files, relative symbolic links, version, and upstream commit information.
- Preparation: run `python3 -B scripts/prepare_d2_deps.py` from the project root. The build script also runs it automatically.
- Read-only verification: `python3 -B scripts/prepare_d2_deps.py --check`.

Preparation does not access the network, modify system libraries, load or execute ARM64 shared libraries, or open CAN/IMU devices. Existing libraries are reused when they match the manifest. If replacement is needed, the temporary directory is verified first, and the original directory is retained for recovery.

To update the version, add a new pinned package and its manifest, update the version and library names in the preparation script, and repeat dependency and inference validation. Do not place `build/`, `install/`, `log/`, or simulation download caches in this directory.

## Kinatric licensing

Kinatric-owned software contributions are GPL-3.0-or-later; Kinatric-owned hardware designs are CERN-OHL-W-2.0. Original third-party terms remain applicable. See [repository coverage](../../LICENSING.md), [full license texts](../../LICENSES/) and [third-party notices](../../THIRD_PARTY_NOTICES.md).
