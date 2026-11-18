# Current Active D2 Policy

Verified on 2026-11-05. The current onboard `policy.onnx` is a standalone file with SHA256:

```text
a749be09cec7a10d73ae33d43076fe28ceccee38f102236317bde2085f07dc45
```

The active file in the source tree is byte-identical to `install/share/d2_deploy/policy/d2_active/policy.onnx`. Both the source and installed copies of `d2_motion_v1.yaml` verify the policy against this hash. The interface contract is float32[1,450] → float32[1,12], where 450 = 45 observation terms × 10 history steps.

This repository ships only the current active policy. Historical 31500 and native_v4 model bundles and their dedicated tests have been removed and can be found in Git history. The current model's training iteration still requires confirmation from provenance evidence and must not be inferred from old directory names.

The current model uses a 1200-frame regression baseline to validate inputs, actions, and target positions. The old model's 160 reference cases are not used for current acceptance testing. Shared simulation motor parameters are in `src/d2_sim/config/motor.yaml`, and the structural reference is in `src/d2_sim/tests/fixtures/training_d2.xml` (both paths are relative to the repository root).

Exit control before replacing the model. Select a complete policy bundle and verify the observation layout, joint order, action scale, inputs and outputs, configuration hash, and acceptance records. The configured SHA256 must match the intended model; do not simply overwrite files to suppress errors. Software validation does not automatically change the pending hardware acceptance status.

[Current Onboard Baseline](../../src/d2_deploy/docs/CURRENT_STATE.md) · [Deployment and Maintenance](../../src/d2_deploy/docs/DEPLOYMENT.md)

## Licensing

Kinatric-owned weights in `policy.onnx` are explicitly licensed under **GPL-3.0-or-later**. See [the artifact notice](policy.onnx.license), [full license](COPYING), and [repository coverage](../../LICENSING.md). Any third-party portions retain their original terms. Kinatric confirms that it trained and owns this deployed policy, identified by the SHA256 above, and that it is the latest deployed model as of this confirmation. Before publishing the release bundle, provide the matching editable checkpoint and applicable training/export configuration and scripts. The current training iteration remains unconfirmed as described above.
