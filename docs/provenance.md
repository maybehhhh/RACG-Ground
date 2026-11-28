# Provenance and release boundaries

RACG-Ground v0.1.0 was prepared from the author's standalone C++ ground segmentation prototype and the engineering refinement evaluated during development.

- The baseline follows adaptive polar-cell construction, confidence gating, robust radial height estimation, and point classification.
- The enhanced path adds a current-frame local Cartesian low-envelope plane model for conservative filtering and limited recovery.
- The library refactor makes temporal state instance-owned and provides explicit reset behavior. It is distinct from the standalone prototype used for the reference measurements.
- No semantic labels are part of the inference API. Dataset annotations are handled only by evaluation code after segmentation.

The repository does not claim bit-for-bit equivalence to an unpublished original author implementation, an exact equation-by-equation paper reproduction, or reproduction of the paper's published benchmark results. When citing the reported development measurements, identify them as the enhanced prototype's complete-stream tests and retain the conditions in [evaluation.md](evaluation.md).

## Refactored release validation

The v0.1.0 native build passed its data-independent API/state checks. Regression comparisons matched the frozen prototype's per-frame prediction hashes on 176 SemanticKITTI frames and 384 continuous scans from one nuScenes scene. The radial-only baseline also matched 704 confusion rows over 176 frames and four shared protocols. The [release validation record](release_validation.json) provides the bounded check results.

These checks do not extend the historical complete-stream timings to the new API. They establish agreement on the tested inputs and state schedules, rather than exhaustively proving all possible inputs or compiler configurations equivalent.

The paper's preferred citation is:

> Yuqi Shi, Weiwei Lyu, Shuanggen Jin, Haocai Huang, Zhenyu Li, and Jinling Wang. “RACG-Ground: Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation.” IEEE Robotics and Automation Letters, 11(10), 11134–11141, 2026. DOI: [10.1109/LRA.2026.3723329](https://doi.org/10.1109/LRA.2026.3723329).

This source package contains no publication PDF, dataset payloads, local research logs, absolute machine paths, pretrained models, compiled binaries, or access credentials. Only public aggregate numerical measurements are included. Third-party software and dataset terms remain separate from the project's [MIT license](../LICENSE).
