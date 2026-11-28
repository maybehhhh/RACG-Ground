# Changelog

## 0.1.0 — 2026-11-27

- Added a C++17 library with instance-owned temporal state and explicit sequence reset.
- Packaged the radial baseline and optional local-plane refinement with tested default parameters.
- Added CMake build/install support, a single-scan CLI, and SemanticKITTI/nuScenes evaluation tools.
- Added data-independent API checks and bounded comparisons against the frozen development prototype.
- Included English/Chinese documentation, MIT license, citation metadata, and sanitized reference measurements.
- Added representative SemanticKITTI/nuScenes visualization galleries, nuScenes demo preview/video, a 32-second SemanticKITTI/KITTI GIF excerpt (source interval 00:19–00:51), and a separate media/dataset attribution notice.

Reference measurements describe the earlier frozen prototype; this release is not claimed to reproduce every equation or benchmark number in the paper. See `docs/release_validation.json` for the checks actually performed on the refactored library.
