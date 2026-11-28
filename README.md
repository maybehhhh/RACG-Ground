# RACG-Ground: Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation

**v0.1.0 · C++17 · MIT (source code)**

Geometry-based LiDAR ground segmentation with adaptive polar cells, confidence gating, and robust radial ground estimation. This package provides an instance-based C++ library, binary point-cloud tools, and evaluation utilities. The optional **local-plane refinement is enabled by default**; use `--baseline` to run the radial baseline alone.

[Paper](https://doi.org/10.1109/LRA.2026.3723329) · [简体中文](README.zh-CN.md) · [Visual results](#visual-results) · [Algorithm](docs/algorithm.md) · [API](docs/api.md) · [Evaluation](docs/evaluation.md) · [Media notice](MEDIA_NOTICE.md)

The baseline is derived from the author's C++ prototype. Local-plane refinement is an additional engineering enhancement. This release does **not** claim an exact reproduction of the paper or its published benchmark numbers.

## Visual results

The figures below are representative frame-level visualizations. Each comparison shows the official ground-truth labels, RACG-Ground predictions, and classification errors. The displayed precision, recall, F1, FP, and FN values belong to the individual frame shown; they are **not** full-dataset averages. The complete-stream reference measurements are reported separately in [Reference measurements](#reference-measurements) and [the evaluation protocol](docs/evaluation.md).

### nuScenes

<p align="center">
  <img src="assets/images/nuscenes_scene_0521_frame_000139.png" width="100%" alt="nuScenes scene-0521 frame 000139: ground truth, RACG-Ground prediction, and classification errors">
  <br><sub>scene-0521 · frame 000139 · P 97.60% · R 99.71% · F1 98.65% · FP 435 · FN 51</sub>
</p>

<p align="center">
  <img src="assets/images/nuscenes_scene_0552_frame_000048.png" width="100%" alt="nuScenes scene-0552 frame 000048: ground truth, RACG-Ground prediction, and classification errors">
  <br><sub>scene-0552 · frame 000048 · P 97.81% · R 99.17% · F1 98.49% · FP 385 · FN 144</sub>
</p>

<p align="center">
  <img src="assets/images/nuscenes_scene_0092_frame_000057.png" width="100%" alt="nuScenes scene-0092 frame 000057: ground truth, RACG-Ground prediction, and classification errors">
  <br><sub>scene-0092 · frame 000057 · P 97.99% · R 99.68% · F1 98.83% · FP 340 · FN 53</sub>
</p>

### SemanticKITTI

<p align="center">
  <img src="assets/images/semantickitti_sequence_04_frame_000005.png" width="100%" alt="SemanticKITTI sequence 04 frame 000005: ground truth, RACG-Ground prediction, and classification errors">
  <br><sub>sequence 04 · frame 000005 · P 98.82% · R 98.31% · F1 98.56% · FP 1,041 · FN 1,509</sub>
</p>

<p align="center">
  <img src="assets/images/semantickitti_sequence_07_frame_000429.png" width="100%" alt="SemanticKITTI sequence 07 frame 000429: ground truth, RACG-Ground prediction, and classification errors">
  <br><sub>sequence 07 · frame 000429 · P 98.62% · R 98.32% · F1 98.47% · FP 915 · FN 1,115</sub>
</p>

<p align="center">
  <img src="assets/images/semantickitti_sequence_08_frame_004070.png" width="100%" alt="SemanticKITTI sequence 08 frame 004070: ground truth, RACG-Ground prediction, and classification errors">
  <br><sub>sequence 08 · frame 004070 · P 98.49% · R 99.75% · F1 99.12% · FP 1,201 · FN 198</sub>
</p>

### Demo

<p align="center">
  <img src="assets/gifs/nuscenes_demo_preview.gif" width="100%" alt="Animated preview of RACG-Ground running on a nuScenes point-cloud sequence">
  <br><sub>nuScenes demo preview · the GIF is a short preview generated from the MP4 below.</sub>
</p>

[Open or download the full nuScenes demo video (MP4)](assets/videos/nuscenes_demo.mp4)

<p align="center">
  <img src="assets/gifs/kitti_demo_19_51s.gif" width="100%" alt="RACG-Ground running on SemanticKITTI sequence 07">
  <br><sub>SemanticKITTI sequence 07 · 32-second excerpt from 00:19 to 00:51 of the supplied KITTI demo video.</sub>
</p>

The KITTI GIF is an optimized README preview (640 × 360, 6 fps). The nuScenes video overlay metrics and throughput are runtime display values for the shown frames, not the complete-stream aggregate measurements in the benchmark table. Dataset and media attribution requirements are documented in [MEDIA_NOTICE.md](MEDIA_NOTICE.md).

[Open or download the full KITTI demo video (MP4)](assets/videos/KITTI_demo.mp4)

## Build

Requirements: a C++17 compiler, CMake 3.16 or later, PCL `common`, Eigen3, and OpenMP. Development was tested with g++ 13.3, PCL 1.14.0, and Eigen 3.4. The optional manifest/report tools use Python 3.8+ and its standard library. The segmentation library does not require Python, ROS, a GPU, model weights, or dataset annotations.

```bash
cmake -S . -B build -DRACG_NATIVE_ARCH=ON
cmake --build build -j4
```

`RACG_NATIVE_ARCH=ON` enables instructions for the build machine; native binaries are not suitable for arbitrary other CPUs. The default is `OFF`. Link the provided CMake target so native instruction settings propagate to consumers and Eigen's alignment/ABI remains consistent; no manual alignment macros are needed. Do not enable fast-math when comparing floating-point boundary decisions.

Run the data-independent API/state checks with `ctest --test-dir build --output-on-failure`.

## Segment one scan

```bash
./build/racg_run_bin \
  --input data/semantic_kitti/sequences/08/velodyne/000000.bin \
  --output outputs/000000.mask.bin \
  --dataset semantic_kitti --threads 4
```

Input is little-endian float32 XYZI for SemanticKITTI-style files, or XYZI+ring with `--dataset nuscenes`. nuScenes's ring field is discarded; coordinates and intensities are unchanged. Output contains one uint8 per original input point, in the same order: **1 = ground, 0 = non-ground**. Existing output files are refused. Add `--baseline` to disable local-plane refinement.

## Evaluate a sequence

Generate a complete-sequence manifest from your own dataset files:

```bash
python3 tools/make_kitti_manifest.py \
  --root data/semantic_kitti --sequences 08 \
  --output manifests/sequence08.tsv --relative
```

The evaluator accepts a tab-separated manifest with **four columns**; generated manifests have no header:

```text
08	000000	../data/semantic_kitti/sequences/08/velodyne/000000.bin	../data/semantic_kitti/sequences/08/labels/000000.label
08	000001	../data/semantic_kitti/sequences/08/velodyne/000001.bin	../data/semantic_kitti/sequences/08/labels/000001.label
```

Separate columns with actual tab characters. Paths may be absolute or relative to the manifest's directory. Use `-` for an unlabeled scan. Group each sequence contiguously and keep frame IDs in chronological, increasing order; fixed-width numeric IDs work well.

```bash
./build/racg_evaluate \
  --dataset semantic_kitti --manifest manifests/sequence08.tsv \
  --output-prefix outputs/sequence08 --threads 4
```

For nuScenes, pass `--dataset nuscenes` and raw lidarseg uint8 labels. Include unlabeled sweeps in chronological order when evaluating continuous temporal state; they update the segmenter but are not scored. Keyframe-only and continuous evaluation have different EMA histories. The evaluator resets state at every new sequence. See [evaluation protocols](docs/evaluation.md) before comparing metrics.

```bash
python3 tools/make_nuscenes_manifest.py \
  --root data/nuscenes --version v1.0-trainval \
  --scenes scene-0003 scene-0012 --continuous --relative \
  --output manifests/nuscenes_two_scenes.tsv
./build/racg_evaluate \
  --dataset nuscenes --manifest manifests/nuscenes_two_scenes.tsv \
  --output-prefix outputs/nuscenes_two_scenes --threads 4
```

Explicit `--scenes` selection uses only the Python standard library. The optional `--split val` selection requires an installed `nuscenes-devkit`. Neither tool downloads data. See [tools and file formats](docs/tools.md) for output schemas and full-split setup.

Summarize a completed run without rerunning inference:

```bash
python3 tools/summarize.py --dataset semantic_kitti --prefix outputs/sequence08
```

## Use the library

Include `<racg_ground/racg_ground.hpp>` and link `racg_ground::racg_ground`. Keep a `racg_ground::Segmenter` instance alive for each independent input stream; call `reset()` at a new sequence. `process(cloud)` returns ground and non-ground clouds, a full original-order ground mask, and separate core/API timings.

The two output clouds normally contain points **inside the algorithm's preprocessing window**. The inherited empty-window case returns all input in `non_ground`, empty `ground`, and an all-zero mask. The mask always covers **all input points**, with excluded points set to zero. Do not crop GT to the two output clouds when computing an all-point score.

Each instance owns its parameters and temporal state. Distinct streams should use distinct instances; calls on the same instance must be sequential. The application controls OpenMP thread resources. See [the API guide](docs/api.md) for a C++ example and default parameters.

## Reference measurements

The following are measurements of the **frozen enhanced research prototype before this library/API refactor**, on an **Intel Core Ultra 7 270K Plus with 4 OpenMP threads**. They are not new timings of v0.1.0. Re-run the refactored release to measure its performance.

| Complete stream | Scored frames | Mean precision % | Mean recall % | Mean F1 % | Full segmentation mean ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| SemanticKITTI 01/04/07/08 | 6544 | 93.0769 | 95.7268 | 94.2946 | 6.2675 |
| nuScenes validation: 150 scenes, 58,501 scans | 6019 | 94.0948 | 95.7920 | 94.8343 | 1.8000 |

Precision, recall, and F1 are averaged equally over annotated frames. The complete-call timer includes **all geometry, refinement, and output-cloud construction**; it excludes I/O, GT loading/scoring, index mapping, hashes, and CSV writing. nuScenes timing covers all 58,501 scans. The tested streams contain 783,090,066 SemanticKITTI points and 2,031,236,224 nuScenes points; only 208,978,400 nuScenes points belong to labeled frames.

These results do not guarantee precision, recall, or deadlines on other streams. The complete-stream recall aggregates were below 96%. Some SemanticKITTI every-fifth-frame samples had been used during development; nuScenes was a frozen cross-dataset evaluation. Full protocols, P95/max latency, limitations, and sanitized aggregate data are in [docs/evaluation.md](docs/evaluation.md).

The refactored library has separate release checks: native-build API/state tests passed; 176 SemanticKITTI masks and 384 continuous nuScenes masks matched the frozen prototype by per-frame SHA; the radial baseline matched 704 confusion rows across four shared protocols. These are bounded functional regression checks, not a new full-dataset latency measurement. The [release validation record](docs/release_validation.json) records their scope.

## Citation and license

If you use this work, cite:

```bibtex
@article{shi2026racg,
  author = {Shi, Yuqi and Lyu, Weiwei and Jin, Shuanggen and Huang, Haocai and Li, Zhenyu and Wang, Jinling},
  title = {{RACG-Ground: Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation}},
  journal = {IEEE Robotics and Automation Letters},
  year = {2026},
  volume = {11},
  number = {10},
  pages = {11134--11141},
  doi = {10.1109/LRA.2026.3723329}
}
```

[CITATION.cff](CITATION.cff) provides machine-readable metadata. The source code and text documentation are [MIT licensed](LICENSE), copyright 2026 Yuqi Shi. Visualization media has separate attribution and reuse conditions; see [MEDIA_NOTICE.md](MEDIA_NOTICE.md). Dependencies, datasets, and the paper retain their own terms; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). No raw dataset files, publication PDF, compiled binaries, or access credentials are included.
