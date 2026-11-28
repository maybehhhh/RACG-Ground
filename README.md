# RACG-Ground: Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation

**IEEE Robotics and Automation Letters (RA-L), 2026**

[Paper DOI](https://doi.org/10.1109/LRA.2026.3723329) | [简体中文](README.zh-CN.md)

RACG-Ground is a fast, geometry-based method for segmenting ground points from 3D LiDAR scans. This repository provides the C++ implementation used in our experiments, together with representative visual results and demo media.

## Abstract

RACG-Ground greedily merges fixed-width radial bins into adaptive polar cells to better accommodate the range-dependent sparsity of LiDAR point clouds. It combines vertical dispersion, upward height offset, and lateral height gradient to estimate cell-level confidence, with frame-wise adaptive thresholds to handle scene changes.

Ground height is estimated along each sector using robust radial filtering and lateral consensus. Point-wise classification then combines asymmetric height tolerance bands with consistency against the estimated ground reference.

The paper evaluates the method on SemanticKITTI, nuScenes, SemanticTHAB, and real-world data. On SemanticKITTI, the paper reports **94.34% F1 at an average processing rate of 187 Hz**.

## Implementation in this repository

The released `RACG-Ground.cpp` contains the RACG-Ground segmentation pipeline and an additional engineering refinement.

After the initial point-wise classification, a fast local-plane fitting step uses low points from neighbouring XY grid cells to fit local ground planes. Point-to-plane residuals are combined with the radial ground-height estimate to refine the labels.

This local-plane fitting step is an engineering enhancement in the released C++ implementation; it is not part of the method described in the RA-L paper.

## Visual results

The figures show representative frame-level comparisons of ground truth, RACG-Ground predictions, and classification errors. Precision, recall, and F1 values in the captions are for the displayed frames.

### SemanticKITTI

<p align="center">
  <img src="assets/images/semantickitti_sequence_04_frame_000005.png" width="100%" alt="SemanticKITTI sequence 04">
  <br><sub>Sequence 04 · Frame 000005 · P 98.82% · R 98.31% · F1 98.56%</sub>
</p>

<p align="center">
  <img src="assets/images/semantickitti_sequence_07_frame_000429.png" width="100%" alt="SemanticKITTI sequence 07">
  <br><sub>Sequence 07 · Frame 000429 · P 98.62% · R 98.32% · F1 98.47%</sub>
</p>

<p align="center">
  <img src="assets/images/semantickitti_sequence_08_frame_004070.png" width="100%" alt="SemanticKITTI sequence 08">
  <br><sub>Sequence 08 · Frame 004070 · P 98.49% · R 99.75% · F1 99.12%</sub>
</p>

### nuScenes

<p align="center">
  <img src="assets/images/nuscenes_scene_0521_frame_000139.png" width="100%" alt="nuScenes scene 0521">
  <br><sub>Scene 0521 · Frame 000139 · P 97.60% · R 99.71% · F1 98.65%</sub>
</p>

<p align="center">
  <img src="assets/images/nuscenes_scene_0552_frame_000048.png" width="100%" alt="nuScenes scene 0552">
  <br><sub>Scene 0552 · Frame 000048 · P 97.81% · R 99.17% · F1 98.49%</sub>
</p>

<p align="center">
  <img src="assets/images/nuscenes_scene_0092_frame_000057.png" width="100%" alt="nuScenes scene 0092">
  <br><sub>Scene 0092 · Frame 000057 · P 97.99% · R 99.68% · F1 98.83%</sub>
</p>

## Demo

Animated GIF previews play directly in the GitHub README. The original MP4 files are kept in `assets/videos/` and linked below for full-length playback.

### KITTI / SemanticKITTI

![RACG-Ground KITTI demo](assets/gifs/kitti_demo_19_51s.gif)

[Open the original KITTI MP4](assets/videos/KITTI_demo.mp4)

### nuScenes

![RACG-Ground nuScenes demo](assets/gifs/nuscenes_demo_preview.gif)

[Open the original nuScenes MP4](assets/videos/nuscenes_demo.mp4)

## Build and run

### Requirements

- Ubuntu 22.04 or a compatible Linux environment
- C++17 compiler (GCC recommended)
- CMake 3.16+
- Point Cloud Library (PCL Common)
- Eigen3
- OpenMP

Install the dependencies on Ubuntu:

```bash
sudo apt update

sudo apt install -y \
    build-essential \
    cmake \
    pkg-config \
    libpcl-dev \
    libeigen3-dev
```

### Build

Clone the repository:

```bash
git clone https://github.com/maybehhhh/RACG-Ground.git
cd RACG-Ground
```

Configure the project:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

Compile:

```bash
cmake --build build --parallel 2
```

The executable will be generated at:

```text
build/RACG-Ground
```

### Run

RACG-Ground provides a SemanticKITTI batch evaluation entry point.

Set the OpenMP thread count:

```bash
export OMP_NUM_THREADS=4
```

Run the evaluator:

```bash
./build/RACG-Ground \
    /absolute/path/manifest.tsv \
    /absolute/path/output/run \
    5 \
    0
```

Command format:

```text
RACG-Ground MANIFEST.tsv OUT_PREFIX [WARMUP=5] [VIS_COUNT=0]
```

Parameters:

| Parameter | Description | Default |
|---|---|---|
| MANIFEST.tsv | Input data manifest | Required |
| OUT_PREFIX | Output file prefix | Required |
| WARMUP | Warm-up iterations at the beginning of each sequence | 5 |
| VIS_COUNT | Number of initial frames for optional prediction-mask export | 0 |

### Manifest format

The input manifest is a headerless TSV file with exactly three columns:

```text
sequence_id<TAB>absolute_scan_path<TAB>absolute_label_path
```

## Citation

```bibtex
@article{shi2026racg,
  author  = {Shi, Yuqi and Lyu, Weiwei and Jin, Shuanggen and Huang, Haocai and Li, Zhenyu and Wang, Jinling},
  title   = {RACG-Ground: Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation},
  journal = {IEEE Robotics and Automation Letters},
  year    = {2026},
  volume  = {11},
  number  = {10},
  pages   = {11134--11141},
  doi     = {10.1109/LRA.2026.3723329}
}
```
