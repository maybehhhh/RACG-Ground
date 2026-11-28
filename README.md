# RACG-Ground: Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation

## 1. Overview

RACG-Ground (Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation) is a real-time, geometry-based ground segmentation method for 3D LiDAR point clouds.

Ground segmentation is an important preprocessing step in autonomous driving, mobile robotics, localization, and environmental perception. Its objective is to distinguish ground points from non-ground points in raw LiDAR scans, providing reliable geometric information for subsequent object detection, mapping, and localization.

In practical environments, LiDAR point clouds exhibit strong range-dependent sparsity. Point density decreases with increasing distance, while complex terrain, ground-height variations, and occlusions further complicate ground identification. Conventional fixed-grid approaches often struggle to accommodate both dense near-range and sparse far-range point distributions, leading to empty cells and unstable ground estimation.

To address these challenges, RACG-Ground introduces adaptive polar grids, cell-level confidence gating, and robust radial ground-height estimation.

The proposed method relies entirely on geometric information. It does not require a deep learning model, training data, or pretrained weights, and operates directly on raw LiDAR point clouds.

## 2. Paper Information

**Title:**

RACG-Ground: Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation

**Authors:**

Yuqi Shi, Weiwei Lyu, Shuanggen Jin, Haocai Huang, Zhenyu Li, Jinling Wang

**Journal:**

IEEE Robotics and Automation Letters (RA-L)

**Publication Details:**

- Year: 2026
- Volume: 11
- Issue: 10
- Pages: 11134–11141
- DOI: [10.1109/LRA.2026.3723329](https://doi.org/10.1109/LRA.2026.3723329)

### Abstract Overview

This paper presents RACG-Ground, a fast and purely geometry-based approach to LiDAR ground segmentation, addressing the limitations of existing methods in complex environments, including over-segmentation, under-segmentation, and insufficient real-time performance.

First, fixed-step radial cells are greedily aggregated into adaptive polar cells. This improves radial cell population uniformity and reduces empty cells caused by range-dependent point-cloud sparsity.

A cell-level confidence gating mechanism is then developed by combining vertical dispersion, upward offset, and lateral height gradient. Frame-wise adaptive thresholds are introduced to accommodate changes in scene geometry and point-cloud distribution.

Based on the adaptive grid, a robust radial ground filter estimates ground height along each angular sector while incorporating lateral consensus between neighbouring sectors. Finally, point-wise multi-criterion gating combines asymmetric vertical tolerance bands with reference-height consistency to determine ground labels.

Extensive experiments are conducted on SemanticKITTI, nuScenes, SemanticTHAB, and real-world field data.

On SemanticKITTI, RACG-Ground achieves an F1 score of **94.34% at an average processing rate of 187 Hz**, demonstrating its accuracy and real-time capability.

## 3. Methodology

The main components of RACG-Ground are described below.

### 3.1 Adaptive Polar Grid Construction

The LiDAR point cloud is first represented in polar coordinates, with the sensor as the origin. The angular dimension is divided into multiple sectors, while fixed-step radial bins are constructed along each sector.

Due to the decreasing point density at longer ranges, fixed-width radial bins may contain insufficient points or become empty.

To address this issue, an adaptive ring aggregation strategy progressively merges neighbouring radial bins into adaptive polar cells.

Near-range regions retain finer radial resolution, while far-range regions use larger aggregated cells to maintain sufficient point support.

This strategy provides a more consistent geometric representation across different sensing distances.

### 3.2 Geometric Feature Extraction and Confidence Gating

For each adaptive polar cell, RACG-Ground extracts several geometric features:

- **Vertical Dispersion:** Measures the vertical distribution of points within a cell.
- **Upward Offset:** Measures the deviation of upper points relative to the local low-point reference.
- **Lateral Gradient:** Describes ground-height variation between neighbouring angular sectors.

These features are combined to construct a cell-level confidence score.

According to the estimated confidence, cells are assigned different classification modes and corresponding decision thresholds.

This mechanism allows the segmentation process to adapt its classification criteria to local geometric conditions, improving robustness to terrain variations, obstacles, and sparse point distributions.

### 3.3 Frame-wise Adaptive Parameter Adjustment

The geometric characteristics of LiDAR scans vary across different environments. Fixed confidence weights and classification thresholds may therefore be insufficient for general scene variations.

RACG-Ground estimates the current frame's vertical noise level and far-range sparsity, and combines these observations with historical environmental statistics through exponential moving averages.

The confidence weights and classification thresholds are subsequently updated according to the estimated environmental state.

This mechanism allows the segmentation process to adapt dynamically to changing scene conditions.

### 3.4 Radial Ground-Height Estimation

Within each angular sector, the algorithm estimates the radial ground-height profile using near-range ground seeds and low-point statistics from adaptive polar cells.

Low-point observations provide radial constraints, while geometric consistency between neighbouring sectors provides lateral constraints.

A forward estimation process followed by backward smoothing produces continuous ground-height references and local slope estimates.

### 3.5 Point-wise Ground Classification

After confidence estimation and ground-height modelling, each point is classified individually.

High-confidence cells are processed using asymmetric vertical tolerance bands. For lower-confidence cells, the algorithm additionally considers local low points, neighbouring sectors, radial ground-height references, and geometric consistency.

The final classification threshold is adjusted according to cell confidence and sensing distance.

The output consists of ground and non-ground point clouds.

## 4. Engineering Extension in the Released Implementation

The C++ implementation in this repository includes an additional **local-plane fitting module** after the original RACG-Ground point-wise classification stage.

This module is an engineering enhancement introduced after the paper publication. It is not part of the original method described in the RA-L paper.

The implementation consists of the following steps:

1. **Local Grid Construction:** A Cartesian grid is established in the XY plane. The lowest point in each occupied cell is selected as a local ground candidate.
2. **Neighbourhood Sampling:** Low-point samples are collected from a 5 × 5 neighbourhood around each valid cell.
3. **Plane Fitting:** A local plane is estimated using least squares:

   \[
   z=ax+by+c
   \]

4. **Residual-based Refinement:** Point-to-plane residuals are used to identify inliers and iteratively refine the fitted plane.
5. **Classification Refinement:** The local plane residual is combined with the original radial ground-height estimate to correct the initial point labels.

OpenMP parallelization is used for local plane fitting and point-level refinement.

The purpose of this extension is to improve local geometric consistency and further refine ground segmentation in complex environments.

**Difference between the paper method and the released engineering implementation:**

| Component | RA-L Paper | Engineering Implementation |
|---|---|---|
| Adaptive polar grid | ✓ | ✓ |
| Cell-level confidence gating | ✓ | ✓ |
| Frame-wise adaptive parameters | ✓ | ✓ |
| Radial ground-height estimation | ✓ | ✓ |
| Point-wise multi-criterion classification | ✓ | ✓ |
| Local-plane fitting refinement | — | ✓ |
| Plane-residual-based label correction | — | ✓ |

The reported paper results of 94.34% F1 and 187 Hz belong to the published method and should not be interpreted as independent benchmark results of the engineering-extended implementation.

## 5. Experimental Results

The paper evaluates RACG-Ground on several public datasets and real-world field data.

| Dataset | LiDAR Configuration |
|---|---|
| SemanticKITTI | 64 beams |
| nuScenes | 32 beams |
| SemanticTHAB | 128 beams |
| Real-world Field Tests | Actual sensor configurations |

The reported SemanticKITTI results are:

| Metric | Result |
|---|---:|
| F1 Score | 94.34% |
| Average Processing Rate | 187 Hz |

### Visualization Results

The following figures present representative frame-level segmentation results.

Each visualization contains three panels:

- **Ground Truth:** Ground labels provided by the dataset.
- **RACG-Ground Prediction:** Ground segmentation results produced by RACG-Ground.
- **Classification Errors:** Spatial distribution of classification errors.

The Precision, Recall, F1, FP, and FN values shown in each figure correspond to the individual displayed frame, rather than dataset-level averages.

### 5.1 SemanticKITTI

<p align="center">
  <img src="assets/images/semantickitti_sequence_04_frame_000005.png" width="100%" alt="SemanticKITTI Sequence 04">
  <br>
  <b>Sequence 04 · Frame 000005</b>
  <br>
  P: 98.82% &nbsp; R: 98.31% &nbsp; F1: 98.56%
</p>

<p align="center">
  <img src="assets/images/semantickitti_sequence_07_frame_000429.png" width="100%" alt="SemanticKITTI Sequence 07">
  <br>
  <b>Sequence 07 · Frame 000429</b>
  <br>
  P: 98.62% &nbsp; R: 98.32% &nbsp; F1: 98.47%
</p>

<p align="center">
  <img src="assets/images/semantickitti_sequence_08_frame_004070.png" width="100%" alt="SemanticKITTI Sequence 08">
  <br>
  <b>Sequence 08 · Frame 004070</b>
  <br>
  P: 98.49% &nbsp; R: 99.75% &nbsp; F1: 99.12%
</p>

### 5.2 nuScenes

<p align="center">
  <img src="assets/images/nuscenes_scene_0521_frame_000139.png" width="100%" alt="nuScenes Scene 0521">
  <br>
  <b>Scene 0521 · Frame 000139</b>
  <br>
  P: 97.60% &nbsp; R: 99.71% &nbsp; F1: 98.65%
</p>

<p align="center">
  <img src="assets/images/nuscenes_scene_0552_frame_000048.png" width="100%" alt="nuScenes Scene 0552">
  <br>
  <b>Scene 0552 · Frame 000048</b>
  <br>
  P: 97.81% &nbsp; R: 99.17% &nbsp; F1: 98.49%
</p>

<p align="center">
  <img src="assets/images/nuscenes_scene_0092_frame_000057.png" width="100%" alt="nuScenes Scene 0092">
  <br>
  <b>Scene 0092 · Frame 000057</b>
  <br>
  P: 97.99% &nbsp; R: 99.68% &nbsp; F1: 98.83%
</p>

## 6. Video Demonstrations

### 6.1 KITTI / SemanticKITTI

Full demonstration video:

[Open or download KITTI Demo](assets/videos/KITTI_demo.mp4)

<!-- Insert the GitHub-generated KITTI video attachment URL here as a standalone line for inline playback. -->

### 6.2 nuScenes

Full demonstration video:

[Open or download nuScenes Demo](assets/videos/nuscenes_demo.mp4)

<!-- Insert the GitHub-generated nuScenes video attachment URL here as a standalone line for inline playback. -->

## 7. Source Code

The released implementation is provided as a standalone C++ source file.

Main source file:

```text
RACG-Ground.cpp
```

The source file contains:

- Raw point-cloud preprocessing and indexing.
- Fixed-width radial bin statistics.
- Adaptive polar cell construction.
- Geometric feature extraction and confidence estimation.
- Frame-wise adaptive parameter adjustment.
- Radial ground-height estimation.
- Point-wise ground classification.
- Local-plane fitting and classification refinement.
- SemanticKITTI offline evaluation.

The current standalone evaluation entry point reads SemanticKITTI-style point-cloud and label files. The nuScenes figures and video are provided as visual demonstrations; they do not imply that the current single-file evaluator includes a nuScenes data loader.

## 8. Dependencies

- C++17
- Point Cloud Library (PCL)
- Eigen3
- OpenMP
- GCC / G++

On Ubuntu, install the required dependencies:

```bash
sudo apt update

sudo apt install build-essential pkg-config libpcl-dev libeigen3-dev
```

## 9. Compilation and Execution

Compile the source file from the repository directory:

```bash
g++ -O3 -std=c++17 -fopenmp \
    -I/usr/include/eigen3 \
    $(pkg-config --cflags pcl_common) \
    RACG-Ground.cpp \
    -o RACG-Ground \
    $(pkg-config --libs pcl_common)
```

Set the number of OpenMP threads:

```bash
export OMP_NUM_THREADS=4
```

### 9.1 Input Data Format

The current offline evaluation entry point uses the SemanticKITTI data format.

Each frame consists of:

- `.bin`: Raw LiDAR point cloud.
- `.label`: Corresponding semantic labels.

The point-cloud file stores little-endian float32 values, with four values per point:

```text
x, y, z, intensity
```

The label file stores one uint32 value per point. The program uses the lower 16 bits as the semantic class ID.

The ground classes defined in the current source are:

```text
40, 44, 48, 49, 60, 72
```

### 9.2 Manifest Format

The evaluator reads the input sequence from a TSV manifest.

The manifest has no header and contains exactly three columns:

```text
sequence_id    absolute_scan_path    absolute_label_path
```

Example:

```text
08    /data/sequences/08/velodyne/000000.bin    /data/sequences/08/labels/000000.label
08    /data/sequences/08/velodyne/000001.bin    /data/sequences/08/labels/000001.label
08    /data/sequences/08/velodyne/000002.bin    /data/sequences/08/labels/000002.label
```

Actual tab characters must separate the columns.

Requirements:

- Scan and label paths must be absolute paths.
- Scan and label frame IDs must match.
- Frames belonging to the same sequence must be contiguous.
- Frame IDs within each sequence must be strictly increasing.

### 9.3 Running the Evaluator

```bash
./RACG-Ground \
    /absolute/path/manifest.tsv \
    /absolute/path/output/run \
    5 \
    0
```

Command format:

```text
RACG-Ground MANIFEST.tsv OUT_PREFIX [WARMUP=5] [VIS_COUNT=0]
```

Parameter descriptions:

| Parameter | Description | Default |
|---|---|---|
| MANIFEST.tsv | Input data manifest | Required |
| OUT_PREFIX | Output file prefix | Required |
| WARMUP | Number of warm-up iterations at the beginning of each sequence | 5 |
| VIS_COUNT | Prediction-mask export control parameter | 0 |

### 9.4 Evaluation Outputs

For an output prefix such as:

```text
output/run
```

The program generates:

| File | Description |
|---|---|
| run_frames.csv | Per-frame processing time and point statistics |
| run_confusion.csv | Confusion matrix statistics under different evaluation protocols |
| run_class_counts.csv | Prediction statistics for each semantic class |
| run_vis_manifest.tsv | Manifest for exported visualization predictions |
| run_vis/ | Optional point-wise prediction masks |

Visualization prediction files are generated only when `VIS_COUNT` is non-zero.

---

## 10. Citation

If you find RACG-Ground useful in your research, please cite our paper:

```bibtex
@article{shi2026racg,
  author  = {Shi, Yuqi and Lyu, Weiwei and Jin, Shuanggen
             and Huang, Haocai and Li, Zhenyu and Wang, Jinling},
  title   = {RACG-Ground: Ring-Adaptive Confidence Gating
             for LiDAR Ground Segmentation},
  journal = {IEEE Robotics and Automation Letters},
  volume  = {11},
  number  = {10},
  pages   = {11134--11141},
  year    = {2026},
  doi     = {10.1109/LRA.2026.3723329}
}
```

**Paper DOI:** https://doi.org/10.1109/LRA.2026.3723329

## 11. License and Dataset Acknowledgements

The source code is distributed under the license specified in the repository's `LICENSE` file.

SemanticKITTI, nuScenes, SemanticTHAB, and all associated demonstration data remain subject to their respective dataset licenses and usage conditions.
