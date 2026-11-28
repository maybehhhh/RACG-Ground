# RACG-Ground：基于环自适应置信度门控的激光雷达地面分割

**IEEE Robotics and Automation Letters (RA-L), 2026**

[论文 DOI](https://doi.org/10.1109/LRA.2026.3723329) | [English](README.md)

RACG-Ground 是一种面向三维激光雷达点云的快速几何地面分割方法。本仓库提供实验中使用的 C++ 实现，以及算法在 SemanticKITTI 和 nuScenes 数据集上的可视化结果与演示素材。

## 摘要

RACG-Ground 将固定宽度的径向网格逐步合并为自适应极坐标单元，以适应激光雷达点云随距离增加而产生的稀疏变化。

算法融合单元内部垂向离散程度、向上高度偏移和相邻扇区高度梯度，计算单元级置信度，并根据当前帧场景变化自适应调整阈值。

随后，沿各角度扇区进行稳健径向地面高度估计，并结合相邻扇区之间的横向一致性约束完成逐点分类。

论文在 SemanticKITTI、nuScenes、SemanticTHAB 和真实场景数据上进行了验证；在 SemanticKITTI 上报告的结果为 **94.34% F1，平均处理速度 187 Hz**。

## 当前开源实现说明

本仓库发布的 `RACG-Ground.cpp` 包含 RACG-Ground 地面分割流程，并在初始逐点分类之后增加了一个快速局部平面拟合步骤。

该步骤从 XY 网格邻域中选取低点拟合局部地面平面，再将点到平面的残差与径向地面高度估计结合，用于修正初始分类结果。

局部平面拟合属于当前 C++ 工程版本增加的后处理优化，**不属于 RA-L 论文中描述的原始方法**。

上面列出的 F1 和处理速度是论文发表结果，不能直接视为加入工程扩展后的代码版本重新测试所得的指标。

## 可视化结果

以下图片展示了代表性帧的地面真值、RACG-Ground 预测结果和分类错误。图片说明中的 Precision、Recall 和 F1 均为对应单帧的结果。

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

## 动态演示

GitHub README 不会自动播放仓库中的普通 MP4 文件，因此这里使用 GIF 作为页面内的动态预览。

GIF 会在浏览页面时自动播放；原始 MP4 保留在 `assets/videos/` 中，可点击链接打开。

### KITTI / SemanticKITTI

![RACG-Ground KITTI 动态演示](assets/gifs/kitti_demo_19_51s.gif)

[打开原始 KITTI MP4 视频](assets/videos/KITTI_demo.mp4)

### nuScenes

![RACG-Ground nuScenes 动态演示](assets/gifs/nuscenes_demo_preview.gif)

[打开原始 nuScenes MP4 视频](assets/videos/nuscenes_demo.mp4)

## 编译与运行

依赖环境：C++17、PCL（`pcl_common`）、Eigen3 和 OpenMP。

Ubuntu 下安装依赖：

```bash
sudo apt update
sudo apt install build-essential pkg-config libpcl-dev libeigen3-dev
```

编译单文件源码：

```bash
g++ -O3 -std=c++17 -fopenmp \
    -I/usr/include/eigen3 \
    $(pkg-config --cflags pcl_common) \
    RACG-Ground.cpp \
    -o RACG-Ground \
    $(pkg-config --libs pcl_common)
```

运行评测程序：

```bash
export OMP_NUM_THREADS=4
./RACG-Ground /absolute/path/manifest.tsv /absolute/path/output/run 5 0
```

数据清单为无表头的三列 TSV，依次为序列编号、点云 `.bin` 文件绝对路径和标签 `.label` 文件绝对路径。同一序列的帧需要连续排列，并按帧编号递增。

## 论文引用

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
