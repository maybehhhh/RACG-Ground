# RACG-Ground: Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation

**v0.1.0 · C++17 · MIT（源代码许可）**

RACG-Ground 是基于几何的激光雷达地面分割实现，结合自适应极坐标网格、置信度门控和稳健径向地面估计。项目提供可复用 C++ 库、原始二进制点云入口和序列评测工具。**默认开启局部平面增强**；命令行添加 `--baseline` 可关闭增强，仅运行径向基线。

[English](README.md) · [论文 DOI](https://doi.org/10.1109/LRA.2026.3723329) · [可视化结果](#可视化结果) · [算法说明](docs/algorithm.md) · [API](docs/api.md) · [评测协议](docs/evaluation.md) · [媒体与数据集说明](MEDIA_NOTICE.md)

基线来自作者的 C++ 原型。局部平面过滤与有限补全属于后续工程增强。本版本不声称与论文逐公式完全一致，也不把本次实验数据当作论文发表结果的精确复现。

## 可视化结果

以下图片为具有代表性的单帧可视化结果。每张图分别展示官方地面真值、RACG-Ground 预测结果和分类错误。图片顶部的 Precision、Recall、F1、FP 和 FN 均对应**当前展示帧**，不能视为整个数据集的平均指标。完整序列参考结果请查看后文[实际测试结果与限制](#实际测试结果与限制)及[评测协议](docs/evaluation.md)。

### nuScenes

<p align="center">
  <img src="assets/images/nuscenes_scene_0521_frame_000139.png" width="100%" alt="nuScenes scene-0521 frame 000139 地面真值、RACG-Ground 预测和分类错误">
  <br><sub>scene-0521 · frame 000139 · P 97.60% · R 99.71% · F1 98.65% · FP 435 · FN 51</sub>
</p>

<p align="center">
  <img src="assets/images/nuscenes_scene_0552_frame_000048.png" width="100%" alt="nuScenes scene-0552 frame 000048 地面真值、RACG-Ground 预测和分类错误">
  <br><sub>scene-0552 · frame 000048 · P 97.81% · R 99.17% · F1 98.49% · FP 385 · FN 144</sub>
</p>

<p align="center">
  <img src="assets/images/nuscenes_scene_0092_frame_000057.png" width="100%" alt="nuScenes scene-0092 frame 000057 地面真值、RACG-Ground 预测和分类错误">
  <br><sub>scene-0092 · frame 000057 · P 97.99% · R 99.68% · F1 98.83% · FP 340 · FN 53</sub>
</p>

### SemanticKITTI

<p align="center">
  <img src="assets/images/semantickitti_sequence_04_frame_000005.png" width="100%" alt="SemanticKITTI sequence 04 frame 000005 地面真值、RACG-Ground 预测和分类错误">
  <br><sub>sequence 04 · frame 000005 · P 98.82% · R 98.31% · F1 98.56% · FP 1,041 · FN 1,509</sub>
</p>

<p align="center">
  <img src="assets/images/semantickitti_sequence_07_frame_000429.png" width="100%" alt="SemanticKITTI sequence 07 frame 000429 地面真值、RACG-Ground 预测和分类错误">
  <br><sub>sequence 07 · frame 000429 · P 98.62% · R 98.32% · F1 98.47% · FP 915 · FN 1,115</sub>
</p>

<p align="center">
  <img src="assets/images/semantickitti_sequence_08_frame_004070.png" width="100%" alt="SemanticKITTI sequence 08 frame 004070 地面真值、RACG-Ground 预测和分类错误">
  <br><sub>sequence 08 · frame 004070 · P 98.49% · R 99.75% · F1 99.12% · FP 1,201 · FN 198</sub>
</p>

### 动态演示

<p align="center">
  <img src="assets/gifs/nuscenes_demo_preview.gif" width="100%" alt="RACG-Ground 在 nuScenes 点云序列上的动态演示预览">
  <br><sub>nuScenes 动态演示预览 · GIF 由下方 MP4 视频截取生成。</sub>
</p>

[打开或下载完整 nuScenes 演示视频（MP4）](assets/videos/nuscenes_demo.mp4)

<p align="center">
  <img src="assets/gifs/kitti_demo_19_51s.gif" width="100%" alt="RACG-Ground 在 SemanticKITTI sequence 07 上的运行演示">
  <br><sub>SemanticKITTI sequence 07 · 截取原始 KITTI 演示视频 00:19–00:51，共 32 秒。</sub>
</p>

KITTI GIF 已针对 README 展示进行压缩，分辨率为 640 × 360，帧率为 6 fps。nuScenes 视频叠加显示的指标和吞吐率是演示过程中显示的运行数值，不等同于后文完整序列统计表中的聚合指标。图片和数据集的署名及使用条件见 [MEDIA_NOTICE.md](MEDIA_NOTICE.md)。

[打开或下载完整 KITTI 演示视频（MP4）](assets/videos/KITTI_demo.mp4)

## 编译

需要支持 C++17 的编译器、CMake 3.16 或更新版本、PCL `common`、Eigen3 和 OpenMP。开发环境已使用 g++ 13.3、PCL 1.14.0、Eigen 3.4。可选清单和汇总工具使用 Python 3.8+ 标准库，不需要 NumPy；核心库不依赖 Python、ROS、GPU、模型权重或语义标注。

```bash
cmake -S . -B build -DRACG_NATIVE_ARCH=ON
cmake --build build -j4
```

`RACG_NATIVE_ARCH=ON` 针对编译机器的 CPU 指令集优化，生成的二进制不能任意跨 CPU 分发；默认配置为 `OFF`。请通过提供的 CMake target 链接，使本机指令集选项传播到调用方，保持 Eigen 对齐和 ABI 一致，不需要手工设置对齐宏。对比浮点边界预测时不要自行开启 fast-math。

无需数据的 API/状态检查可运行 `ctest --test-dir build --output-on-failure`。

## 单帧推理

```bash
./build/racg_run_bin \
  --input data/semantic_kitti/sequences/08/velodyne/000000.bin \
  --output outputs/000000.mask.bin \
  --dataset semantic_kitti --threads 4
```

SemanticKITTI 风格输入为小端 float32 的 N×4 XYZI；nuScenes 输入为 N×5 XYZI+ring，使用 `--dataset nuscenes`，只丢弃第五列 ring，不旋转、平移或归一化强度。输出是与原始点序一致的 N 个 uint8：**1 表示地面，0 表示非地面**。已有同名输出会被拒绝覆盖。添加 `--baseline` 可关闭局部平面增强。

## 序列评测

先根据自己下载的数据生成完整序列清单：

```bash
python3 tools/make_kitti_manifest.py \
  --root data/semantic_kitti --sequences 08 \
  --output manifests/sequence08.tsv --relative
```

清单为四列 TSV；生成器输出无表头格式：

```text
08	000000	../data/semantic_kitti/sequences/08/velodyne/000000.bin	../data/semantic_kitti/sequences/08/labels/000000.label
08	000001	../data/semantic_kitti/sequences/08/velodyne/000001.bin	../data/semantic_kitti/sequences/08/labels/000001.label
```

列之间使用真实制表符。文件路径可为绝对路径，或相对于清单所在目录的路径。无 GT 的扫描用 `-` 表示。同一序列必须连续排列，帧号按时间递增；建议使用固定宽度数字帧号。

```bash
./build/racg_evaluate \
  --dataset semantic_kitti --manifest manifests/sequence08.tsv \
  --output-prefix outputs/sequence08 --threads 4
```

nuScenes 使用 `--dataset nuscenes` 和原始 lidarseg uint8 标注。连续模式下，无标签 sweep 也按原顺序输入并更新 EMA，只有带 GT 的关键帧参与评分；仅输入 2 Hz 关键帧会产生不同的历史状态，不能混称同一实验。评测器在切换序列时重置状态。

```bash
python3 tools/make_nuscenes_manifest.py \
  --root data/nuscenes --version v1.0-trainval \
  --scenes scene-0003 scene-0012 --continuous --relative \
  --output manifests/nuscenes_two_scenes.tsv
./build/racg_evaluate \
  --dataset nuscenes --manifest manifests/nuscenes_two_scenes.tsv \
  --output-prefix outputs/nuscenes_two_scenes --threads 4
```

显式 `--scenes` 选择仅使用标准库；可选 `--split val` 需要安装 `nuscenes-devkit`。工具不自动下载数据。输入布局和输出 CSV 说明见 [工具文档](docs/tools.md)。已完成的评测可独立汇总：

```bash
python3 tools/summarize.py --dataset semantic_kitti --prefix outputs/sequence08
```

## 库接口与状态

头文件为 `<racg_ground/racg_ground.hpp>`，CMake 链接目标为 `racg_ground::racg_ground`。每个独立数据流保留一个 `racg_ground::Segmenter` 对象，通过 `process(cloud)` 得到结果；进入新序列时调用 `reset()`。

`ground` 和 `non_ground` 两个点云通常只包含预过滤范围内的点。为保留历史行为，预过滤结果为空时，`non_ground` 返回全部输入，`ground` 为空、mask 全 0。`ground_mask` 始终覆盖全部原始 N 点，范围外为 0。**评测时不要因此裁掉范围外 GT**。主评分仍包含全部有效原始点。

各实例独立持有参数和 EMA 状态；不同数据流使用不同实例，同一实例必须按顺序调用。OpenMP 线程资源由应用程序控制，库不自行改变全局线程数或绑核设置。`core_ms` 和 `api_ms` 的计时边界不同，详见 [API 文档](docs/api.md)。

默认径向参数为 360 个扇区、1.5 m 基础环宽、60 m 水平半径、Z 范围 [-20, 1.5] m。`min_cell_points` 默认 4，但历史合环逻辑实际使用 `max(5, min_cell_points)`，即默认有效下限是 5 点。

## 增强主要做了什么

局部平面模块从当前帧构建 1.5 m 笛卡尔低包络格，在 5×5 邻域内拟合稳健地面平面。它利用平面残差过滤部分不一致的地面预测，同时只在局部平面与径向路径共同支持时有限补回漏检。没有有效平面时保留基线判断。该模块不读取 GT，也不按场景成绩切换参数；默认阈值和边界条件见 [算法文档](docs/algorithm.md)。

实例状态隔离、有效网格任务均分、逐点校正并行和内点集合收敛后提前停止，主要用于工程复用与运行效率。它们不构成任何传感器、场景或实时截止时间的通用保证。

## 实际测试结果与限制

下面是**库/API 重构前冻结增强原型**的完整序列实测，硬件为 **Intel Core Ultra 7 270K Plus，4 个 OpenMP 线程**。这些耗时不冒认成当前重构版本的新测结果；发布代码需要重新测量。

| 测试输入 | 标注帧数 | 逐帧平均 P % | 逐帧平均 R % | 逐帧平均 F1 % | 完整分割均值 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| SemanticKITTI 01/04/07/08 完整序列 | 6544 | 93.0769 | 95.7268 | 94.2946 | 6.2675 |
| nuScenes 全部 150 验证场景，58,501 连续扫描 | 6019 | 94.0948 | 95.7920 | 94.8343 | 1.8000 |

P/R/F1 先逐标注帧计算，再等权平均。完整调用计时包含预处理、径向分割、**全部局部平面拟合/过滤/补全和两类输出点云整理**，不含读盘、GT 加载/评分、原始索引恢复、SHA 或 CSV 写入。nuScenes 耗时统计全部 58,501 次调用。SemanticKITTI 共 783,090,066 点；nuScenes 全扫描共 2,031,236,224 点，其中标注帧共 208,978,400 点。

主评分全部有效原始点：SemanticKITTI 地面为 40/44/48/49/60/72，忽略 0/1/52/99；nuScenes 地面为 24/25/26/27，仅忽略 noise 0。算法范围外点仍作为非地面预测计入主评分。

这批完整序列的 Recall 均值都没有达到 96%，不能把此前小子集调优目标解释成泛化保证。部分 KITTI 每五帧取一的样本曾用于开发，所以完整序列属于连续性扩展，不是完全独立场景验证。nuScenes 是保持参数冻结的跨数据集评测。平均时延、P95、最大时延、数据分组及审计范围见 [评测文档](docs/evaluation.md)；本项目没有硬实时保证，也不将不同点数数据集的帧率比当作加速收益。

新库另做了明确范围的回归检查：native 编译的 API/状态测试通过；176 个 KITTI 帧及 384 个 nuScenes 连续扫描的逐帧 mask SHA 与冻结原型一致；径向 baseline 的四个共同协议共 704 行混淆计数一致。这些证明检查范围内的功能一致性，不代表新库重新完成了上表全部数据的计时。详见 [发布验证记录](docs/release_validation.json)。

## 引用与许可

请引用论文：Yuqi Shi、Weiwei Lyu、Shuanggen Jin、Haocai Huang、Zhenyu Li、Jinling Wang，*RACG-Ground: Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation*，IEEE Robotics and Automation Letters，11(10):11134–11141，2026。DOI：[10.1109/LRA.2026.3723329](https://doi.org/10.1109/LRA.2026.3723329)。完整 BibTeX 见 [英文 README](README.md#citation-and-license)，机器可读引用见 [CITATION.cff](CITATION.cff)。

项目源代码和文字文档采用 [MIT 许可](LICENSE)，copyright 2026 Yuqi Shi。可视化媒体另有署名和使用条件，见 [媒体与数据集说明](MEDIA_NOTICE.md)。第三方库、数据集和论文保持其各自条款，见 [第三方说明](THIRD_PARTY_NOTICES.md)。压缩包不包含原始数据集、论文 PDF、编译产物或访问凭据。
