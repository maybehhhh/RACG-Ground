# Media, attribution, and dataset terms

This repository contains project-generated LiDAR ground-segmentation comparison figures and a short demo preview. The figures identify the source dataset and the displayed scene/frame in their captions.

## Comparison figures

The six comparison figures under `assets/images/` carry a **CC BY-NC-SA 4.0** media notice in their embedded footer. When reusing these figures, retain the dataset/source attribution and the scene or sequence/frame identifiers, and provide attribution to the RACG-Ground project and its paper:

> Yuqi Shi, Weiwei Lyu, Shuanggen Jin, Haocai Huang, Zhenyu Li, and Jinling Wang. “RACG-Ground: Ring-Adaptive Confidence Gating for LiDAR Ground Segmentation.” *IEEE Robotics and Automation Letters*, 11(10), 11134–11141, 2026. https://doi.org/10.1109/LRA.2026.3723329

The CC BY-NC-SA 4.0 notice applies to the project-created visualization media as identified in the figures. It does **not** replace, extend, or relicense the terms governing the underlying datasets, point clouds, or annotations.

## Dataset attribution and restrictions

- **SemanticKITTI / KITTI:** SemanticKITTI is based on the KITTI Vision Benchmark and publishes its dataset under a Creative Commons Attribution-NonCommercial-ShareAlike license. Users must provide appropriate credit and may not use the dataset for commercial purposes. Cite both the SemanticKITTI work and the original KITTI benchmark when using the dataset. See the [official SemanticKITTI dataset and license page](https://semantic-kitti.org/dataset).
- **nuScenes / Motional:** The nuScenes figures identify the source as nuScenes / Motional. The official nuScenes site states that the dataset is available strictly for non-commercial use; commercial use requires a separate license from Motional. Users must accept and comply with the [nuScenes terms of use](https://www.nuscenes.org/terms-of-use) and cite the [nuScenes dataset paper](https://arxiv.org/abs/1903.11027). See the [official nuScenes data-format and dataset page](https://www.nuscenes.org/data-format).

No raw KITTI, SemanticKITTI, nuScenes, or nuScenes-lidarseg data or annotation files are included in this repository. Obtain those materials directly from their providers and follow the terms that apply to your own use and redistribution.

## Demo video and GIF preview

`assets/videos/nuscenes_demo.mp4` is the supplied nuScenes demonstration video. `assets/gifs/nuscenes_demo_preview.gif` is a short preview generated from that video for display in the README. Both contain dataset-derived visual content; their reuse remains subject to the applicable nuScenes terms and any rights in the project-created visualization.

`assets/gifs/kitti_demo_19_51s.gif` is a 32-second excerpt (source interval 00:19–00:51) from the supplied KITTI demonstration video, showing SemanticKITTI sequence 07. It is an optimized README preview (640 × 360, 6 fps); the original source video is not included. Its reuse remains subject to the applicable SemanticKITTI/KITTI terms and any separate rights in the project-created visualization. The MIT license for the source code does not grant additional rights to either demo media or the underlying datasets.

## License separation

- Source code and text documentation: [MIT License](LICENSE).
- Comparison figures: CC BY-NC-SA 4.0 as stated in their embedded media notice, subject to the underlying dataset terms above.
- Dataset data and annotations: governed by the original dataset providers' terms.
- nuScenes demo MP4 and derived GIF, and the SemanticKITTI/KITTI demo GIF: subject to the underlying dataset terms and any separate media rights; do not assume the code's MIT license applies to them.
