# C++ API

Header: `<racg_ground/racg_ground.hpp>`  
CMake target: `racg_ground::racg_ground`  
Namespace: `racg_ground`

The public point type is `pcl::PointXYZI` and `Cloud` is `pcl::PointCloud<Point>`. Supply finite XYZ/intensity values, meters, positive Z up, and original point order.

Link through the provided CMake target, for example `target_link_libraries(your_target PRIVATE racg_ground::racg_ground)`. A native build propagates its instruction-set options to consumers to keep Eigen's alignment/ABI consistent. Do not mix a native library with consumers built using incompatible ISA settings or hand-written alignment macros. The default non-native source configuration is available for broader CPU compatibility.

## Segmenter lifecycle

```cpp
#include <racg_ground/racg_ground.hpp>

racg_ground::Result process_frame(
    racg_ground::Segmenter& segmenter,
    const racg_ground::Cloud::ConstPtr& cloud,
    bool starts_new_scene)
{
    if (starts_new_scene) {
        segmenter.reset();
    }
    return segmenter.process(cloud);
}
```

Create the segmenter once per stream, for example `racg_ground::Segmenter segmenter;`. To use the baseline alone, construct it with a `Config` whose `enable_refinement` is `false`.

| Method | Meaning |
| --- | --- |
| `Segmenter(Config config = {})` | Construct an instance with its own configuration and temporal state. |
| `process(const Cloud::ConstPtr& cloud)` | Segment one current frame and update the instance's EMA state. Returns `Result`. |
| `reset()` | Clear temporal history before a new independent scene. |
| `config() const` | Return the instance's configuration as a const reference. |

Instances are movable and non-copyable. Keep calls on a single instance sequential. Independent streams should use independent instances. The library does not set global OpenMP thread counts or CPU affinity; the application configures those resources.

## Result fields

| Field | Meaning |
| --- | --- |
| `ground` | Ground point cloud inside the preprocessing window, preserving input order. Empty when that window contains no points. |
| `non_ground` | Normally the non-ground points inside the preprocessing window, preserving input order. In the inherited empty-window case, returns the complete input. |
| `ground_mask` | Exactly one uint8 per original input point: 1 for ground, 0 otherwise. Points outside the preprocessing window remain 0. |
| `core_ms` | Full radial segmentation, optional local-plane fitting/correction, and construction of the two output point clouds. |
| `api_ms` | Input finite-value validation, the complete core, and original-index mask recovery, measured before returning the result. |

The two point clouds are normally not a partition of every original point when preprocessing excludes some inputs; the empty-window exception is described above. Use the full mask when evaluating or attaching decisions to the original scan. Timings do not include caller-side disk I/O, annotation scoring, or work/destruction after the result has returned.

## Main configuration defaults

| Field | Default | Meaning |
| --- | ---: | --- |
| `enable_refinement` | `true` | Enable the additional local-plane path. |
| `verbose` | `false` | Enable diagnostic messages. |
| `sectors` | 360 | Number of polar sectors. |
| `max_radius` | 60 m | Maximum horizontal radius. |
| `radial_resolution` | 1.5 m | Base radial bin width. |
| `min_cell_points` | 4 | Requested merge count; the inherited effective minimum is `max(5, min_cell_points)`. |
| `min_z`, `max_z` | -20 m, +1.5 m | Input height window. |
| `plane_cell_size` | 1.5 m | XY refinement cell size; the fitting neighborhood is fixed at 5-by-5 cells. |
| `plane_keep_above`, `plane_keep_below` | 0.35 m, 0.45 m | Positive/negative residual magnitudes for retaining baseline ground. |
| `plane_recover_above`, `plane_recover_below` | 0.08 m, 0.30 m | Residual bounds for limited ground recovery. |
| `plane_path_margin` | 0.15 m | Maximum recovered-point height above the radial path. |
| `plane_low_quantile` | 0.25 | Robust plane initialization quantile. |
| `plane_slope_limit` | 0.60 | Maximum norm of the fitted XY height-gradient vector. |
| `fit_outlier_above`, `fit_outlier_below` | 0.22 m, 0.45 m | Residual bounds for selecting fit observations. |

The header also exposes the inherited asymmetric-band and confidence-gate constants. Configuration changes define a new experimental condition; the reference measurements apply only to the frozen defaults used for those measurements.
