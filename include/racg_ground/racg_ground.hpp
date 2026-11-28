// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Yuqi Shi
#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <cstdint>
#include <memory>
#include <vector>

namespace racg_ground {

using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;

// 参数按米/弧度对应的原始LiDAR坐标计算；输入必须为z轴朝上的传感器坐标。
// 默认值固定为已测试的增强实现，不宣称逐式等同论文实现。
struct Config {
    bool enable_refinement = true;
    bool verbose = false;
    int sectors = 360;
    float max_radius = 60.0f;
    float radial_resolution = 1.5f;
    int min_cell_points = 4;  // 历史径向合环实际使用max(5, min_cell_points)。
    float min_z = -20.0f;
    float max_z = 1.5f;
    float tau_up_base = 0.15f;
    float tau_up_sigma = 0.85f;
    float tau_up_range_gain = 0.039f;
    float tau_up_cap = 0.39f;
    float tau_down_base = 0.30f;
    float tau_down_sigma = 1.0f;
    float gate_high = 0.72f;
    float gate_low = 0.58f;
    float gate_distance_from = 10.0f;
    float gate_distance_gain = 0.2f;
    float plane_cell_size = 1.5f;
    float plane_keep_above = 0.35f;
    float plane_keep_below = 0.45f;
    float plane_recover_above = 0.08f;
    float plane_recover_below = 0.30f;
    float plane_path_margin = 0.15f;
    float plane_low_quantile = 0.25f;
    float plane_slope_limit = 0.60f;
    float fit_outlier_above = 0.22f;
    float fit_outlier_below = 0.45f;
};

struct Result {
    // 通常ground/non_ground是原算法预过滤范围内的两个输出点云，保持原点顺序。
    // 继承边界：没有点通过预过滤时，non_ground会返回全部输入，ground为空。
    // ground_mask覆盖全部原始点；预过滤范围外为0，评分不得据此裁掉这些点。
    Cloud::Ptr ground;
    Cloud::Ptr non_ground;
    std::vector<uint8_t> ground_mask;
    // core_ms包含完整径向分割、局部拟合/校正及上述两类点云整理。
    // api_ms额外包含输入有限性检查和标签原索引恢复，不含调用者I/O和评分。
    double core_ms = 0.0;
    double api_ms = 0.0;
};

// 一个对象对应一个按时间顺序输入的序列。切换序列时调用reset()。
// 不同对象的参数、EMA和日志缓冲独立；同一对象不能同时由多个线程调用。
// OpenMP线程数由调用者配置，库不设置全局线程数或CPU亲和性。
class Segmenter {
public:
    explicit Segmenter(Config config = {});
    ~Segmenter();
    Segmenter(Segmenter&&) noexcept;
    Segmenter& operator=(Segmenter&&) noexcept;
    Segmenter(const Segmenter&) = delete;
    Segmenter& operator=(const Segmenter&) = delete;

    Result process(const Cloud::ConstPtr& cloud);
    void reset();
    const Config& config() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace racg_ground
