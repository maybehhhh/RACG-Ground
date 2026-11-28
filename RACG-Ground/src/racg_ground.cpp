// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Yuqi Shi
#include "racg_ground/racg_ground.hpp"
#include "legacy_core.hpp"
#include <cstring>
#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <streambuf>

namespace racg_ground {
namespace {
std::mutex diagnostic_output_mutex;
class NullBuffer final : public std::streambuf {
    int_type overflow(int_type c) override { return traits_type::not_eof(c); }
    std::streamsize xsputn(const char*, std::streamsize n) override { return n; }
};

bool same_bits(float a, float b) {
    uint32_t x, y;
    std::memcpy(&x, &a, sizeof(x));
    std::memcpy(&y, &b, sizeof(y));
    return x == y;
}

void validate(const Config& c) {
    // 防止非有限数、反向高度区间和除零参数进入网格索引与平面求解。
    const float values[]{c.max_radius,c.radial_resolution,c.min_z,c.max_z,
        c.tau_up_base,c.tau_up_sigma,c.tau_up_range_gain,c.tau_up_cap,
        c.tau_down_base,c.tau_down_sigma,c.gate_high,c.gate_low,
        c.gate_distance_from,c.gate_distance_gain,c.plane_cell_size,
        c.plane_keep_above,c.plane_keep_below,c.plane_recover_above,
        c.plane_recover_below,c.plane_path_margin,c.plane_low_quantile,
        c.plane_slope_limit,c.fit_outlier_above,c.fit_outlier_below};
    for (float v:values) if (!std::isfinite(v))
        throw std::invalid_argument("Config values must be finite");
    if (c.sectors<=0 || c.sectors>4096 || c.min_cell_points<=0 || c.max_radius<=0.1f ||
        c.radial_resolution<=0 || c.min_z>c.max_z || c.plane_cell_size<0.5f ||
        c.plane_low_quantile<0 || c.plane_low_quantile>1 ||
        c.plane_slope_limit<=0 || c.plane_keep_above<0 || c.plane_keep_below<0 ||
        c.plane_recover_above<0 || c.plane_recover_below<0 || c.plane_path_margin<0 ||
        c.fit_outlier_above<0 || c.fit_outlier_below<0)
        throw std::invalid_argument("Invalid grid, height interval or refinement configuration");
    if (!std::isfinite(c.max_radius*c.max_radius) || !std::isfinite(2.0f*c.max_radius) ||
        std::ceil(double(c.max_radius)/c.radial_resolution)>4096 ||
        std::ceil(2.0*double(c.max_radius)/c.plane_cell_size)+3>10000)
        throw std::invalid_argument("Requested grid dimensions exceed supported bounds");
}
} // namespace

struct Segmenter::Impl {
    Config config;
    detail::Params params;
    detail::EnvState state;
    NullBuffer sink;
    std::ostream quiet{&sink};
    std::ostringstream diagnostics;
    explicit Impl(Config value):config(value) {
        validate(config);
        params.S=config.sectors;params.maxR=config.max_radius;
        params.dR=config.radial_resolution;params.Mmin=config.min_cell_points;
        params.minZ=config.min_z;params.maxZ=config.max_z;
        params.tau_up_base=config.tau_up_base;params.tau_up_sigma=config.tau_up_sigma;
        params.tau_up_range_gain=config.tau_up_range_gain;params.tau_up_cap=config.tau_up_cap;
        params.tau_dn_base=config.tau_down_base;params.tau_dn_sigma=config.tau_down_sigma;
        params.G_thr_hi=config.gate_high;params.G_thr_lo=config.gate_low;
        params.G_dist_from=config.gate_distance_from;params.G_dist_gain=config.gate_distance_gain;
    }
};

Segmenter::Segmenter(Config config):impl_(new Impl(config)) {}
Segmenter::~Segmenter()=default;
Segmenter::Segmenter(Segmenter&&) noexcept=default;
Segmenter& Segmenter::operator=(Segmenter&&) noexcept=default;
const Config& Segmenter::config() const {
    if (!impl_) throw std::logic_error("Segmenter was moved from");
    return impl_->config;
}
void Segmenter::reset() {
    if (!impl_) throw std::logic_error("Segmenter was moved from");
    impl_->state=detail::EnvState{};
}

Result Segmenter::process(const Cloud::ConstPtr& cloud) {
    using Clock=std::chrono::steady_clock;
    const auto api_begin=Clock::now();
    if (!impl_) throw std::logic_error("Segmenter was moved from");
    if (!cloud) throw std::invalid_argument("Input cloud is null");
    for (const auto& p:cloud->points) {
        if (!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||!std::isfinite(p.intensity))
            throw std::invalid_argument("Input XYZI contains NaN or infinity");
    }
    Result result;
    result.ground.reset(new Cloud);
    result.non_ground.reset(new Cloud);
    float legacy_partial_ms=0;
    // 每个实例独立维护格式状态；仅最终文本输出短暂加锁，避免修改全局流精度。
    if (impl_->config.verbose) {impl_->diagnostics.str({});impl_->diagnostics.clear();}
    std::ostream& logger=impl_->config.verbose ? static_cast<std::ostream&>(impl_->diagnostics) : impl_->quiet;
    const auto core_begin=Clock::now();
    detail::dpGroundRemove(cloud,result.ground,result.non_ground,
        impl_->params,impl_->state,impl_->config,logger,legacy_partial_ms);
    result.core_ms=std::chrono::duration<double,std::milli>(Clock::now()-core_begin).count();

    // 核心稳定压缩/输出保证ground是输入子序列；字段逐位比较以保留重复坐标。
    // 默认所有原始点为非地面，范围外点也拥有预测，不丢掉困难点的评分机会。
    result.ground_mask.assign(cloud->size(),0);
    size_t matched=0;
    for (size_t i=0;i<cloud->size()&&matched<result.ground->size();++i) {
        const auto&a=(*cloud)[i];const auto&b=(*result.ground)[matched];
        if (same_bits(a.x,b.x)&&same_bits(a.y,b.y)&&same_bits(a.z,b.z)&&same_bits(a.intensity,b.intensity)) {
            result.ground_mask[i]=1;++matched;
        }
    }
    if (matched!=result.ground->size())
        throw std::runtime_error("Ground output is not an input XYZI subsequence");
    if (impl_->config.verbose) {
        std::lock_guard<std::mutex> lock(diagnostic_output_mutex);
        std::clog << impl_->diagnostics.str();
    }
    result.api_ms=std::chrono::duration<double,std::milli>(Clock::now()-api_begin).count();
    return result;
}
} // namespace racg_ground
