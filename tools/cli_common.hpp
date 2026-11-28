// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Yuqi Shi
#pragma once

// 示例/评测CLI共用的格式适配；核心库不依赖此文件或任何语义标签。
#include <racg_ground/racg_ground.hpp>
#include <omp.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace racg_cli {
namespace fs = std::filesystem;

enum class Dataset { SemanticKitti, NuScenes };

inline Dataset parse_dataset(const std::string& value) {
    if (value == "semantic_kitti") return Dataset::SemanticKitti;
    if (value == "nuscenes") return Dataset::NuScenes;
    throw std::invalid_argument("--dataset must be semantic_kitti or nuscenes");
}

inline int parse_threads(const std::string& value) {
    if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos)
        throw std::invalid_argument("--threads must be a positive integer");
    const unsigned long long count = std::stoull(value);
    if (count == 0 || count > static_cast<unsigned long long>(std::numeric_limits<int>::max()))
        throw std::invalid_argument("--threads is outside the supported integer range");
    return static_cast<int>(count);
}

inline std::string next_arg(int& index, int argc, char** argv) {
    if (++index >= argc) throw std::invalid_argument("Missing value after " + std::string(argv[index - 1]));
    return argv[index];
}

inline void configure_threads(int threads) {
    // 线程数属于运行资源设置，不按标签或帧身份改变分类参数。
    omp_set_dynamic(0);
    omp_set_nested(0);
    omp_set_num_threads(threads);
}

inline void check_binary_platform() {
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
                  "The raw input format requires IEEE-754 float32");
    const std::uint32_t probe = 1;
    if (*reinterpret_cast<const unsigned char*>(&probe) != 1)
        throw std::runtime_error("The raw .bin readers require a little-endian host");
}

template<class T>
inline std::vector<T> read_binary(const fs::path& path) {
    std::ifstream stream(path, std::ios::binary | std::ios::ate);
    if (!stream) throw std::runtime_error("Cannot open input: " + path.string());
    const auto end = stream.tellg();
    if (end < 0 || static_cast<std::uint64_t>(end) % sizeof(T) != 0)
        throw std::runtime_error("Invalid binary length: " + path.string());
    const auto bytes = static_cast<std::uint64_t>(end);
    if (bytes > static_cast<std::uint64_t>(std::numeric_limits<std::streamsize>::max()) ||
        bytes / sizeof(T) > std::numeric_limits<std::size_t>::max())
        throw std::runtime_error("Input is too large: " + path.string());
    std::vector<T> result(static_cast<std::size_t>(bytes / sizeof(T)));
    stream.seekg(0);
    if (bytes && !stream.read(reinterpret_cast<char*>(result.data()), static_cast<std::streamsize>(bytes)))
        throw std::runtime_error("Truncated input: " + path.string());
    return result;
}

inline racg_ground::Cloud::Ptr load_cloud(const fs::path& path, Dataset dataset) {
    check_binary_platform();
    const auto raw = read_binary<float>(path);
    const std::size_t fields = dataset == Dataset::NuScenes ? 5 : 4;
    if (raw.empty() || raw.size() % fields != 0)
        throw std::runtime_error("Expected non-empty float32 x " + std::to_string(fields) + ": " + path.string());
    racg_ground::Cloud::Ptr cloud(new racg_ground::Cloud);
    cloud->resize(raw.size() / fields);
    cloud->is_dense = true;
    for (std::size_t i = 0; i < cloud->size(); ++i) {
        const float* source = raw.data() + i * fields;
        for (int j = 0; j < 4; ++j)
            if (!std::isfinite(source[j])) throw std::runtime_error("Input XYZI contains NaN/Inf: " + path.string());
        auto& point = (*cloud)[i];
        point.x = source[0]; point.y = source[1]; point.z = source[2]; point.intensity = source[3];
    }
    // 保持传感器原始XYZI；nuScenes第5列ring不输入几何算法，不旋转/平移/归一化。
    return cloud;
}

inline void validate_result(const racg_ground::Result& result, std::size_t points) {
    if (result.ground_mask.size() != points ||
        std::any_of(result.ground_mask.begin(), result.ground_mask.end(), [](std::uint8_t x) { return x > 1; }))
        throw std::runtime_error("The library returned an invalid original-order binary mask");
    if (!std::isfinite(result.core_ms) || !std::isfinite(result.api_ms) || result.core_ms < 0 || result.api_ms < 0)
        throw std::runtime_error("The library returned invalid timings");
}

inline std::ofstream new_output(const fs::path& path, bool binary = false) {
    // 默认不覆盖结果，以便重复实验使用新output-prefix保留真实历史。
    if (fs::exists(path)) throw std::runtime_error("Refusing to overwrite output: " + path.string());
    if (!path.parent_path().empty()) fs::create_directories(path.parent_path());
    std::ofstream stream(path, std::ios::out | (binary ? std::ios::binary : std::ios::openmode(0)));
    if (!stream) throw std::runtime_error("Cannot create output: " + path.string());
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream << std::fixed << std::setprecision(9);
    return stream;
}

inline void write_mask(const fs::path& path, const std::vector<std::uint8_t>& mask) {
    auto stream = new_output(path, true);
    if (!mask.empty()) stream.write(reinterpret_cast<const char*>(mask.data()), static_cast<std::streamsize>(mask.size()));
    stream.close();
}

inline std::string csv(const std::string& value) {
    if (value.find_first_of(",\"\r\n") == std::string::npos) return value;
    std::string result = "\"";
    for (char c : value) { if (c == '"') result += '"'; result += c; }
    return result + '"';
}

inline double percentage(std::uint64_t numerator, std::uint64_t denominator) {
    return denominator ? 100.0 * static_cast<double>(numerator) / static_cast<double>(denominator)
                       : std::numeric_limits<double>::quiet_NaN();
}

inline std::string number(double value) {
    if (!std::isfinite(value)) return {}; // 空单元格表示分母为0，不能假造0%或100%。
    std::ostringstream stream; stream << std::fixed << std::setprecision(9) << value; return stream.str();
}

inline double percentile(std::vector<double> values, double q) {
    if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
    std::sort(values.begin(), values.end());
    const double position = q * static_cast<double>(values.size() - 1);
    const auto lower = static_cast<std::size_t>(std::floor(position));
    const auto upper = static_cast<std::size_t>(std::ceil(position));
    return values[lower] + (values[upper] - values[lower]) * (position - lower);
}
} // namespace racg_cli
