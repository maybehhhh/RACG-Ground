// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Yuqi Shi
// 无GT单帧入口：输出每个原始点的uint8地面掩码，1=ground，0=non-ground。
#include "../tools/cli_common.hpp"

int main(int argc, char** argv) {
    try {
        std::filesystem::path input, output;
        racg_cli::Dataset dataset = racg_cli::Dataset::SemanticKitti;
        bool baseline = false;
        int threads = 4;
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help" || arg == "-h") {
                std::cout << "Usage: racg_run_bin --input scan.bin --output mask.bin\n"
                             "  [--dataset semantic_kitti|nuscenes] [--baseline] [--threads 4]\n"
                             "Input: little-endian float32 XYZI (KITTI) or XYZI+ring (nuScenes).\n"
                             "Output: original-order uint8, 1=ground and 0=non-ground; existing files are refused.\n";
                return 0;
            } else if (arg == "--input") input = racg_cli::next_arg(i, argc, argv);
            else if (arg == "--output") output = racg_cli::next_arg(i, argc, argv);
            else if (arg == "--dataset") dataset = racg_cli::parse_dataset(racg_cli::next_arg(i, argc, argv));
            else if (arg == "--threads") threads = racg_cli::parse_threads(racg_cli::next_arg(i, argc, argv));
            else if (arg == "--baseline") baseline = true;
            else throw std::invalid_argument("Unknown argument: " + arg);
        }
        if (input.empty() || output.empty()) throw std::invalid_argument("--input and --output are required; see --help");
        if (std::filesystem::exists(output)) throw std::runtime_error("Refusing to overwrite output: " + output.string());
        racg_cli::configure_threads(threads);
        racg_ground::Config config;
        config.enable_refinement = !baseline;
        racg_ground::Segmenter segmenter(config);
        const auto cloud = racg_cli::load_cloud(input, dataset);
        const auto result = segmenter.process(cloud);
        racg_cli::validate_result(result, cloud->size());
        racg_cli::write_mask(output, result.ground_mask);
        const auto ground = std::count(result.ground_mask.begin(), result.ground_mask.end(), std::uint8_t(1));
        std::cout << std::fixed << std::setprecision(3)
                  << "points=" << cloud->size() << " ground=" << ground
                  << " core_ms=" << result.core_ms << " api_ms=" << result.api_ms
                  << " threads=" << threads << " refinement=" << (!baseline)
                  << " output=" << output.string() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
}
