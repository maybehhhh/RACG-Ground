// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Yuqi Shi
// 离线批评测：GT只在Segmenter::process返回后读取，未标注帧也更新当前序列状态。
#include "cli_common.hpp"
#include <array>
#include <chrono>
#include <map>
#include <numeric>
#include <set>

namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using racg_cli::Dataset;

struct Entry { std::string sequence, frame; fs::path scan, label; bool labeled = false; };

std::vector<Entry> load_manifest(const fs::path& path, const fs::path& data_root) {
    std::ifstream stream(path);
    if (!stream) throw std::runtime_error("Cannot open manifest: " + path.string());
    const auto base = data_root.empty() ? fs::absolute(path).parent_path() : fs::absolute(data_root);
    std::vector<Entry> result;
    std::set<std::string> closed;
    std::string line, current, previous;
    std::size_t line_number = 0;
    while (std::getline(stream, line)) {
        ++line_number;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        std::istringstream row(line);
        std::vector<std::string> columns;
        std::string value;
        while (std::getline(row, value, '\t')) columns.push_back(value);
        if (columns == std::vector<std::string>{"seq", "frame", "scan", "label"} && result.empty()) continue;
        if (columns.size() != 4 || columns[0].empty() || columns[1].empty() || columns[2].empty() || columns[3].empty())
            throw std::runtime_error("Manifest needs four tab-separated fields: seq frame scan label|-; line " + std::to_string(line_number));
        Entry entry{columns[0], columns[1], columns[2], columns[3], columns[3] != "-"};
        if (!entry.scan.is_absolute()) entry.scan = (base / entry.scan).lexically_normal();
        if (entry.labeled && !entry.label.is_absolute()) entry.label = (base / entry.label).lexically_normal();
        if (entry.sequence != current) {
            if (!current.empty()) closed.insert(current);
            if (closed.count(entry.sequence)) throw std::runtime_error("A sequence reappears after another sequence: " + entry.sequence);
            current = entry.sequence; previous.clear();
        }
        if (!previous.empty() && entry.frame <= previous)
            throw std::runtime_error("Frames must increase lexicographically; use zero-padded frame IDs: " + entry.sequence + "/" + entry.frame);
        previous = entry.frame;
        result.push_back(std::move(entry));
    }
    if (!stream.eof() || result.empty()) throw std::runtime_error("Cannot read a non-empty manifest");
    return result;
}

std::vector<std::uint16_t> load_labels(const fs::path& path, Dataset dataset, std::size_t points) {
    std::vector<std::uint16_t> result;
    if (dataset == Dataset::SemanticKitti) {
        const auto raw = racg_cli::read_binary<std::uint32_t>(path);
        result.reserve(raw.size());
        for (auto value : raw) result.push_back(static_cast<std::uint16_t>(value & 0xffffu));
    } else {
        const auto raw = racg_cli::read_binary<std::uint8_t>(path);
        result.assign(raw.begin(), raw.end());
        if (std::any_of(result.begin(), result.end(), [](std::uint16_t value) { return value > 31; }))
            throw std::runtime_error("Expected raw nuScenes lidarseg IDs 0..31, not a remapped/MOS label file");
    }
    if (result.size() != points) throw std::runtime_error("GT and original scan have different point counts: " + path.string());
    return result;
}

bool is_ground(std::uint16_t value, Dataset dataset) {
    if (dataset == Dataset::NuScenes) return value >= 24 && value <= 27;
    return value == 40 || value == 44 || value == 48 || value == 49 || value == 60 || value == 72;
}

bool in_reference_roi(const racg_ground::Point& point) {
    // 60m诊断域只用于并列评分。主协议始终覆盖全部未忽略原始点，禁止以ROI替代主结果。
    const float squared_radius = point.x * point.x + point.y * point.y;
    return !(point.z < -20.f || point.z > 1.5f || squared_radius <= 1e-2f || squared_radius > 3600.f);
}

struct Protocol { const char* name; bool roi; std::set<std::uint16_t> ignore; };
std::array<Protocol, 5> protocols(Dataset dataset) {
    if (dataset == Dataset::SemanticKitti)
        return {{{"official_valid", false, {0, 1, 52, 99}}, {"official_roi60", true, {0, 1, 52, 99}},
                 {"all_valid", false, {0, 1}}, {"roi60_valid", true, {0, 1}}, {"all_labels", false, {}}}};
    const std::set<std::uint16_t> ignore16{0, 1, 5, 7, 8, 10, 11, 13, 19, 20, 29, 31};
    return {{{"all_valid", false, {0}}, {"roi60_valid", true, {0}},
             {"benchmark16_valid", false, ignore16}, {"benchmark16_roi60", true, ignore16}, {"all_labels", false, {}}}};
}

struct Confusion {
    std::uint64_t tp = 0, fp = 0, tn = 0, fn = 0, ignored = 0;
    void add(const Confusion& other) { tp += other.tp; fp += other.fp; tn += other.tn; fn += other.fn; ignored += other.ignored; }
};
struct ClassCount { std::uint64_t total = 0, pred = 0, roi_total = 0, roi_pred = 0; };
struct Scores { double precision, recall, f1; };
Scores scores(const Confusion& c) {
    return {racg_cli::percentage(c.tp, c.tp + c.fp), racg_cli::percentage(c.tp, c.tp + c.fn),
            racg_cli::percentage(2 * c.tp, 2 * c.tp + c.fp + c.fn)};
}
struct MetricMean {
    double sum = 0; std::size_t defined = 0;
    void add(double value) { if (std::isfinite(value)) { sum += value; ++defined; } }
    double mean() const { return defined ? sum / static_cast<double>(defined) : std::numeric_limits<double>::quiet_NaN(); }
};
struct ProtocolStats { Confusion counts; MetricMean precision, recall, f1; };
struct SequenceStats {
    std::size_t calls = 0, labeled = 0;
    std::uint64_t points = 0;
    std::array<ProtocolStats, 5> protocol;
    std::vector<double> core_ms, api_ms;
};
double mean(const std::vector<double>& values) {
    return values.empty() ? std::numeric_limits<double>::quiet_NaN()
                          : std::accumulate(values.begin(), values.end(), 0.0) / static_cast<double>(values.size());
}

std::string safe_component(const std::string& value) {
    // manifest场景名不是路径。拒绝路径分隔符/父目录，避免--save-predictions写出目标目录。
    if (value.empty() || value == "." || value == ".." || value.find_first_of("/\\\r\n\t") != std::string::npos)
        throw std::runtime_error("Unsafe sequence/frame component for prediction output: " + value);
    return value;
}
} // namespace

int main(int argc, char** argv) {
    try {
        fs::path manifest_path, output_prefix, data_root;
        Dataset dataset = Dataset::SemanticKitti;
        bool baseline = false, save_predictions = false, dataset_provided = false;
        int threads = 4;
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help" || arg == "-h") {
                std::cout << "Usage: racg_evaluate --manifest frames.tsv --dataset semantic_kitti|nuscenes\n"
                             "  --output-prefix results/run [--data-root DIR] [--baseline] [--threads 4]\n"
                             "  [--save-predictions]\n"
                             "Manifest: four TSV columns seq/frame/scan/label; header optional; '-' means no GT.\n"
                             "Relative input paths use the manifest directory, or --data-root when supplied.\n"
                             "Every frame runs in listed order; sequence starts reset state and run five reset warmups.\n"
                             "Core/API timings exclude input reading, GT scoring and result writing.\n"
                             "Existing output files are refused. Metrics are percentages; undefined values are blank.\n";
                return 0;
            } else if (arg == "--manifest") manifest_path = racg_cli::next_arg(i, argc, argv);
            else if (arg == "--output-prefix") output_prefix = racg_cli::next_arg(i, argc, argv);
            else if (arg == "--data-root") data_root = racg_cli::next_arg(i, argc, argv);
            else if (arg == "--dataset") { dataset = racg_cli::parse_dataset(racg_cli::next_arg(i, argc, argv)); dataset_provided = true; }
            else if (arg == "--threads") threads = racg_cli::parse_threads(racg_cli::next_arg(i, argc, argv));
            else if (arg == "--baseline") baseline = true;
            else if (arg == "--save-predictions") save_predictions = true;
            else throw std::invalid_argument("Unknown argument: " + arg);
        }
        if (manifest_path.empty() || output_prefix.empty() || !dataset_provided) throw std::invalid_argument("--manifest, --dataset and --output-prefix are required; see --help");
        const auto entries = load_manifest(manifest_path, data_root);
        const auto rules = protocols(dataset);
        const std::string prefix = output_prefix.string();
        for (const auto& suffix : {"_frames.csv", "_confusion.csv", "_class_counts.csv", "_sequences.csv"})
            if (fs::exists(prefix + suffix)) throw std::runtime_error("Refusing to overwrite output: " + prefix + suffix);
        if (save_predictions && fs::exists(prefix + "_predictions")) throw std::runtime_error("Prediction output directory already exists");
        auto frames_out = racg_cli::new_output(prefix + "_frames.csv");
        auto confusion_out = racg_cli::new_output(prefix + "_confusion.csv");
        auto classes_out = racg_cli::new_output(prefix + "_class_counts.csv");
        auto sequences_out = racg_cli::new_output(prefix + "_sequences.csv");
        frames_out << "seq,frame,labeled,points,ground_count,read_ms,core_ms,api_ms,scoring_ms\n";
        confusion_out << "seq,frame,protocol,tp,fp,tn,fn,ignored\n";
        classes_out << "seq,frame,class,pred_ground,total,roi_pred_ground,roi_total\n";
        sequences_out << "seq,protocol,calls,labeled_frames,points,tp,fp,tn,fn,ignored,precision_frame_mean,recall_frame_mean,f1_frame_mean,precision_defined_frames,recall_defined_frames,f1_defined_frames,precision_micro,recall_micro,f1_micro,core_mean_ms,core_p95_ms,api_mean_ms,api_p95_ms,api_max_ms\n";
        racg_cli::configure_threads(threads);
        racg_ground::Config config; config.enable_refinement = !baseline;
        racg_ground::Segmenter segmenter(config);
        SequenceStats stats;
        std::string current_sequence;
        auto finish_sequence = [&]() {
            if (current_sequence.empty()) return;
            for (std::size_t j = 0; j < rules.size(); ++j) {
                const auto& p = stats.protocol[j]; const auto micro = scores(p.counts);
                sequences_out << racg_cli::csv(current_sequence) << ',' << rules[j].name << ',' << stats.calls << ',' << stats.labeled << ',' << stats.points << ','
                    << p.counts.tp << ',' << p.counts.fp << ',' << p.counts.tn << ',' << p.counts.fn << ',' << p.counts.ignored << ','
                    << racg_cli::number(p.precision.mean()) << ',' << racg_cli::number(p.recall.mean()) << ',' << racg_cli::number(p.f1.mean()) << ','
                    << p.precision.defined << ',' << p.recall.defined << ',' << p.f1.defined << ','
                    << racg_cli::number(micro.precision) << ',' << racg_cli::number(micro.recall) << ',' << racg_cli::number(micro.f1) << ','
                    << mean(stats.core_ms) << ',' << racg_cli::percentile(stats.core_ms, .95) << ','
                    << mean(stats.api_ms) << ',' << racg_cli::percentile(stats.api_ms, .95) << ',' << *std::max_element(stats.api_ms.begin(), stats.api_ms.end()) << '\n';
            }
            sequences_out.flush();
            const auto& primary = stats.protocol[0];
            std::cout << "sequence=" << current_sequence << " calls=" << stats.calls << " labeled=" << stats.labeled
                      << " P=" << racg_cli::number(primary.precision.mean()) << " R=" << racg_cli::number(primary.recall.mean())
                      << " F1=" << racg_cli::number(primary.f1.mean()) << " core_mean_ms=" << mean(stats.core_ms)
                      << " api_mean_ms=" << mean(stats.api_ms) << '\n';
        };
        for (std::size_t index = 0; index < entries.size(); ++index) {
            const auto& entry = entries[index];
            auto start = Clock::now();
            const auto cloud = racg_cli::load_cloud(entry.scan, dataset);
            const double read_ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
            if (entry.sequence != current_sequence) {
                finish_sequence(); current_sequence = entry.sequence; stats = SequenceStats{};
                // 每次warmup均从初始状态开始，正式首帧前再次reset，避免热身污染EMA。
                for (int warmup = 0; warmup < 5; ++warmup) { segmenter.reset(); segmenter.process(cloud); }
                segmenter.reset();
            }
            const auto result = segmenter.process(cloud);
            racg_cli::validate_result(result, cloud->size());
            ++stats.calls; stats.points += cloud->size();
            stats.core_ms.push_back(result.core_ms); stats.api_ms.push_back(result.api_ms);
            double scoring_ms = 0;
            if (entry.labeled) {
                // 只有本行以后才读取GT；GT无法参与点云预处理、状态更新或推理。
                start = Clock::now();
                const auto labels = load_labels(entry.label, dataset, cloud->size());
                std::array<Confusion, 5> counts{};
                std::map<std::uint16_t, ClassCount> class_counts;
                for (std::size_t i = 0; i < cloud->size(); ++i) {
                    const auto label = labels[i];
                    const bool predicted = result.ground_mask[i] != 0, truth = is_ground(label, dataset), roi = in_reference_roi((*cloud)[i]);
                    auto& c = class_counts[label]; ++c.total; c.pred += predicted; c.roi_total += roi; c.roi_pred += roi && predicted;
                    for (std::size_t j = 0; j < rules.size(); ++j) {
                        auto& v = counts[j]; const auto& rule = rules[j];
                        if (rule.ignore.count(label) || (rule.roi && !roi)) ++v.ignored;
                        else if (predicted && truth) ++v.tp;
                        else if (predicted) ++v.fp;
                        else if (truth) ++v.fn;
                        else ++v.tn;
                    }
                }
                for (std::size_t j = 0; j < rules.size(); ++j) {
                    const auto& c = counts[j];
                    if (c.tp + c.fp + c.tn + c.fn + c.ignored != cloud->size()) throw std::runtime_error("Confusion counts do not conserve original points");
                    confusion_out << racg_cli::csv(entry.sequence) << ',' << racg_cli::csv(entry.frame) << ',' << rules[j].name << ','
                                  << c.tp << ',' << c.fp << ',' << c.tn << ',' << c.fn << ',' << c.ignored << '\n';
                    auto& p = stats.protocol[j]; p.counts.add(c); const auto score = scores(c);
                    p.precision.add(score.precision); p.recall.add(score.recall); p.f1.add(score.f1);
                }
                for (const auto& item : class_counts) {
                    const auto& c = item.second;
                    classes_out << racg_cli::csv(entry.sequence) << ',' << racg_cli::csv(entry.frame) << ',' << item.first << ','
                                << c.pred << ',' << c.total << ',' << c.roi_pred << ',' << c.roi_total << '\n';
                }
                ++stats.labeled;
                scoring_ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
            }
            const auto ground_points = std::count(result.ground_mask.begin(), result.ground_mask.end(), std::uint8_t(1));
            frames_out << racg_cli::csv(entry.sequence) << ',' << racg_cli::csv(entry.frame) << ',' << entry.labeled << ','
                       << cloud->size() << ',' << ground_points << ',' << read_ms << ',' << result.core_ms << ',' << result.api_ms << ',' << scoring_ms << '\n';
            if (save_predictions)
                racg_cli::write_mask(fs::path(prefix + "_predictions") / safe_component(entry.sequence) / (safe_component(entry.frame) + ".mask.bin"), result.ground_mask);
            if ((index + 1) % 100 == 0) {
                frames_out.flush(); confusion_out.flush(); classes_out.flush();
                std::cerr << '[' << index + 1 << '/' << entries.size() << "] " << entry.sequence << '/' << entry.frame << '\n';
            }
        }
        finish_sequence();
        frames_out.close(); confusion_out.close(); classes_out.close(); sequences_out.close();
        std::cout << "Completed " << entries.size() << " calls; refinement=" << (!baseline) << " threads=" << threads << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
}
