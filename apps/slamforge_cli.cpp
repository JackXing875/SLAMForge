// =============================================================================
// SLAMForge CLI — offline monocular visual SLAM
// =============================================================================
//   slamforge_cli run --config <yaml> --input <image directory | video> [options]
//
// Trajectory evaluation lives in tools/: evaluate_ate.py, evaluate_rpe.py and
// benchmark.py.
// =============================================================================

#include <CLI/CLI.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "slamforge/slamforge.h"

namespace fs = std::filesystem;

// =============================================================================
// Image / video input helpers
// =============================================================================

namespace {

fs::path executable_directory;

std::string BuildVersionDescription() {
    std::ostringstream description;
    description << "SLAMForge " << slamforge::kVersionString << " | OpenCV " << CV_VERSION
                << " | Ceres " << SLAMFORGE_CERES_VERSION;
#if defined(_MSC_VER)
    description << " | MSVC " << _MSC_VER;
#elif defined(__clang__)
    description << " | Clang " << __clang_major__ << '.' << __clang_minor__;
#elif defined(__GNUC__)
    description << " | GCC " << __GNUC__ << '.' << __GNUC_MINOR__;
#endif
    return description.str();
}

fs::path ResolveDepthModel(const std::string& requested_path) {
    if (!requested_path.empty()) {
        return fs::path(requested_path);
    }
    const std::array<fs::path, 4> candidates = {
        executable_directory / "models" / "depth_anything_v2_vits_dynamic.onnx",
        executable_directory / ".." / "share" / "slamforge" / "models" /
            "depth_anything_v2_vits_dynamic.onnx",
        fs::current_path() / "models" / "depth_anything_v2_vits_dynamic.onnx",
        fs::current_path() / "depth_anything_v2_vits_dynamic.onnx"};
    std::error_code error;
    for (const fs::path& candidate : candidates) {
        if (fs::is_regular_file(candidate, error) && !error) {
            return fs::weakly_canonical(candidate, error);
        }
        error.clear();
    }
    return {};
}

/// Resolve the binary directory even when the command was found through PATH.
/// The packaged depth model is located relative to this path.
fs::path ResolveExecutableDirectory(const char* argv0) {
    std::error_code error;
    const fs::path invocation = argv0 ? fs::path(argv0) : fs::path{};
    if (!invocation.empty() && invocation.has_parent_path()) {
        const fs::path absolute = fs::absolute(invocation, error);
        if (!error) {
            return absolute.parent_path();
        }
    }

    const char* path_value = std::getenv("PATH");
    if (path_value != nullptr && !invocation.empty()) {
#ifdef _WIN32
        constexpr char path_separator = ';';
#else
        constexpr char path_separator = ':';
#endif
        std::istringstream path_entries(path_value);
        std::string directory;
        while (std::getline(path_entries, directory, path_separator)) {
            const fs::path candidate = fs::path(directory.empty() ? "." : directory) / invocation;
            if (fs::is_regular_file(candidate, error) && !error) {
                const fs::path absolute = fs::absolute(candidate, error);
                if (!error) {
                    return absolute.parent_path();
                }
            }
            error.clear();
        }
    }

    const fs::path working_directory = fs::current_path(error);
    return error ? fs::path{} : working_directory;
}

/// Check whether a file path has a recognized video extension.
bool IsVideoFile(const std::string& path) {
    std::string ext = fs::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    return ext == ".mp4" || ext == ".avi" || ext == ".mov" || ext == ".mkv" || ext == ".m4v";
}

/// Collect and sort image paths from a directory without allowing filesystem
/// exceptions to terminate the CLI on an inaccessible input directory.
bool GetImagePaths(const std::string& dir_path, std::vector<std::string>& paths,
                   std::string& error) {
    paths.clear();
    std::error_code filesystem_error;
    if (!fs::is_directory(dir_path, filesystem_error)) {
        error = filesystem_error ? "cannot access input directory '" + dir_path +
                                       "': " + filesystem_error.message()
                                 : "input must be an image directory or video file";
        return false;
    }

    fs::directory_iterator iterator(dir_path, filesystem_error);
    const fs::directory_iterator end;
    if (filesystem_error) {
        error =
            "cannot enumerate input directory '" + dir_path + "': " + filesystem_error.message();
        return false;
    }

    while (iterator != end) {
        const fs::directory_entry entry = *iterator;
        const bool is_regular = entry.is_regular_file(filesystem_error);
        if (filesystem_error) {
            error = "cannot inspect input entry '" + entry.path().string() +
                    "': " + filesystem_error.message();
            return false;
        }
        if (!is_regular) {
            iterator.increment(filesystem_error);
            if (filesystem_error) {
                error = "cannot enumerate input directory '" + dir_path +
                        "': " + filesystem_error.message();
                return false;
            }
            continue;
        }
        std::string ext = entry.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        if (ext == ".png" || ext == ".jpg" || ext == ".jpeg" || ext == ".bmp" || ext == ".ppm") {
            paths.push_back(entry.path().string());
        }
        iterator.increment(filesystem_error);
        if (filesystem_error) {
            error = "cannot enumerate input directory '" + dir_path +
                    "': " + filesystem_error.message();
            return false;
        }
    }
    std::sort(paths.begin(), paths.end());
    return true;
}

/// Normalize timestamp units at the input boundary.  EuRoC CSV files use
/// nanoseconds, while Frame and the CLI use seconds.
double TimestampSeconds(double timestamp) {
    return std::abs(timestamp) > 1e12 ? timestamp * 1e-9 : timestamp;
}

/// Load timestamps for an image sequence.
///
/// Accepted records are either ``timestamp`` (one record per sorted image) or
/// ``timestamp filename`` / ``timestamp,filename``.  The latter supports the
/// standard TUM rgb.txt and EuRoC data.csv layouts, including relative paths.
bool LoadImageTimestamps(const std::string& path, const std::vector<std::string>& image_paths,
                         std::vector<double>& timestamps, std::string& error) {
    std::ifstream file(path);
    if (!file.is_open()) {
        error = "cannot open timestamp file '" + path + "'";
        return false;
    }

    std::vector<double> ordered_timestamps;
    std::unordered_map<std::string, double> timestamps_by_name;
    std::string line;
    int line_number = 0;

    while (std::getline(file, line)) {
        ++line_number;
        const auto first = line.find_first_not_of(" \t\r\n");
        if (first == std::string::npos || line[first] == '#') {
            continue;
        }

        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream record(line);
        std::string timestamp_token;
        std::string filename;
        if (!(record >> timestamp_token)) {
            continue;
        }

        double timestamp = 0.0;
        try {
            size_t parsed = 0;
            timestamp = std::stod(timestamp_token, &parsed);
            if (parsed != timestamp_token.size()) {
                throw std::invalid_argument("trailing characters");
            }
        } catch (const std::exception&) {
            error = "invalid timestamp at " + path + ":" + std::to_string(line_number);
            return false;
        }
        if (!std::isfinite(timestamp)) {
            error = "non-finite timestamp at " + path + ":" + std::to_string(line_number);
            return false;
        }

        timestamp = TimestampSeconds(timestamp);
        if (record >> filename) {
            timestamps_by_name[fs::path(filename).filename().string()] = timestamp;
        } else {
            ordered_timestamps.push_back(timestamp);
        }
    }

    if (!timestamps_by_name.empty()) {
        if (!ordered_timestamps.empty()) {
            error = "timestamp file mixes named and positional records: '" + path + "'";
            return false;
        }
        timestamps.reserve(image_paths.size());
        for (const auto& image_path : image_paths) {
            const auto it = timestamps_by_name.find(fs::path(image_path).filename().string());
            if (it == timestamps_by_name.end()) {
                error = "no timestamp for image '";
                error += image_path;
                error += "' in '";
                error += path;
                error += "'";
                return false;
            }
            timestamps.push_back(it->second);
        }
        return true;
    }

    if (ordered_timestamps.size() != image_paths.size()) {
        error = "timestamp count (" + std::to_string(ordered_timestamps.size()) +
                ") does not match image count (" + std::to_string(image_paths.size()) + ")";
        return false;
    }
    timestamps = std::move(ordered_timestamps);
    return true;
}

struct RunOptions {
    std::string config_path;
    std::string input_path;
    std::string output_path = "trajectory.txt";
    std::string map_output_path;
    std::string dense_output_path;
    std::string depth_model_path;
    std::string output_format;  ///< Empty: use the configuration's format.
    std::string timestamp_path;
    std::string stats_path;  ///< Optional JSON run summary with per-stage timing.
    bool print_timing = false;
    bool verbose = false;
    double fps = 30.0;
};

/// Counts reported in the run summary and the --stats file.
struct RunSummary {
    int frames = 0;
    size_t poses = 0;
    int initialization_frames = 0;
    int lost_frames = 0;
    int keyframes = 0;
    size_t map_points = 0;
    int loops_closed = 0;
    double wall_time_s = 0.0;
};

void PrintTiming(const std::vector<slamforge::StageTiming>& stages) {
    std::cout << "\n  Stage                         Calls   Total s   Mean ms    Max ms\n";
    for (const auto& stage : stages) {
        std::cout << "  " << std::left << std::setw(28) << stage.name << std::right << std::setw(7)
                  << stage.count << std::fixed << std::setprecision(2) << std::setw(10)
                  << stage.total_ms / 1000.0 << std::setw(10) << stage.MeanMs() << std::setw(10)
                  << stage.max_ms << "\n";
    }
}

/// Write the run summary and per-stage timing as JSON for benchmark scripts.
bool WriteStats(const std::string& path, const RunSummary& summary,
                const std::vector<slamforge::StageTiming>& stages) {
    std::ofstream out(path);
    if (!out) {
        return false;
    }
    out << std::setprecision(6) << std::fixed;
    out << "{\n"
        << "  \"frames\": " << summary.frames << ",\n"
        << "  \"poses\": " << summary.poses << ",\n"
        << "  \"initialization_frames\": " << summary.initialization_frames << ",\n"
        << "  \"lost_frames\": " << summary.lost_frames << ",\n"
        << "  \"keyframes\": " << summary.keyframes << ",\n"
        << "  \"map_points\": " << summary.map_points << ",\n"
        << "  \"loops_closed\": " << summary.loops_closed << ",\n"
        << "  \"wall_time_s\": " << summary.wall_time_s << ",\n"
        << "  \"timing\": [";
    for (size_t i = 0; i < stages.size(); ++i) {
        const auto& stage = stages[i];
        out << (i == 0 ? "\n" : ",\n") << "    {\"name\": \"" << stage.name
            << "\", \"count\": " << stage.count << ", \"total_ms\": " << stage.total_ms
            << ", \"mean_ms\": " << stage.MeanMs() << ", \"max_ms\": " << stage.max_ms << "}";
    }
    out << "\n  ]\n}\n";
    return static_cast<bool>(out);
}

const char* StateLabel(slamforge::tracking::TrackingState state) {
    switch (state) {
        case slamforge::tracking::TrackingState::NOT_INITIALIZED:
        case slamforge::tracking::TrackingState::INITIALIZING:
            return "INIT";
        case slamforge::tracking::TrackingState::OK:
            return "OK";
        case slamforge::tracking::TrackingState::LOST:
            return "LOST";
    }
    return "???";
}

/// Run the SLAM pipeline on an image directory or video file.
int RunSlam(const RunOptions& options) {
    // ── Load configuration ──────────────────────────────────────────────────
    const auto cfg_opt = slamforge::SystemConfig::LoadFromYAML(options.config_path);
    if (!cfg_opt) {
        std::cerr << "Error: failed to load config from " << options.config_path << "\n";
        return EXIT_FAILURE;
    }
    const slamforge::SystemConfig& cfg = *cfg_opt;

    const std::string format_name =
        options.output_format.empty() ? cfg.output_format : options.output_format;
    const auto output_format = slamforge::io::ParseTrajectoryFormat(format_name);
    if (!output_format) {
        std::cerr << "Error: unsupported output format '" << format_name
                  << "' (expected tum, kitti, or euroc)\n";
        return EXIT_FAILURE;
    }
    if (options.fps <= 0.0) {
        std::cerr << "Error: --fps must be greater than zero\n";
        return EXIT_FAILURE;
    }

    // ── Collect input ───────────────────────────────────────────────────────
    const std::string& input_path = options.input_path;
    const bool is_video = IsVideoFile(input_path);
    if (is_video && !options.timestamp_path.empty()) {
        std::cerr << "Error: --timestamps is only supported for image directories\n";
        return EXIT_FAILURE;
    }
    std::vector<std::string> image_paths;
    std::vector<double> image_timestamps;
    int total_frames = 0;
    double effective_fps = options.fps;

    cv::VideoCapture video_cap;
    if (is_video) {
        // Desktop release packages contain FFmpeg on both Linux and Windows.
        // Prefer it explicitly so Windows does not silently select MSMF and
        // feed a different color-conversion path to the feature extractor.
        if (!video_cap.open(input_path, cv::CAP_FFMPEG)) {
            video_cap.open(input_path, cv::CAP_ANY);
        }
        if (!video_cap.isOpened()) {
            std::cerr << "Error: cannot open video " << input_path << "\n";
            return EXIT_FAILURE;
        }
        total_frames = static_cast<int>(video_cap.get(cv::CAP_PROP_FRAME_COUNT));
        if (total_frames <= 0)
            total_frames = 1;  // Fallback for live streams
        const double detected_fps = video_cap.get(cv::CAP_PROP_FPS);
        if (std::isfinite(detected_fps) && detected_fps > 0.0) {
            effective_fps = detected_fps;
        }
    } else {
        std::string input_error;
        if (!GetImagePaths(input_path, image_paths, input_error)) {
            std::cerr << "Error: " << input_error << "\n";
            return EXIT_FAILURE;
        }
        if (image_paths.empty()) {
            std::cerr << "Error: no images found in " << input_path << "\n";
            return EXIT_FAILURE;
        }
        total_frames = static_cast<int>(image_paths.size());
        if (!options.timestamp_path.empty()) {
            std::string timestamp_error;
            if (!LoadImageTimestamps(options.timestamp_path, image_paths, image_timestamps,
                                     timestamp_error)) {
                std::cerr << "Error: " << timestamp_error << "\n";
                return EXIT_FAILURE;
            }
        }
    }

    // ── Print header ───────────────────────────────────────────────────────
    std::cout << BuildVersionDescription() << "\n";
    std::cout << "Config:  " << options.config_path << "\n";
    std::cout << "Input:   " << input_path << " (" << (is_video ? "video" : "images") << ", "
              << total_frames << " frames)\n";
    std::cout << "Output:  " << options.output_path << "\n";
    std::cout << "Format:  " << format_name << "\n";
    std::cout << "Camera:  " << cfg.camera.width << "x" << cfg.camera.height
              << "  fx=" << cfg.camera.fx << "\n";
    std::cout << "FPS:     " << effective_fps << "\n\n";
    if (is_video) {
        std::cout << "Decoder: " << video_cap.getBackendName() << " (OpenCV " << CV_VERSION
                  << ")\n\n";
    }
    if (!image_timestamps.empty()) {
        std::cout << "Timestamps: " << options.timestamp_path << "\n\n";
    }

    // Open the trajectory file before tracking so an unwritable path fails fast.
    std::ofstream traj_file(options.output_path);
    if (!traj_file.is_open()) {
        std::cerr << "Error: cannot open " << options.output_path << "\n";
        return EXIT_FAILURE;
    }

    // ── Start the pipeline ─────────────────────────────────────────────────
    slamforge::System slam(cfg, slamforge::ProcessingMode::kOffline);
    if (options.verbose)
        std::cout << "Local mapping thread started"
                  << (cfg.loop_closing.enabled ? "; loop closing queued for batch finalization"
                                               : "")
                  << "\n\n";

    // ── Main tracking loop ─────────────────────────────────────────────────
    int frame_count = 0;
    int lost_count = 0;
    int initialization_count = 0;
    double timestamp = 0.0;
    const double dt = 1.0 / effective_fps;
    const auto start_time = std::chrono::steady_clock::now();

    for (int i = 0;; ++i) {
        cv::Mat image;

        if (is_video) {
            if (!video_cap.read(image) || image.empty())
                break;
        } else {
            if (i >= static_cast<int>(image_paths.size()))
                break;
            const auto image_index = static_cast<size_t>(i);
            timestamp = image_timestamps.empty() ? static_cast<double>(i) * dt
                                                 : image_timestamps[image_index];
            image = cv::imread(image_paths[image_index], cv::IMREAD_COLOR);
            if (image.empty()) {
                if (options.verbose)
                    std::cerr << "Warning: cannot read " << image_paths[image_index] << "\n";
                continue;
            }
        }

        if (!slam.TrackMonocular(image, timestamp)) {
            const auto state = slam.State();
            if (state == slamforge::tracking::TrackingState::NOT_INITIALIZED ||
                state == slamforge::tracking::TrackingState::INITIALIZING) {
                ++initialization_count;
            } else {
                ++lost_count;
            }
        }

        // ── Progress indicator (stderr, overwrite line) ─────────────────
        if (frame_count % 10 == 0) {
            std::fprintf(stderr, "\rFrame %d/%d | state=%s | tracked=%d | kfs=%d", frame_count,
                         total_frames, StateLabel(slam.State()), slam.NumTrackedPoints(),
                         slam.NumKeyFrames());
        }

        if (is_video) {
            const double video_timestamp = video_cap.get(cv::CAP_PROP_POS_MSEC) / 1000.0;
            timestamp = video_timestamp > 0.0 ? video_timestamp : timestamp + dt;
        }
        frame_count++;
    }

    std::fprintf(stderr, "\n");

    // ── Stop background workers ────────────────────────────────────────────
    std::fprintf(stderr, "Finalizing map and checking loop closures...\n");
    slam.Shutdown();
    const std::chrono::duration<double> wall_time = std::chrono::steady_clock::now() - start_time;
    if (options.verbose)
        std::cout << "Background mapping/loop-closing threads stopped\n";

    // A directory can contain image-named files that OpenCV cannot decode.
    // Do not report an empty processing run as a successful SLAM result.
    if (frame_count == 0) {
        std::cerr << "Error: no readable frames were processed from " << input_path << "\n";
        return EXIT_FAILURE;
    }

    const std::vector<slamforge::StampedPose> trajectory = slam.Trajectory();
    if (!slamforge::io::WriteTrajectory(traj_file, trajectory, *output_format)) {
        std::cerr << "Error: failed to write trajectory output\n";
        return EXIT_FAILURE;
    }
    traj_file.close();

    if (!options.map_output_path.empty()) {
        const auto export_result =
            slamforge::io::ExportMapAsPly(slam.GetMap(), options.map_output_path);
        if (!export_result) {
            std::cerr << "Error: " << export_result.error << "\n";
            return EXIT_FAILURE;
        }
        if (options.verbose) {
            std::cout << "Map:     " << options.map_output_path << " (" << export_result.point_count
                      << " points)\n";
        }
    }

    slamforge::mapping::DenseReconstructionResult dense_result;
    if (!options.dense_output_path.empty()) {
        const fs::path model = ResolveDepthModel(options.depth_model_path);
        if (model.empty()) {
            std::cerr << "Error: dense reconstruction was requested, but the Depth Anything V2 "
                         "model was not found. Pass --depth-model or reinstall the desktop "
                         "package.\n";
            return EXIT_FAILURE;
        }
        if (options.verbose) {
            std::cout << "Dense reconstruction model: " << model.string() << "\n";
        }
        const slamforge::mapping::DenseMapper dense_mapper(slam.GetCamera(), cfg.dense_mapping);
        dense_result = dense_mapper.Reconstruct(
            slam.GetMap(), model, options.dense_output_path, [](int current, int total) {
                std::fprintf(stderr, "\rDense keyframe %d/%d", current, total);
                std::fflush(stderr);
            });
        std::fprintf(stderr, "\n");
        if (!dense_result) {
            std::cerr << "Error: " << dense_result.error << "\n";
            return EXIT_FAILURE;
        }
        if (options.verbose) {
            std::cout << "Dense map: " << options.dense_output_path << " ("
                      << dense_result.point_count << " fused surface points from "
                      << dense_result.calibrated_keyframes << " calibrated keyframes)\n";
        }
    }

    // ── Summary ─────────────────────────────────────────────────────────────
    std::cout << "\n══════════════════════════════════════════════\n";
    std::cout << "  Tracking complete\n";
    std::cout << "  Frames:     " << frame_count << "\n";
    std::cout << "  Poses:      " << trajectory.size() << " (" << std::fixed << std::setprecision(1)
              << 100.0 * static_cast<double>(trajectory.size()) / static_cast<double>(frame_count)
              << "%)\n";
    std::cout << "  Initialization: " << initialization_count << " frames\n";
    std::cout << "  Tracking lost: " << lost_count << " frames\n";
    std::cout << "  Keyframes:  " << slam.NumKeyFrames() << "\n";
    std::cout << "  Map points: " << slam.NumMapPoints() << "\n";
    if (cfg.loop_closing.enabled) {
        std::cout << "  Loops closed: " << slam.NumLoopsClosed() << "\n";
    }
    std::cout << "  Output:     " << options.output_path << "\n";
    if (!options.map_output_path.empty()) {
        std::cout << "  Map:        " << options.map_output_path << "\n";
    }
    if (!options.dense_output_path.empty()) {
        std::cout << "  Dense map:  " << options.dense_output_path << " ("
                  << dense_result.point_count << " points)\n";
    }
    std::cout << "  Run time:   " << std::fixed << std::setprecision(1) << wall_time.count()
              << " s (" << static_cast<double>(frame_count) / wall_time.count() << " frames/s)\n";
    std::cout << "══════════════════════════════════════════════\n";

    const std::vector<slamforge::StageTiming> timing = slam.Timing();
    if (options.print_timing) {
        PrintTiming(timing);
    }
    if (!options.stats_path.empty()) {
        RunSummary summary;
        summary.frames = frame_count;
        summary.poses = trajectory.size();
        summary.initialization_frames = initialization_count;
        summary.lost_frames = lost_count;
        summary.keyframes = slam.NumKeyFrames();
        summary.map_points = slam.NumMapPoints();
        summary.loops_closed = slam.NumLoopsClosed();
        summary.wall_time_s = wall_time.count();
        if (!WriteStats(options.stats_path, summary, timing)) {
            std::cerr << "Error: failed to write " << options.stats_path << "\n";
            return EXIT_FAILURE;
        }
    }
    return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char* argv[]) {
    executable_directory = ResolveExecutableDirectory(argc > 0 ? argv[0] : nullptr);
    CLI::App app{"SLAMForge — Monocular Visual SLAM and Dense Reconstruction"};
    app.set_version_flag("--version", BuildVersionDescription());
    app.require_subcommand(1);

    RunOptions options;
    auto* run = app.add_subcommand("run", "Run SLAM on images or video");
    run->add_option("--config", options.config_path, "YAML configuration file")
        ->required()
        ->check(CLI::ExistingFile);
    run->add_option("--input", options.input_path,
                    "Image directory or video file (.mp4/.avi/.mov/.mkv/.m4v)")
        ->required();
    run->add_option("--output", options.output_path,
                    "Output trajectory (format from config unless --output-format is set)")
        ->capture_default_str();
    run->add_option("--map-output", options.map_output_path,
                    "Optional sparse map output in ASCII PLY");
    run->add_option("--dense-output", options.dense_output_path,
                    "Optional fused dense colored surface map in ASCII PLY");
    run->add_option("--depth-model", options.depth_model_path,
                    "Depth Anything V2 Small ONNX model (auto-detected in desktop packages)");
    run->add_option("--output-format", options.output_format,
                    "Output trajectory format override (tum|kitti|euroc)")
        ->check(CLI::IsMember({"tum", "kitti", "euroc"}));
    run->add_option("--timestamps", options.timestamp_path,
                    "Timestamp file for an image sequence (TUM rgb.txt, EuRoC data.csv, or one "
                    "value per image)")
        ->check(CLI::ExistingFile);
    run->add_option("--stats", options.stats_path,
                    "Write a JSON run summary with per-stage timing (for benchmark scripts)");
    run->add_flag("--timing", options.print_timing, "Print wall time per pipeline stage");
    run->add_flag("--verbose", options.verbose, "Verbose per-frame output");
    run->add_option("--fps", options.fps, "Frame rate override for image sequences")
        ->capture_default_str();

    CLI11_PARSE(app, argc, argv);
    return RunSlam(options);
}
