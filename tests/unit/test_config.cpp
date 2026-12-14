// =============================================================================
// Configuration loading unit tests
// =============================================================================

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "slamforge/core/config.h"

using namespace slamforge;

namespace {

std::filesystem::path WriteTempYAML(const std::string& name, const std::string& contents) {
    const auto path = std::filesystem::temp_directory_path() / name;
    std::ofstream(path) << contents;
    return path;
}

}  // namespace

TEST(ConfigTest, DefaultConfig) {
    SystemConfig cfg = SystemConfig::Default();
    EXPECT_DOUBLE_EQ(cfg.camera.fx, 718.856);
    EXPECT_DOUBLE_EQ(cfg.camera.fy, 718.856);
    EXPECT_EQ(cfg.orb.num_features, 1200);
    EXPECT_EQ(cfg.tracking.min_features_for_tracking, 50);
    EXPECT_EQ(cfg.mapping.sliding_window_size, 20);
    EXPECT_EQ(cfg.dense_mapping.max_keyframes, 96);
    EXPECT_EQ(cfg.dense_mapping.output_width, 320);
    EXPECT_GT(cfg.dense_mapping.consistency_tolerance, 0.0);
    EXPECT_FALSE(cfg.loop_closing.enabled);
    EXPECT_EQ(cfg.output_format, "tum");
}

TEST(ConfigTest, LoadFromYAML) {
    // This test requires a YAML file on disk
    // Create a temporary config
    auto cfg_opt = SystemConfig::LoadFromYAML("config/default.yaml");
    EXPECT_TRUE(cfg_opt.has_value());
    if (cfg_opt) {
        EXPECT_GT(cfg_opt->camera.width, 0);
        EXPECT_GT(cfg_opt->camera.height, 0);
        EXPECT_TRUE(cfg_opt->enable_viewer);
        EXPECT_TRUE(cfg_opt->enable_logging);
        EXPECT_EQ(cfg_opt->log_level, 2);
        EXPECT_EQ(cfg_opt->dense_mapping.max_output_points, 750000);
    }
}

TEST(ConfigTest, LoadInvalidFile) {
    auto cfg_opt = SystemConfig::LoadFromYAML("nonexistent_file.yaml");
    EXPECT_FALSE(cfg_opt.has_value());
}

TEST(ConfigTest, LoopClosingMatchRatioAcceptsDeprecatedKey) {
    const auto legacy = WriteTempYAML("slamforge_legacy_loop.yaml",
                                      "loop_closing:\n  fallback_min_match_ratio: 0.07\n");
    const auto legacy_cfg = SystemConfig::LoadFromYAML(legacy.string());
    ASSERT_TRUE(legacy_cfg.has_value());
    if (legacy_cfg) {
        EXPECT_DOUBLE_EQ(legacy_cfg->loop_closing.min_match_ratio, 0.07);
    }

    const auto both =
        WriteTempYAML("slamforge_both_loop.yaml",
                      "loop_closing:\n  fallback_min_match_ratio: 0.07\n  min_match_ratio: 0.05\n");
    const auto both_cfg = SystemConfig::LoadFromYAML(both.string());
    ASSERT_TRUE(both_cfg.has_value());
    if (both_cfg) {
        EXPECT_DOUBLE_EQ(both_cfg->loop_closing.min_match_ratio, 0.05);
    }

    std::filesystem::remove(legacy);
    std::filesystem::remove(both);
}

TEST(ConfigTest, CameraConfigDefaults) {
    CameraConfig cam;
    EXPECT_EQ(cam.width, 1241);  // KITTI default
    EXPECT_EQ(cam.height, 376);
    EXPECT_DOUBLE_EQ(cam.k1, 0.0);
    EXPECT_DOUBLE_EQ(cam.k2, 0.0);
}

TEST(ConfigTest, TrackingConfigDefaults) {
    TrackingConfig trk;
    EXPECT_EQ(trk.min_features_for_tracking, 50);
    EXPECT_EQ(trk.max_frames_between_kf, 40);
    EXPECT_GT(trk.max_reprojection_error, 0);
}
