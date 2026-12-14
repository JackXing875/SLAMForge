// =============================================================================
// System pipeline tests
// =============================================================================

#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "slamforge/core/frame.h"
#include "slamforge/core/map_point.h"
#include "slamforge/system.h"

using namespace slamforge;

namespace {

constexpr double kFrameInterval = 0.1;

cv::Mat MakeScene() {
    cv::Mat image(480, 640, CV_8UC1);
    cv::RNG rng(0x5a17);
    rng.fill(image, cv::RNG::UNIFORM, 0, 256);
    for (int y = 40; y < image.rows - 40; y += 80) {
        for (int x = 40; x < image.cols - 40; x += 80) {
            cv::rectangle(image, cv::Rect(x, y, 22, 22), cv::Scalar((x + y) % 256), -1);
            cv::circle(image, cv::Point(x + 35, y + 35), 8, cv::Scalar((2 * x + y) % 256), -1);
        }
    }
    return image;
}

/// A reference view followed by views shifted sideways: enough parallax for
/// two-view initialization, then small motions that tracking must follow.
std::vector<cv::Mat> MakeSequence() {
    const cv::Mat scene = MakeScene();
    std::vector<cv::Mat> frames;
    for (const double shift : {0.0, -24.0, -28.0, -32.0, -36.0, -40.0}) {
        cv::Mat view;
        const cv::Mat affine = (cv::Mat_<double>(2, 3) << 1.0, 0.0, shift, 0.0, 1.0, 0.0);
        cv::warpAffine(scene, view, affine, scene.size(), cv::INTER_NEAREST, cv::BORDER_CONSTANT,
                       cv::Scalar(0));
        frames.push_back(view);
    }
    return frames;
}

SystemConfig TestConfig() {
    SystemConfig config = SystemConfig::Default();
    config.camera = CameraConfig{};
    config.camera.width = 640;
    config.camera.height = 480;
    config.camera.fx = 500.0;
    config.camera.fy = 500.0;
    config.camera.cx = 320.0;
    config.camera.cy = 240.0;
    config.orb.num_features = 1000;
    config.tracking.min_features_for_tracking = 40;
    config.tracking.min_parallax_deg = 0.5;
    config.tracking.max_reprojection_error = 3.0;
    return config;
}

/// Run the sequence and return the number of frames that produced a pose.
int TrackAll(System& system, const std::vector<cv::Mat>& frames) {
    int poses = 0;
    for (size_t i = 0; i < frames.size(); ++i) {
        if (system.TrackMonocular(frames[i], static_cast<double>(i) * kFrameInterval)) {
            ++poses;
        }
    }
    return poses;
}

}  // namespace

class SystemTest : public ::testing::Test {
protected:
    void SetUp() override {
        Frame::ResetIdCounter();
        MapPoint::ResetIdCounter();
        frames_ = MakeSequence();
    }

    std::vector<cv::Mat> frames_;
};

TEST_F(SystemTest, TracksSequenceAndBuffersTrajectory) {
    System system(TestConfig());

    const int poses = TrackAll(system, frames_);
    system.Shutdown();

    EXPECT_GE(poses, 4);
    EXPECT_EQ(system.State(), tracking::TrackingState::OK);
    EXPECT_GE(system.NumKeyFrames(), 2);
    EXPECT_GT(system.NumMapPoints(), 0u);
    EXPECT_EQ(system.NumLoopsClosed(), 0);

    const std::vector<StampedPose> trajectory = system.Trajectory();
    ASSERT_EQ(trajectory.size(), static_cast<size_t>(poses));
    for (size_t i = 1; i < trajectory.size(); ++i) {
        EXPECT_LT(trajectory[i - 1].frame_id, trajectory[i].frame_id);
        EXPECT_LT(trajectory[i - 1].timestamp, trajectory[i].timestamp);
    }
    EXPECT_GT(trajectory.back().Tcw.translation().norm(), 1e-6);
}

TEST_F(SystemTest, ReportsStageTiming) {
    System system(TestConfig());
    TrackAll(system, frames_);
    system.Shutdown();

    const std::vector<StageTiming> stages = system.Timing();
    const auto find = [&stages](const std::string& name) -> const StageTiming* {
        for (const StageTiming& stage : stages) {
            if (stage.name == name) {
                return &stage;
            }
        }
        return nullptr;
    };
    const StageTiming* total = find("tracking.total");
    ASSERT_NE(total, nullptr);
    EXPECT_EQ(total->count, static_cast<std::int64_t>(frames_.size()));
    for (const char* name :
         {"tracking.features", "tracking.initialize", "tracking.local_map", "mapping.total",
          "mapping.local_ba", "system.wait_for_mapping", "system.finalize"}) {
        EXPECT_NE(find(name), nullptr) << name;
    }
    for (const StageTiming& stage : stages) {
        EXPECT_GT(stage.count, 0) << stage.name;
        EXPECT_GE(stage.total_ms, stage.max_ms) << stage.name;
    }
}

TEST_F(SystemTest, ShutdownIsIdempotentAndEndsTracking) {
    System system(TestConfig());
    TrackAll(system, frames_);

    system.Shutdown();
    system.Shutdown();

    EXPECT_THROW(system.TrackMonocular(frames_.front(), 10.0), std::logic_error);
}

TEST_F(SystemTest, OfflineModeIsReproducible) {
    const auto run_once = [this] {
        Frame::ResetIdCounter();
        MapPoint::ResetIdCounter();
        System system(TestConfig());
        TrackAll(system, frames_);
        system.Shutdown();
        return system.Trajectory();
    };

    const std::vector<StampedPose> first = run_once();
    const std::vector<StampedPose> second = run_once();

    ASSERT_FALSE(first.empty());
    ASSERT_EQ(first.size(), second.size());
    for (size_t i = 0; i < first.size(); ++i) {
        EXPECT_EQ(first[i].timestamp, second[i].timestamp);
        EXPECT_TRUE(first[i].Tcw.matrix() == second[i].Tcw.matrix()) << "pose " << i;
    }
}

TEST_F(SystemTest, LoopClosingWorkerShutsDownCleanly) {
    SystemConfig config = TestConfig();
    config.loop_closing.enabled = true;

    for (const ProcessingMode mode : {ProcessingMode::kOffline, ProcessingMode::kOnline}) {
        System system(config, mode);
        const int poses = TrackAll(system, frames_);
        system.Shutdown();

        EXPECT_GE(poses, 4);
        EXPECT_EQ(system.NumLoopsClosed(), 0);
        EXPECT_EQ(system.Trajectory().size(), static_cast<size_t>(poses));
    }
}
