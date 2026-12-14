// =============================================================================
// SLAMForge System — monocular SLAM pipeline
// =============================================================================

#pragma once

#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "slamforge/core/camera.h"
#include "slamforge/core/config.h"
#include "slamforge/core/timing.h"
#include "slamforge/core/types.h"
#include "slamforge/tracking/tracker.h"

namespace slamforge {

class Map;

namespace mapping {
class LocalMapper;
}

namespace loop_closing {
class LoopClosing;
}

/// @brief How a System schedules its background workers.
enum class ProcessingMode : std::uint8_t {
    /// Reproducible batch processing.  Tracking waits for local mapping at
    /// every new keyframe and loop closure runs once, after the last frame.
    /// Construction makes OpenCV single-threaded and seeds the calling
    /// thread's OpenCV RNG, so repeated runs on the same input produce the
    /// same trajectory and map.
    kOffline,
    /// Live processing.  Local mapping and loop detection run concurrently
    /// with tracking; verified loop corrections are applied by Shutdown().
    kOnline,
};

/// @brief Monocular SLAM: tracking, local mapping and loop closing.
///
/// @code
///   const auto config = slamforge::SystemConfig::LoadFromYAML("config/euroc.yaml");
///   slamforge::System slam(*config);
///   for (const auto& [image, timestamp] : frames) {
///       slam.TrackMonocular(image, timestamp);
///   }
///   slam.Shutdown();
///   const std::vector<slamforge::StampedPose> trajectory = slam.Trajectory();
/// @endcode
///
/// A System is not thread-safe: call it from one thread at a time.  Its
/// background workers synchronize with tracking internally.
class System {
public:
    explicit System(const SystemConfig& config, ProcessingMode mode = ProcessingMode::kOffline);
    ~System();

    System(const System&) = delete;
    System& operator=(const System&) = delete;

    /// @brief Track one grayscale or BGR image.
    /// @return World-to-camera pose, or std::nullopt while initializing or lost.
    /// @throws std::logic_error after Shutdown().
    std::optional<SE3> TrackMonocular(const cv::Mat& image, double timestamp);

    /// @brief Stop the background workers and apply loop corrections.
    ///
    /// Idempotent; the destructor calls it as well.
    void Shutdown();

    /// @brief Poses of every tracked frame, in tracking order.
    ///
    /// Loop corrections are included once Shutdown() has run.
    [[nodiscard]] std::vector<StampedPose> Trajectory() const;

    [[nodiscard]] tracking::TrackingState State() const;
    [[nodiscard]] int NumTrackedPoints() const;
    [[nodiscard]] int NumKeyFrames() const;
    [[nodiscard]] std::size_t NumMapPoints() const;
    [[nodiscard]] int NumLoopsClosed() const;

    /// @brief Wall time spent in each pipeline stage so far.
    ///
    /// Stage names start with their component: "tracking.", "mapping.",
    /// "loop." or "system.".  tracking.total covers one TrackMonocular() call
    /// except system.wait_for_mapping, the time an offline System waits for
    /// local mapping at keyframes; system.finalize covers Shutdown().
    [[nodiscard]] std::vector<StageTiming> Timing() const;

    [[nodiscard]] const Map& GetMap() const;
    [[nodiscard]] const Camera& GetCamera() const { return camera_; }
    [[nodiscard]] const SystemConfig& Config() const { return config_; }

private:
    SystemConfig config_;
    ProcessingMode mode_;
    Camera camera_;

    std::unique_ptr<tracking::Tracker> tracker_;
    std::unique_ptr<mapping::LocalMapper> local_mapper_;
    std::unique_ptr<loop_closing::LoopClosing> loop_closing_;

    std::vector<StampedPose> tracked_poses_;
    TimingStats timing_;
    int synchronized_keyframes_ = 0;
    bool shut_down_ = false;
};

}  // namespace slamforge
