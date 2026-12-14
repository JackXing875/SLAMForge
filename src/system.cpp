// =============================================================================
// SLAMForge System implementation
// =============================================================================

#include "slamforge/system.h"

#include <opencv2/core/utility.hpp>

#include <stdexcept>
#include <utility>
#include <vector>

#include "slamforge/core/frame.h"
#include "slamforge/core/map.h"
#include "slamforge/loop_closing/corrector.h"
#include "slamforge/loop_closing/loop_closing.h"
#include "slamforge/mapping/local_mapper.h"

namespace slamforge {

System::System(const SystemConfig& config, ProcessingMode mode)
    : config_(config), mode_(mode), camera_(config_.camera) {
    if (mode_ == ProcessingMode::kOffline) {
        // ORB, RANSAC and optical-flow reductions must produce the same map
        // for the same input on repeated runs.
        cv::setNumThreads(1);
        cv::setRNGSeed(0);
    }

    tracker_ = std::make_unique<tracking::Tracker>(camera_, config_.tracking, config_.orb);
    local_mapper_ =
        std::make_unique<mapping::LocalMapper>(tracker_->GetMap(), camera_, config_.mapping);
    tracker_->SetLocalMapper(local_mapper_.get());

    if (config_.loop_closing.enabled) {
        loop_closing_ = std::make_unique<loop_closing::LoopClosing>(tracker_->GetMap(), camera_,
                                                                    config_.loop_closing);
        tracker_->SetLoopClosing(loop_closing_.get());
    }

    local_mapper_->Start();
    if (loop_closing_ && mode_ == ProcessingMode::kOnline) {
        loop_closing_->Start();
    }
}

System::~System() {
    Shutdown();
}

std::optional<SE3> System::TrackMonocular(const cv::Mat& image, double timestamp) {
    if (shut_down_) {
        throw std::logic_error("System::TrackMonocular called after Shutdown()");
    }

    std::optional<SE3> pose = tracker_->Track(image, timestamp);

    const int keyframes = tracker_->NumKeyFrames();
    if (mode_ == ProcessingMode::kOffline && keyframes > synchronized_keyframes_) {
        // Never outrun local mapping at a keyframe boundary, and report the
        // pose refined by local bundle adjustment.
        {
            const ScopedTimer timer(timing_, "system.wait_for_mapping");
            local_mapper_->WaitUntilIdle();
        }
        synchronized_keyframes_ = keyframes;
        if (pose) {
            pose = tracker_->SynchronizeCurrentPoseFromMap();
        }
    }

    if (pose) {
        if (const Frame* frame = tracker_->CurrentFrame()) {
            tracked_poses_.push_back(StampedPose{frame->Id(), timestamp, *pose});
        }
    }
    return pose;
}

void System::Shutdown() {
    if (shut_down_) {
        return;
    }
    shut_down_ = true;
    const ScopedTimer timer(timing_, "system.finalize");

    // Drain local mapping first.  Loop correction is applied only after
    // tracking and mapping stop, so no worker changes coordinates underneath
    // the live motion model.
    local_mapper_->Stop();
    tracker_->SetLocalMapper(nullptr);
    if (loop_closing_) {
        if (mode_ == ProcessingMode::kOffline) {
            // Detect loops on the final local map so batch results do not
            // depend on mapper-versus-loop thread timing.
            loop_closing_->Start();
        }
        loop_closing_->Stop();
        tracker_->SetLoopClosing(nullptr);
    }
}

std::vector<StampedPose> System::Trajectory() const {
    // Poses are buffered so a loop correction reaches every past frame, not
    // only the keyframes that remain in the map.
    std::vector<StampedPose> trajectory = tracked_poses_;
    if (!loop_closing_) {
        return trajectory;
    }
    const auto corrections = loop_closing_->Corrections();
    for (StampedPose& stamped : trajectory) {
        for (const auto& correction : corrections) {
            stamped.Tcw = loop_closing::ApplyLoopCorrectionToPose(
                stamped.Tcw, loop_closing::InterpolateLoopCorrection(correction, stamped.frame_id));
        }
    }
    return trajectory;
}

tracking::TrackingState System::State() const {
    return tracker_->State();
}

int System::NumTrackedPoints() const {
    return tracker_->NumTrackedPoints();
}

int System::NumKeyFrames() const {
    return tracker_->NumKeyFrames();
}

std::size_t System::NumMapPoints() const {
    return tracker_->GetMap().MapPointCount();
}

int System::NumLoopsClosed() const {
    return loop_closing_ ? loop_closing_->NumLoopsClosed() : 0;
}

std::vector<StageTiming> System::Timing() const {
    std::vector<StageTiming> stages = tracker_->Timing().Snapshot();
    const auto append = [&stages](const TimingStats& stats) {
        for (StageTiming& stage : stats.Snapshot()) {
            stages.push_back(std::move(stage));
        }
    };
    append(local_mapper_->Timing());
    if (loop_closing_) {
        append(loop_closing_->Timing());
    }
    append(timing_);
    return stages;
}

const Map& System::GetMap() const {
    return tracker_->GetMap();
}

}  // namespace slamforge
