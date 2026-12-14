// =============================================================================
// LoopDetector — appearance-based loop candidate detection
// =============================================================================
// Scores the current keyframe against older keyframes by ORB descriptor
// matching (Lowe ratio test) and proposes a candidate once the best match has
// stayed in the same region of the trajectory for several consecutive queries.

#pragma once

#include <opencv2/core.hpp>

#include <memory>
#include <unordered_map>

#include "slamforge/core/types.h"

namespace slamforge {

class KeyFrame;
class Map;

namespace loop_closing {

/// @brief Configuration for the LoopDetector.
struct LoopDetectorConfig {
    int min_consecutive = 3;         ///< Consecutive detections to accept a loop
    int max_recent_kfs = 20;         ///< Ignore the N most recent keyframes
    double min_similarity = 0.03;    ///< Minimum descriptor match ratio of a candidate
    int min_frame_separation = 500;  ///< Reject ordinary short-term covisibility
};

/// @brief Detects loop-closure candidates by descriptor similarity.
class LoopDetector {
public:
    explicit LoopDetector(const LoopDetectorConfig& config = {});

    /// @brief Add a keyframe to the database.
    void Insert(const std::shared_ptr<KeyFrame>& kf);

    /// @brief Query for the best loop candidate for a keyframe.
    std::shared_ptr<KeyFrame> Detect(const std::shared_ptr<KeyFrame>& current_kf, const Map& map);

    /// @brief Fraction of descriptors of @p kf1 with an unambiguous match in @p kf2.
    double ScoreBetween(const std::shared_ptr<KeyFrame>& kf1,
                        const std::shared_ptr<KeyFrame>& kf2) const;

private:
    LoopDetectorConfig config_;

    /// Subsampled descriptors of every inserted keyframe.
    std::unordered_map<FrameId, cv::Mat, FrameIdHash> descriptors_;

    // Consecutive detection tracking
    FrameId last_candidate_id_{0};
    int consecutive_count_ = 0;
};

}  // namespace loop_closing
}  // namespace slamforge
