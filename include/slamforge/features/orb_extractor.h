// =============================================================================
// SLAMForge ORB feature extractor — multi-scale oriented FAST + BRIEF
// =============================================================================

#pragma once

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include <vector>

#include "slamforge/core/config.h"

namespace slamforge::features {

/// @brief Multi-scale ORB extraction with a per-level feature budget.
///
/// Wraps OpenCV's ORB.  Candidates are detected over-complete, the strongest
/// responses are kept on every pyramid level in proportion to the level's
/// image area, and descriptors are recomputed for the selection.
class OrbExtractor {
public:
    explicit OrbExtractor(const OrbConfig& config = {});

    /// @brief Extract ORB features from an image.
    ///
    /// @param image Input grayscale image (CV_8UC1)
    /// @param keypoints Output keypoints with octave information
    /// @param descriptors Output ORB descriptors (CV_8UC1, 32 bytes per feature)
    /// @param mask Optional mask (255 = extract, 0 = skip)
    /// @return Number of features extracted
    int Extract(const cv::Mat& image, std::vector<cv::KeyPoint>& keypoints, cv::Mat& descriptors,
                const cv::Mat& mask = cv::Mat()) const;

private:
    OrbConfig config_;
    std::vector<float> scale_factors_;  ///< Downscale factor of every pyramid level
    cv::Ptr<cv::ORB> detector_;         ///< Over-complete candidate detection
    cv::Ptr<cv::ORB> descriptor_;       ///< Descriptor computation for the selection
};

}  // namespace slamforge::features
