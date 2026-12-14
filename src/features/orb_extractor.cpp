// =============================================================================
// SLAMForge ORB extractor — implementation
// =============================================================================

#include "slamforge/features/orb_extractor.h"

#include <algorithm>

namespace slamforge::features {

namespace {

// cv::ORB::create(nfeatures, scaleFactor, nlevels, edgeThreshold, firstLevel,
//                 WTA_K, scoreType, patchSize, fastThreshold)
cv::Ptr<cv::ORB> CreateOrb(int num_features, const OrbConfig& config, int edge_threshold) {
    return cv::ORB::create(num_features, static_cast<float>(config.scale_factor), config.num_levels,
                           edge_threshold, 0, 2, cv::ORB::HARRIS_SCORE, config.patch_size,
                           config.min_threshold);
}

}  // namespace

OrbExtractor::OrbExtractor(const OrbConfig& config)
    : config_(config),
      scale_factors_(static_cast<size_t>(config.num_levels), 1.0F),
      detector_(CreateOrb(config.num_features * 2, config, config.min_threshold)),
      descriptor_(CreateOrb(config.num_features, config, config.ini_threshold)) {
    for (size_t level = 1; level < scale_factors_.size(); ++level) {
        scale_factors_[level] =
            scale_factors_[level - 1] * static_cast<float>(config_.scale_factor);
    }
}

int OrbExtractor::Extract(const cv::Mat& image, std::vector<cv::KeyPoint>& keypoints,
                          cv::Mat& descriptors, const cv::Mat& mask) const {
    keypoints.clear();
    descriptors.release();
    const size_t num_levels = scale_factors_.size();
    if (image.empty() || image.channels() != 1 || num_levels == 0) {
        return 0;
    }

    // Step 1: over-complete candidate detection.  Descriptors are computed
    // only for the selection in step 5.
    std::vector<cv::KeyPoint> all_keypoints;
    detector_->detect(image, all_keypoints, mask);
    if (all_keypoints.empty()) {
        return 0;
    }

    // Step 2: group candidates by pyramid level.
    std::vector<std::vector<cv::KeyPoint>> kps_by_level(num_levels);
    for (const auto& kp : all_keypoints) {
        if (kp.octave >= 0 && static_cast<size_t>(kp.octave) < num_levels) {
            kps_by_level[static_cast<size_t>(kp.octave)].push_back(kp);
        }
    }

    // Step 3: split the feature budget in proportion to each level's area.
    std::vector<int> target_per_level(num_levels, 0);
    float total_area = 0.0F;
    for (size_t level = 0; level < num_levels; ++level) {
        total_area += 1.0F / scale_factors_[level];
    }
    int assigned = 0;
    for (size_t level = 0; level < num_levels; ++level) {
        target_per_level[level] = static_cast<int>(static_cast<float>(config_.num_features) *
                                                   (1.0F / scale_factors_[level]) / total_area);
        assigned += target_per_level[level];
    }
    target_per_level[0] += config_.num_features - assigned;

    // Step 4: keep the strongest responses of every level.
    for (size_t level = 0; level < num_levels; ++level) {
        auto& level_kps = kps_by_level[level];
        const int target = std::min(target_per_level[level], static_cast<int>(level_kps.size()));
        if (target <= 0) {
            continue;
        }

        std::partial_sort(
            level_kps.begin(), level_kps.begin() + target, level_kps.end(),
            [](const cv::KeyPoint& a, const cv::KeyPoint& b) { return a.response > b.response; });
        keypoints.insert(keypoints.end(), level_kps.begin(), level_kps.begin() + target);
    }

    // Step 5: recompute descriptors for the selected keypoints.
    if (!keypoints.empty()) {
        descriptor_->compute(image, keypoints, descriptors);
    }

    return static_cast<int>(keypoints.size());
}

}  // namespace slamforge::features
