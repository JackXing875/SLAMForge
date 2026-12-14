// =============================================================================
// LoopDetector implementation
// =============================================================================

#include "slamforge/loop_closing/detector.h"

#include <opencv2/features2d.hpp>

#include <algorithm>
#include <set>
#include <vector>

#include "slamforge/core/keyframe.h"
#include "slamforge/core/map.h"

namespace slamforge::loop_closing {

namespace {

constexpr int kMaxStoredDescriptors = 600;
constexpr float kLoweRatio = 0.72F;

cv::Mat SubsampleDescriptors(const cv::Mat& descriptors) {
    if (descriptors.empty() || descriptors.rows <= kMaxStoredDescriptors) {
        return descriptors.clone();
    }

    const int stride = std::max(1, descriptors.rows / kMaxStoredDescriptors);
    cv::Mat sampled;
    for (int row = 0; row < descriptors.rows; row += stride) {
        sampled.push_back(descriptors.row(row));
    }
    return sampled;
}

/// Fraction of rows of @p query whose nearest Hamming neighbour in @p train
/// passes the Lowe ratio test.
double DescriptorSimilarity(const cv::Mat& query, const cv::Mat& train) {
    if (query.empty() || train.empty()) {
        return 0.0;
    }

    cv::BFMatcher matcher(cv::NORM_HAMMING, false);
    std::vector<std::vector<cv::DMatch>> knn_matches;
    matcher.knnMatch(query, train, knn_matches, 2);

    int good = 0;
    for (const auto& knn : knn_matches) {
        if (knn.size() == 1 ||
            (knn.size() >= 2 && knn[0].distance < kLoweRatio * knn[1].distance)) {
            ++good;
        }
    }
    return static_cast<double>(good) / static_cast<double>(query.rows);
}

bool SameCandidateRegion(FrameId lhs, FrameId rhs) {
    const uint64_t delta = lhs.id > rhs.id ? lhs.id - rhs.id : rhs.id - lhs.id;
    return delta <= 300;
}

}  // namespace

LoopDetector::LoopDetector(const LoopDetectorConfig& config) : config_(config) {}

void LoopDetector::Insert(const std::shared_ptr<KeyFrame>& kf) {
    if (!kf || kf->Descriptors().empty()) {
        return;
    }
    descriptors_[kf->Id()] = SubsampleDescriptors(kf->Descriptors());
}

std::shared_ptr<KeyFrame> LoopDetector::Detect(const std::shared_ptr<KeyFrame>& current_kf,
                                               const Map& map) {
    if (!current_kf) {
        return nullptr;
    }

    // Exhaustive descriptor matching is evaluated on every other keyframe so
    // that it does not monopolize the loop-closing worker on long videos.
    const int database_size = static_cast<int>(descriptors_.size());
    if (database_size < config_.max_recent_kfs + 2 || database_size % 2 != 0) {
        return nullptr;
    }

    const auto current_descriptors = descriptors_.find(current_kf->Id());
    if (current_descriptors == descriptors_.end()) {
        consecutive_count_ = 0;
        return nullptr;
    }

    // Recent and covisible keyframes overlap the current view by construction.
    std::set<FrameId> excluded;
    for (const auto& kf : map.GetRecentKeyFrames(config_.max_recent_kfs)) {
        if (kf) {
            excluded.insert(kf->Id());
        }
    }
    for (const KeyFrame* covisible : current_kf->GetCovisiblesByWeight(1)) {
        if (covisible) {
            excluded.insert(covisible->Id());
        }
    }

    double best_score = config_.min_similarity;
    std::shared_ptr<KeyFrame> best_kf;
    for (const auto& kf : map.GetAllKeyFrames()) {
        if (!kf || kf->IsBad() || excluded.contains(kf->Id())) {
            continue;
        }
        if (current_kf->Id().id <= kf->Id().id ||
            current_kf->Id().id - kf->Id().id <
                static_cast<uint64_t>(config_.min_frame_separation)) {
            continue;
        }
        const auto candidate_descriptors = descriptors_.find(kf->Id());
        if (candidate_descriptors == descriptors_.end()) {
            continue;
        }

        const double score =
            DescriptorSimilarity(current_descriptors->second, candidate_descriptors->second);
        if (score > best_score) {
            best_score = score;
            best_kf = kf;
        }
    }

    if (!best_kf) {
        consecutive_count_ = 0;
        return nullptr;
    }

    if (consecutive_count_ > 0 && SameCandidateRegion(best_kf->Id(), last_candidate_id_)) {
        ++consecutive_count_;
    } else {
        consecutive_count_ = 1;
        last_candidate_id_ = best_kf->Id();
    }
    return consecutive_count_ >= config_.min_consecutive ? best_kf : nullptr;
}

double LoopDetector::ScoreBetween(const std::shared_ptr<KeyFrame>& kf1,
                                  const std::shared_ptr<KeyFrame>& kf2) const {
    if (!kf1 || !kf2) {
        return 0.0;
    }

    const auto stored_1 = descriptors_.find(kf1->Id());
    const auto stored_2 = descriptors_.find(kf2->Id());
    if (stored_1 != descriptors_.end() && stored_2 != descriptors_.end()) {
        return DescriptorSimilarity(stored_1->second, stored_2->second);
    }
    return DescriptorSimilarity(kf1->Descriptors(), kf2->Descriptors());
}

}  // namespace slamforge::loop_closing
