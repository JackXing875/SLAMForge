// =============================================================================
// SLAMForge per-stage timing
// =============================================================================

#include "slamforge/core/timing.h"

#include <algorithm>

namespace slamforge {

void TimingStats::Add(std::string_view stage, double milliseconds) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = std::find_if(stages_.begin(), stages_.end(),
                           [stage](const StageTiming& timing) { return timing.name == stage; });
    if (it == stages_.end()) {
        stages_.push_back(StageTiming{std::string(stage)});
        it = std::prev(stages_.end());
    }
    ++it->count;
    it->total_ms += milliseconds;
    it->max_ms = std::max(it->max_ms, milliseconds);
}

std::vector<StageTiming> TimingStats::Snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stages_;
}

}  // namespace slamforge
