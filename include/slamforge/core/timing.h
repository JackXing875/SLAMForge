// =============================================================================
// SLAMForge per-stage timing
// =============================================================================

#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

namespace slamforge {

/// @brief Accumulated wall time of one pipeline stage.
struct StageTiming {
    std::string name;        ///< "component.stage", for example "tracking.local_map"
    std::int64_t count = 0;  ///< How many times the stage ran
    double total_ms = 0.0;
    double max_ms = 0.0;

    [[nodiscard]] double MeanMs() const {
        return count > 0 ? total_ms / static_cast<double>(count) : 0.0;
    }
};

/// @brief Thread-safe accumulator of per-stage wall times.
///
/// Stages are reported in the order they were first recorded.  Recording takes
/// a mutex and a short linear search, which is negligible next to any stage.
class TimingStats {
public:
    void Add(std::string_view stage, double milliseconds);
    [[nodiscard]] std::vector<StageTiming> Snapshot() const;

private:
    mutable std::mutex mutex_;
    std::vector<StageTiming> stages_;
};

/// @brief Adds the wall time of its lifetime to one stage.
///
/// @p stage must outlive the timer; pass a string literal.
class ScopedTimer {
public:
    ScopedTimer(TimingStats& stats, std::string_view stage)
        : stats_(stats), stage_(stage), start_(std::chrono::steady_clock::now()) {}
    ~ScopedTimer() {
        const std::chrono::duration<double, std::milli> elapsed =
            std::chrono::steady_clock::now() - start_;
        stats_.Add(stage_, elapsed.count());
    }

    ScopedTimer(const ScopedTimer&) = delete;
    ScopedTimer& operator=(const ScopedTimer&) = delete;
    ScopedTimer(ScopedTimer&&) = delete;
    ScopedTimer& operator=(ScopedTimer&&) = delete;

private:
    TimingStats& stats_;
    std::string_view stage_;
    std::chrono::steady_clock::time_point start_;
};

}  // namespace slamforge
