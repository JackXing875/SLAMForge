// =============================================================================
// LoopClosing — background loop detection with deferred correction
// =============================================================================
// Consumes the keyframes produced by tracking:
//   1. LoopDetector proposes candidates by descriptor similarity.
//   2. LoopVerifier checks each candidate geometrically (fundamental-matrix
//      RANSAC, Sim(3) RANSAC on landmark pairs, PnP).
//   3. Verified loops are buffered.  Stop() runs a final exhaustive search and
//      applies all corrections once through LoopCorrector, which distributes
//      each rigid correction along the trajectory between the loop endpoints.

#pragma once

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

#include "slamforge/core/config.h"
#include "slamforge/core/timing.h"
#include "slamforge/loop_closing/corrector.h"
#include "slamforge/loop_closing/detector.h"
#include "slamforge/loop_closing/verifier.h"

namespace slamforge {

class Camera;
class KeyFrame;
class Map;

namespace loop_closing {

/// @brief Loop closing worker — orchestrates detection, verification and correction.
///
/// Follows the same thread pattern as LocalMapper:
///   - Producer-consumer: Tracker pushes KFs to queue, LoopClosing processes
///   - Start/Stop/RequestStop lifecycle
///   - Atomic flags for state queries
class LoopClosing {
public:
    using KfQueue = std::queue<std::shared_ptr<KeyFrame>>;

    /// @param map        The shared SLAM map.
    /// @param camera     Camera model (for verification / BA).
    /// @param config     Loop closing configuration.
    LoopClosing(Map& map, const Camera& camera, const LoopClosingConfig& config);

    ~LoopClosing();

    // Non-copyable (owns thread)
    LoopClosing(const LoopClosing&) = delete;
    LoopClosing& operator=(const LoopClosing&) = delete;

    // ── Thread control ──────────────────────────────────────────────────────

    /// @brief Start the loop closing thread.
    void Start();

    /// @brief Stop and join the thread.
    void Stop();

    /// @brief Request stop (non-blocking).
    void RequestStop();

    bool IsRunning() const { return running_; }
    bool IsFinished() const { return is_finished_; }

    // ── Input ───────────────────────────────────────────────────────────────

    /// @brief Insert a new keyframe for loop detection. Thread-safe.
    /// Should be called from the Tracking thread after a KF is created.
    void InsertKeyFrame(std::shared_ptr<KeyFrame> kf);

    /// @brief Approximate queue size.
    int QueueSize() const;

    /// @brief Wall time spent in each loop-closing stage so far.
    const TimingStats& Timing() const { return timing_; }

    // ── State ───────────────────────────────────────────────────────────────

    /// @brief Number of loops closed since start.
    int NumLoopsClosed() const { return num_loops_closed_; }

    /// @brief All corrections applied by Stop(), in temporal order.
    std::vector<LoopCorrection> Corrections() const;

private:
    struct PendingLoop {
        std::shared_ptr<KeyFrame> current;
        std::shared_ptr<KeyFrame> candidate;
        VerificationResult verification;
    };

    // ── Main loop ───────────────────────────────────────────────────────────

    void Run();
    void SearchBestGlobalLoop();
    void AddPendingLoop(PendingLoop pending);
    bool ApplyCorrections();

    // ── Components ──────────────────────────────────────────────────────────

    Map& map_;
    LoopClosingConfig config_;

    LoopDetector detector_;
    LoopVerifier verifier_;
    LoopCorrector corrector_;

    mutable std::mutex correction_mutex_;
    TimingStats timing_;
    std::vector<PendingLoop> pending_loops_;
    std::vector<LoopCorrection> applied_corrections_;
    bool final_search_done_ = false;

    // ── Threading ───────────────────────────────────────────────────────────

    std::thread thread_;
    mutable std::mutex lifecycle_mutex_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    KfQueue kf_queue_;

    std::atomic<bool> running_{false};
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> is_finished_{false};

    // ── Statistics ──────────────────────────────────────────────────────────

    std::atomic<int> num_loops_closed_{0};
};

}  // namespace loop_closing
}  // namespace slamforge
