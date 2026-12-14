// Tests for per-stage timing accumulation.

#include <gtest/gtest.h>

#include <string>
#include <thread>
#include <vector>

#include "slamforge/core/timing.h"

using slamforge::ScopedTimer;
using slamforge::StageTiming;
using slamforge::TimingStats;

TEST(TimingStatsTest, AccumulatesPerStageInFirstRecordedOrder) {
    TimingStats stats;
    stats.Add("tracking.total", 4.0);
    stats.Add("mapping.local_ba", 10.0);
    stats.Add("tracking.total", 2.0);

    const std::vector<StageTiming> stages = stats.Snapshot();
    ASSERT_EQ(stages.size(), 2u);
    EXPECT_EQ(stages[0].name, "tracking.total");
    EXPECT_EQ(stages[0].count, 2);
    EXPECT_DOUBLE_EQ(stages[0].total_ms, 6.0);
    EXPECT_DOUBLE_EQ(stages[0].max_ms, 4.0);
    EXPECT_DOUBLE_EQ(stages[0].MeanMs(), 3.0);
    EXPECT_EQ(stages[1].name, "mapping.local_ba");
    EXPECT_EQ(stages[1].count, 1);
}

TEST(TimingStatsTest, EmptyStageHasZeroMean) {
    EXPECT_DOUBLE_EQ(StageTiming{}.MeanMs(), 0.0);
    EXPECT_TRUE(TimingStats{}.Snapshot().empty());
}

TEST(TimingStatsTest, ScopedTimerRecordsOneCallPerScope) {
    TimingStats stats;
    for (int i = 0; i < 3; ++i) {
        const ScopedTimer timer(stats, "stage");
    }
    const std::vector<StageTiming> stages = stats.Snapshot();
    ASSERT_EQ(stages.size(), 1u);
    EXPECT_EQ(stages[0].count, 3);
    EXPECT_GE(stages[0].total_ms, 0.0);
    EXPECT_GE(stages[0].total_ms, stages[0].max_ms);
}

TEST(TimingStatsTest, ConcurrentRecordingKeepsEveryCall) {
    TimingStats stats;
    std::vector<std::thread> threads;
    threads.reserve(4);
    for (int t = 0; t < 4; ++t) {
        threads.emplace_back([&stats, t] {
            const std::string own = "worker." + std::to_string(t);
            for (int i = 0; i < 1000; ++i) {
                stats.Add("shared", 1.0);
                stats.Add(own, 0.5);
            }
        });
    }
    for (std::thread& thread : threads) {
        thread.join();
    }
    const std::vector<StageTiming> stages = stats.Snapshot();
    ASSERT_EQ(stages.size(), 5u);
    for (const StageTiming& stage : stages) {
        EXPECT_EQ(stage.count, stage.name == "shared" ? 4000 : 1000) << stage.name;
    }
}
