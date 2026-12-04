#include "scheduler/scheduler.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace {

TEST(DeadlineScheduleTest, LongOverrunDoesNotTriggerBurstOfHistoricalTicks) {
    talos::Scheduler scheduler({});
    std::atomic<int> runs{0};
    std::atomic<int> slow_run{0};
    std::mutex times_mutex;
    std::vector<std::chrono::steady_clock::time_point> completion_times;

    scheduler.add_system<talos::fixed_rate_silent<100>>(
        "slow_fixed_rate", [&]() {
            const int run = runs.fetch_add(1) + 1;
            if (run == 1) {
                slow_run.store(run);
                std::this_thread::sleep_for(55ms);
            }
            {
                std::lock_guard lock(times_mutex);
                completion_times.push_back(std::chrono::steady_clock::now());
            }
        });

    ASSERT_TRUE(scheduler.build());
    std::jthread runner([&scheduler] { (void)scheduler.run(); });

    for (int i = 0; i < 200 && runs.load() < 4; ++i) {
        std::this_thread::sleep_for(5ms);
    }
    scheduler.stop();
    runner.join();

    std::vector<std::chrono::steady_clock::time_point> times;
    {
        std::lock_guard lock(times_mutex);
        times = completion_times;
    }

    ASSERT_GE(times.size(), 3U);
    // 第一次约 55ms 的阻塞后，不得立即连续执行多个历史 tick。
    for (size_t i = 2; i < times.size(); ++i) {
        const auto gap = std::chrono::duration_cast<std::chrono::milliseconds>(times[i] - times[i - 1]);
        EXPECT_GE(gap.count(), 5) << "completion " << i << " ran as a catch-up burst";
    }

    const auto json = scheduler.get_stats_json();
    EXPECT_NE(json.find("deadline_misses"), std::string::npos);
    EXPECT_NE(json.find("skipped_ticks"), std::string::npos);
}

}  // namespace
