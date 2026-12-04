#include "scheduler/error_formatter.hpp"
#include "scheduler/scheduler.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;

namespace {

struct TickChannel {};

TEST(SystemExceptionTest, FixedRateExceptionStopsSchedulerAndReturnsDetails) {
    talos::Scheduler scheduler({});
    std::atomic<int> runs{0};

    scheduler.add_system<talos::fixed_rate_silent<100>>(
        "throwing_fixed_rate", [&runs]() {
            ++runs;
            throw std::runtime_error("fixed-rate boom");
        });

    ASSERT_TRUE(scheduler.build());
    auto result = scheduler.run();

    ASSERT_FALSE(result);
    EXPECT_EQ(result.error(), talos::SchedulerError::SystemException);
    EXPECT_NE(scheduler.last_system_error().find("throwing_fixed_rate"), std::string::npos);
    EXPECT_NE(scheduler.last_system_error().find("fixed-rate boom"), std::string::npos);
    EXPECT_GE(runs.load(), 1);
}

TEST(SystemExceptionTest, ComputeExceptionStopsSchedulerAndReturnsDetails) {
    talos::Scheduler scheduler({});

    scheduler.add_system<talos::fixed_rate<30>>(
        "exception_source", [](talos::spmc_mut<int, TickChannel> out) { out.write(1); });
    scheduler.add_system<talos::pool_compute>(
        "throwing_compute", [](talos::spmc<int, TickChannel> in) {
            if (in.read()) {
                throw std::runtime_error("compute boom");
            }
        });

    ASSERT_TRUE(scheduler.build());
    auto result = scheduler.run();

    ASSERT_FALSE(result);
    EXPECT_EQ(result.error(), talos::SchedulerError::SystemException);
    EXPECT_NE(scheduler.last_system_error().find("throwing_compute"), std::string::npos);
    EXPECT_NE(scheduler.last_system_error().find("compute boom"), std::string::npos);
}

TEST(SystemExceptionTest, UnknownExceptionIsCaught) {
    talos::Scheduler scheduler({});

    scheduler.add_system<talos::fixed_rate_silent<100>>(
        "unknown_exception_system", []() { throw 42; });

    ASSERT_TRUE(scheduler.build());
    auto result = scheduler.run();

    ASSERT_FALSE(result);
    EXPECT_EQ(result.error(), talos::SchedulerError::SystemException);
    EXPECT_NE(
        scheduler.last_system_error().find("unknown_exception_system"), std::string::npos);
    EXPECT_NE(scheduler.last_system_error().find("unknown exception"), std::string::npos);
}

TEST(SystemExceptionTest, NormalStopStillReturnsSuccess) {
    talos::Scheduler scheduler({});
    std::atomic<bool> started{false};

    scheduler.add_system<talos::fixed_rate_silent<100>>(
        "normal_system", [&started]() { started.store(true); });

    ASSERT_TRUE(scheduler.build());
    std::jthread runner([&scheduler]() { (void)scheduler.run(); });
    while (!started.load()) {
        std::this_thread::sleep_for(1ms);
    }

    scheduler.stop();
    runner.join();
    EXPECT_TRUE(scheduler.last_system_error().empty());
}

}  // namespace
