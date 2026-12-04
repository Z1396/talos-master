#include "L1_sensor/output_interface.hpp"
#include "L5_weapon/enhanced/weapon_safety.hpp"
#include "L5_weapon/enhanced/weapon_systems.hpp"
#include "core/channel_topics.hpp"
#include "core/time.hpp"
#include "scheduler/scheduler.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>

using namespace std::chrono_literals;

namespace {

using fcs::L5::WeaponCommand;

TEST(WeaponSafetyTest, RejectsZeroStaleAndFarFutureTimestamps) {
    const uint64_t now = 1'000'000'000ULL;

    EXPECT_FALSE(fcs::L5::intent_timestamp_fresh(0, now, 0.1));
    EXPECT_TRUE(fcs::L5::intent_timestamp_fresh(now - 50'000'000ULL, now, 0.1));
    EXPECT_FALSE(fcs::L5::intent_timestamp_fresh(now - 200'000'000ULL, now, 0.1));
    EXPECT_TRUE(fcs::L5::intent_timestamp_fresh(now + 1'000'000ULL, now, 0.1));
    EXPECT_FALSE(fcs::L5::intent_timestamp_fresh(now + 20'000'000ULL, now, 0.1));
    EXPECT_FALSE(fcs::L5::intent_timestamp_fresh(now, now, 0.0));
}

TEST(WeaponSafetyTest, DisableMotionClearsFireAndFeedforward) {
    WeaponCommand command;
    command.fire       = true;
    command.vel_valid  = true;
    command.yaw_vel    = 2.0;
    command.pitch_vel  = 3.0;
    command.yaw_accel  = 4.0;
    command.pitch_accel = 5.0;

    fcs::L5::disable_weapon_motion(command);

    EXPECT_FALSE(command.fire);
    EXPECT_FALSE(command.vel_valid);
    EXPECT_DOUBLE_EQ(command.yaw_vel, 0.0);
    EXPECT_DOUBLE_EQ(command.pitch_vel, 0.0);
    EXPECT_DOUBLE_EQ(command.yaw_accel, 0.0);
    EXPECT_DOUBLE_EQ(command.pitch_accel, 0.0);
}

TEST(WeaponSafetyTest, NonFiniteAimIsRejected) {
    WeaponCommand command;
    command.yaw = 0.1;
    command.pitch = 0.2;
    EXPECT_TRUE(fcs::L5::weapon_aim_finite(command));

    command.yaw = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(fcs::L5::weapon_aim_finite(command));

    command.yaw = 0.1;
    command.pitch_vel = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(fcs::L5::weapon_aim_finite(command));
}

TEST(WeaponSafetyTest, OutputGateRejectsInvalidFireAndNonFiniteMotion) {
    WeaponCommand command;
    command.distance = 3.0;
    command.fire     = true;
    EXPECT_TRUE(fcs::L1::valid_weapon_output(command));

    command.distance = -1.0;
    EXPECT_FALSE(fcs::L1::valid_weapon_output(command));

    command.distance = 3.0;
    command.yaw      = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(fcs::L1::valid_weapon_output(command));

    command.yaw = 0.0;
    command.fire = false;
    command.distance = -1.0;
    EXPECT_TRUE(fcs::L1::valid_weapon_output(command));
}

TEST(WeaponSafetyTest, SafeHoldNeverFiresAndMarksInvalidDistance) {
    const auto command = fcs::L5::make_safe_hold_command(123, "test safety hold");

    EXPECT_FALSE(command.fire);
    EXPECT_FALSE(command.vel_valid);
    EXPECT_DOUBLE_EQ(command.distance, -1.0);
    EXPECT_EQ(command.timestamp_ns, 123U);
    ASSERT_TRUE(command.degradation_reason.has_value());
    EXPECT_EQ(*command.degradation_reason, "test safety hold");
}

class WeaponSystemHarness {
public:
    WeaponSystemHarness() {
        scheduler_.world().insert_resource(fast_tf::CoordinateSystem{});
        scheduler_.world().insert_resource(fcs::L4::L4Config{});
        fcs::L5::L5Config config;
        config.mpc_weapon.enabled = false;
        fcs::L5::register_enhanced_weapon_system(scheduler_, std::move(config));

        scheduler_.add_system<talos::fixed_rate_silent<500>>(
            "test_intent_producer", [this](talos::spmc_mut<fcs::L4::ControlIntent,
                                                          fcs::ControlIntentChannelTopic> out) {
                std::lock_guard lock(mutex_);
                if (pending_) {
                    out.write(*pending_);
                    pending_.reset();
                }
            });

        scheduler_.add_system<talos::fixed_rate_silent<500>>(
            "test_command_consumer",
            [this](talos::spmc<WeaponCommand, fcs::WeaponCommandChannelTopic> in) {
                if (auto command = in.read()) {
                    std::lock_guard lock(mutex_);
                    latest_ = *command;
                }
            });

        EXPECT_TRUE(scheduler_.build());
        runner_ = std::jthread([this] { (void)scheduler_.run(); });
    }

    ~WeaponSystemHarness() {
        scheduler_.stop();
        if (runner_.joinable()) {
            runner_.join();
        }
    }

    void send(fcs::L4::ControlIntent intent) {
        std::lock_guard lock(mutex_);
        pending_ = std::move(intent);
    }

    std::optional<WeaponCommand> wait_for_command(
        std::string_view expected_reason = {}) {
        for (int i = 0; i < 200; ++i) {
            {
                std::lock_guard lock(mutex_);
                if (latest_
                    && (expected_reason.empty()
                        || (latest_->degradation_reason
                            && latest_->degradation_reason->find(expected_reason)
                                != std::string::npos))) {
                    return latest_;
                }
            }
            std::this_thread::sleep_for(2ms);
        }
        return std::nullopt;
    }

private:
    talos::Scheduler scheduler_{};
    std::jthread runner_;
    std::mutex mutex_;
    std::optional<fcs::L4::ControlIntent> pending_;
    std::optional<WeaponCommand> latest_;
};

TEST(WeaponSafetyIntegrationTest, ShotWithMissingTransformCannotFire) {
    WeaponSystemHarness harness;

    fcs::L4::ShotCommand shot;
    shot.timestamp_ns = fcs::clock::now_ns();
    shot.yaw          = 0.0;
    shot.pitch        = 0.0;
    shot.distance     = 3.0;
    harness.send(shot);

    const auto command = harness.wait_for_command();
    ASSERT_TRUE(command.has_value());
    EXPECT_FALSE(command->fire);
    ASSERT_TRUE(command->degradation_reason.has_value());
    EXPECT_NE(command->degradation_reason->find("gimbal transform unavailable"), std::string::npos);
}

TEST(WeaponSafetyIntegrationTest, StaleTrackIsRejectedBeforeTrajectoryUse) {
    WeaponSystemHarness harness;

    fcs::L4::TrackCommand track;
    track.timestamp_ns = fcs::clock::now_ns() - 50'000'000ULL;
    harness.send(std::move(track));

    const auto command = harness.wait_for_command("reference trajectory stale");
    ASSERT_TRUE(command.has_value());
    EXPECT_FALSE(command->fire);
    ASSERT_TRUE(command->degradation_reason.has_value());
    EXPECT_NE(command->degradation_reason->find("reference trajectory stale"), std::string::npos);
}

}  // namespace
