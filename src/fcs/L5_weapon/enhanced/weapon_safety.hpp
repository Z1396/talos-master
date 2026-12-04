#pragma once

#include "L5_weapon/fire_control.hpp"

#include <cmath>
#include <cstdint>
#include <string_view>

namespace fcs::L5 {

inline constexpr std::string_view kSafetyReasonStaleIntent = "control intent stale";
inline constexpr std::string_view kSafetyReasonStaleTrajectory = "reference trajectory stale";
inline constexpr std::string_view kSafetyReasonInvalidTimestamp = "control intent timestamp invalid";
inline constexpr std::string_view kSafetyReasonTfUnavailable = "gimbal transform unavailable";
inline constexpr std::string_view kSafetyReasonInvalidAim = "weapon aim non-finite or invalid";
inline constexpr std::string_view kSafetyReasonNoFreshIntent = "no fresh control intent";

[[nodiscard]] inline bool weapon_aim_finite(const WeaponCommand& command) noexcept {
    return std::isfinite(command.yaw) && std::isfinite(command.pitch)
        && std::isfinite(command.yaw_vel) && std::isfinite(command.pitch_vel)
        && std::isfinite(command.yaw_accel) && std::isfinite(command.pitch_accel);
}

inline void disable_weapon_motion(WeaponCommand& command) noexcept {
    command.fire      = false;
    command.vel_valid = false;
    command.yaw_vel   = 0.0;
    command.pitch_vel = 0.0;
    command.yaw_accel = 0.0;
    command.pitch_accel = 0.0;
}

inline WeaponCommand make_safe_hold_command(uint64_t now_ns, std::string_view reason) {
    WeaponCommand command;
    command.timestamp_ns      = now_ns;
    command.plan_timestamp_ns = now_ns;
    command.distance          = -1.0;
    command.degradation_reason = std::string(reason);
    disable_weapon_motion(command);
    return command;
}

inline bool invalidate_for_safety(WeaponCommand& command, std::string_view reason) {
    disable_weapon_motion(command);
    command.degradation_reason = std::string(reason);
    return false;
}

// 控制意图时间戳来自统一时钟；允许少量时钟误差，但拒绝明显的未来时间和过旧数据。
[[nodiscard]] inline bool intent_timestamp_fresh(
    uint64_t intent_ns, uint64_t now_ns, double timeout_s,
    int64_t allowed_future_ns = 5'000'000) noexcept {
    if (!(timeout_s > 0.0) || intent_ns == 0) {
        return false;
    }

    const int64_t age_ns = static_cast<int64_t>(now_ns) - static_cast<int64_t>(intent_ns);
    if (age_ns < -allowed_future_ns) {
        return false;
    }

    const auto timeout_ns = static_cast<int64_t>(timeout_s * 1e9);
    return age_ns <= timeout_ns;
}

}  // namespace fcs::L5
