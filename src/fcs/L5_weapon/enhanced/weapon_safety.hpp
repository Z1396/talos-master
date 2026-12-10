/**
 * @file weapon_safety.hpp
 * @brief L5 武器输出安全兜底：降级原因、指令合法性校验、安全保持指令
 *
 * 设计目标：
 * 当上游数据不可用（控制意图过期、参考轨迹过期、TF 查询失败、瞄准解非有限值）时，
 * 火控必须输出一条"绝对安全"的指令——不瞄准、不开火、不前馈，
 * 而不是继续沿用上一帧的目标角，否则云台会朝着过期目标继续转、甚至误开火。
 *
 * 安全策略（安全保持指令 make_safe_hold_command）：
 * - fire = false            禁止拨弹
 * - vel_valid = false       下位机忽略角速度前馈
 * - yaw/pitch 保持默认 0    不主动转动云台（由下位机决定是否原地保持）
 * - distance = -1           标记"无有效目标距离"，L1 会拒绝带距离的开火输出
 * - degradation_reason      记录降级原因，便于 Foxglove 定位问题
 */

#pragma once

#include "L5_weapon/fire_control.hpp"

#include <cmath>
#include <cstdint>
#include <string_view>

namespace fcs::L5 {

/// ===== 降级原因常量（写入 WeaponCommand::degradation_reason，可视化面板直接显示）=====
/// 控制意图（ControlIntent）整体过期：L4 没有在预期时间内产出新意图
inline constexpr std::string_view kSafetyReasonStaleIntent = "control intent stale";
/// 参考轨迹过期：TrackCommand 中的轨迹时间戳太旧，预测已经不再可信
inline constexpr std::string_view kSafetyReasonStaleTrajectory = "reference trajectory stale";
/// 控制意图时间戳非法：为 0 或位于明显未来（时钟异常）
inline constexpr std::string_view kSafetyReasonInvalidTimestamp = "control intent timestamp invalid";
/// 云台 TF 查询失败：拿不到当前云台姿态，无法判断是否对准
inline constexpr std::string_view kSafetyReasonTfUnavailable = "gimbal transform unavailable";
/// 瞄准解非法：角度/角速度/角加速度出现 NaN 或 Inf
inline constexpr std::string_view kSafetyReasonInvalidAim = "weapon aim non-finite or invalid";
/// 完全没有新的控制意图（通道为空，且已超过超时时间）
inline constexpr std::string_view kSafetyReasonNoFreshIntent = "no fresh control intent";

/**
 * @brief 校验武器指令的运动学字段是否全部为有限数
 *
 * 检查 yaw/pitch 角度、角速度、角加速度六项。任一为 NaN/Inf 就说明
 * 上游解算（MPC、弹道求解、坐标变换）已经发散，必须禁止输出该指令。
 *
 * @param command 待校验的武器指令
 * @return 六项全部有限返回 true
 * @note 这里只查运动学字段；fire/distance 的合法性由 L1 的 valid_weapon_output 再查一次
 */
[[nodiscard]] inline bool weapon_aim_finite(const WeaponCommand& command) noexcept {
    // std::isfinite 检查是否为有限数
    return std::isfinite(command.yaw) && std::isfinite(command.pitch)
        && std::isfinite(command.yaw_vel) && std::isfinite(command.pitch_vel)
        && std::isfinite(command.yaw_accel) && std::isfinite(command.pitch_accel);
}

/**
 * @brief 关闭指令中的所有运动输出（就地修改）
 *
 * 只清"会动"的字段：开火标志、前馈角速度、前馈角加速度。
 * 不清 target yaw/pitch——调用方可能仍希望云台停在当前角度（安全保持）。
 *
 * @param command 待处理的武器指令（就地修改）
 */
inline void disable_weapon_motion(WeaponCommand& command) noexcept {
    command.fire      = false;   // 禁止开火
    command.vel_valid = false;   // 前馈无效：下位机应按 0 处理
    command.yaw_vel   = 0.0;     // yaw 前馈清零
    command.pitch_vel = 0.0;     // pitch 前馈清零
    command.yaw_accel = 0.0;     // yaw 前馈加速度清零
    command.pitch_accel = 0.0;   // pitch 前馈加速度清零
}

/**
 * @brief 构造一条安全保持指令（异常/降级时使用）
 *
 * 该指令满足 L1 的合法输出约束：fire=false、distance=-1（表示无目标），
 * 因此即使下游误用也不会触发开火。degradation_reason 用于在 Foxglove 上
 * 直接看出这一帧为什么没有正常瞄准。
 *
 * @param now_ns 本帧时间戳（ns）
 * @param reason 降级原因（使用上面的 kSafetyReason* 常量）
 * @return 安全保持指令
 */
inline WeaponCommand make_safe_hold_command(uint64_t now_ns, std::string_view reason) {
    WeaponCommand command;
    command.timestamp_ns      = now_ns;   // 指令时间戳取当前时刻，保证下游时间校验通过
    command.plan_timestamp_ns = now_ns;   // 没有对应 L4 规划帧，用当前时刻占位
    command.distance          = -1.0;     // -1 = 无有效目标距离，L1 会拒绝带距离的开火输出
    command.degradation_reason = std::string(reason); // 记录降级原因，供可视化定位
    disable_weapon_motion(command);       // 关掉开火与前馈
    return command;
}

/**
 * @brief 把已有指令就地降级为安全状态，并附加原因
 *
 * 与 make_safe_hold_command 的区别：保留该指令原有的目标 yaw/pitch 与距离，
 * 仅关闭开火、前馈，用于"瞄准解本身没问题，但需要临时禁火"的场景
 * （例如 TF 暂时拿不到、瞄准解出现非有限值）。
 *
 * @param command 待降级的武器指令（就地修改）
 * @param reason 降级原因
 * @return 恒为 false，便于调用方写成 `if (!invalidate_for_safety(...))`
 */
inline bool invalidate_for_safety(WeaponCommand& command, std::string_view reason) {
    disable_weapon_motion(command);                   // 关闭开火与前馈
    command.degradation_reason = std::string(reason); // 记录原因
    return false;
}

/**
 * @brief 判断控制意图时间戳是否"新鲜"
 *
 * 控制意图时间戳来自统一时钟；允许少量时钟误差，但拒绝明显的未来时间和过旧数据。
 *
 * 判定规则：
 * 1. timeout_s 非正 或 时间戳为 0 → 直接判为无效（配置错误/未初始化）；
 * 2. 未来量超过 allowed_future_ns（默认 5ms）→ 判为无效（时钟跳变/数据伪造）；
 * 3. 年龄超过 timeout_s → 判为过期。
 *
 * @param intent_ns 控制意图自带的时间戳（ns）
 * @param now_ns 当前时刻（ns）
 * @param timeout_s 允许的最大数据年龄（秒）
 * @param allowed_future_ns 允许的未来偏差（ns），默认 5ms，用于容忍时钟抖动
 * @return 时间戳有效且未过期返回 true
 * @note 先转 int64_t 再作差，避免 uint64 下溢导致"未来时间"被误判为超长过期
 */
[[nodiscard]] inline bool intent_timestamp_fresh(
    uint64_t intent_ns, uint64_t now_ns, double timeout_s,
    int64_t allowed_future_ns = 5'000'000) noexcept {
    // 超时配置非法，或时间戳未初始化（0）：一律视为不新鲜
    if (!(timeout_s > 0.0) || intent_ns == 0) {
        return false;
    }

    // 先转有符号再作差：now < intent 时得到负年龄，不会被无符号下溢成巨大正数
    const int64_t age_ns = static_cast<int64_t>(now_ns) - static_cast<int64_t>(intent_ns);
    // 时间戳来自明显的未来（超过允许偏差）：拒绝
    if (age_ns < -allowed_future_ns) {
        return false;
    }

    // 换算超时阈值（秒 → 纳秒），年龄不超过阈值才算新鲜
    const auto timeout_ns = static_cast<int64_t>(timeout_s * 1e9);
    return age_ns <= timeout_ns;
}

}  // namespace fcs::L5
