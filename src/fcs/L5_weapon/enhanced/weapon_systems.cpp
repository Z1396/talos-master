/**
 * @file weapon_systems.cpp
 * @brief L5武器层增强版系统注册实现
 *
 * 本文件实现了增强版武器系统的核心逻辑,包括:
 * - 参考轨迹采样
 * - 开火门判断
 * - 控制意图分发处理
 * - 系统注册到调度器
 *
 * 核心思想:
 * 将复杂的武器控制逻辑分解为多个小函数,每个函数职责单一,
 * 通过std::visit实现意图类型的穷尽处理。
 */

#include "L5_weapon/enhanced/weapon_systems.hpp"

#include "L4_planning/common/transform_utils.hpp"
#include "L4_planning/control_intent.hpp"
#include "L5_weapon/config.hpp"
#include "L5_weapon/enhanced/trajectory_optimizer.hpp"
#include "L5_weapon/enhanced/weapon_safety.hpp"
#include "L5_weapon/fire_control.hpp"
#include "L5_weapon/fire_decision.hpp"
#include "core/channel_topics.hpp"
#include "core/math/normalize.hpp"
#include "core/time.hpp"
#include "scheduler/scheduler.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <numbers>

namespace fcs::L5 {

namespace {
/// std::visit辅助类,用于穷尽处理variant的所有分支
template <typename... Ts>
struct overloaded : Ts... {
    using Ts::operator()...;
};
template <typename... Ts>
overloaded(Ts...) -> overloaded<Ts...>;

using ReferenceTrajectory = core::trajectory::ReferenceTrajectory;
using fcs::core::math::normalize_angle;

/// 弧度 → 度：仅用于日志显示，不参与任何控制计算
constexpr double kRadToDeg = 180.0 / std::numbers::pi;

/**
 * @brief 将时间延迟量化为离散步数
 *
 * 与trajectory_optimizer.cpp中的函数相同,用于轨迹索引对齐
 */
[[nodiscard]] int quantize_reference_age_steps(double reference_age_s, double dt_s) noexcept {
    if (!(reference_age_s > 0.0) || !(dt_s > 0.0)) {
        return 0;
    }
    return std::max(0, static_cast<int>(std::lround(reference_age_s / dt_s)));
}

/**
 * @brief 从参考轨迹中采样瞄准点(通用实现)
 *
 * 核心算法:
 * 1. 计算时间延迟对应的轨迹索引偏移
 * 2. 提取中心索引的状态(位置+速度)
 * 3. 组装为AimPoint结构
 *
 * @param trajectory 参考轨迹
 * @param trajectory_cfg 轨迹配置
 * @param trajectory_timestamp_ns 轨迹生成时间
 * @param command_timestamp_ns 当前时间
 *
 * @return 成功返回瞄准点,失败返回nullopt
 */
[[nodiscard]] std::optional<ReferenceTrajectory::AimPoint> sample_reference_trajectory(
    const ReferenceTrajectory& trajectory, const L4::ReferenceTrajectoryConfig& trajectory_cfg,
    uint64_t trajectory_timestamp_ns, uint64_t command_timestamp_ns) noexcept {
    // 检查轨迹数据有效性
    const int horizon = trajectory.horizon();
    if (horizon <= 0 || trajectory.distances.size() < static_cast<size_t>(horizon)
        || trajectory.time_of_flights.size() < static_cast<size_t>(horizon)) {
        return std::nullopt;
    }

    // 计算时间延迟
    const double reference_age_s = static_cast<double>(
                                       static_cast<int64_t>(command_timestamp_ns)
                                       - static_cast<int64_t>(trajectory_timestamp_ns))
                                 * 1e-9;

    // 将时间延迟转换为索引偏移
    const int shift_steps =
        quantize_reference_age_steps(std::max(reference_age_s, 0.0), trajectory_cfg.dt);

    // 计算采样索引
    const int start_index       = std::clamp(shift_steps, 0, horizon - 1);
    const int available_horizon = horizon - start_index;
    const int center_index =
        std::clamp(trajectory_cfg.horizon_back, 0, std::max(available_horizon - 1, 0));
    const int sample_index = start_index + center_index;

    // 提取瞄准点(应用yaw原点偏移)
    return ReferenceTrajectory::AimPoint{
        .yaw      = normalize_angle(trajectory.state(0, sample_index) + trajectory.yaw_origin),
        .pitch    = trajectory.state(2, sample_index),
        .distance = trajectory.distances[static_cast<size_t>(sample_index)],
    };
}

/**
 * @brief 应用开火门判断(核心逻辑)
 *
 * 计算当前云台姿态与目标点的误差,判断是否在射击窗口内。
 *
 * @param cmd 待处理的武器指令
 * @param fire_cfg 开火决策配置
 * @param cur_yaw 当前云台yaw角度
 * @param cur_pitch 当前云台pitch角度
 * @param target 目标瞄准点
 *
 * @return 应用开火门后的武器指令(包含fire标志和误差数据)
 *
 * @note pitch符号约定:cur_pitch取负值是因为坐标系定义不同
 */
[[nodiscard]] WeaponCommand fire_gate(
    WeaponCommand cmd, const FireDecisionConfig& fire_cfg, double cur_yaw, double cur_pitch,
    const ReferenceTrajectory::AimPoint& target) noexcept {
    // 调用开火决策函数(注意pitch符号约定)
    auto result =
        is_on_target(fire_cfg, cur_yaw, -cur_pitch, target.yaw, target.pitch, target.distance);

    // 填充开火判断结果
    cmd.fire                 = result.fire;
    cmd.yaw_error            = result.yaw_error;
    cmd.pitch_error          = result.pitch_error;
    cmd.shooting_range_yaw   = result.shooting_range_yaw;
    cmd.shooting_range_pitch = result.shooting_range_pitch;
    cmd.ref_yaw              = target.yaw;
    cmd.ref_pitch            = target.pitch;
    return cmd;
}

/**
 * @brief 构建Track指令的降级透传指令
 *
 * 当MPC优化失败时,直接使用参考轨迹的中心点作为目标。
 * 这是一个安全的降级策略,保证系统总能输出控制指令。
 *
 * @param track L4的Track指令
 * @param command_timestamp_ns 当前时间
 *
 * @return 降级后的武器指令(速度和加速度为0)
 */
[[nodiscard]] WeaponCommand
    track_fallback(const L4::TrackCommand& track, uint64_t command_timestamp_ns) noexcept {
    // 提取参考轨迹的中心瞄准点
    const auto aim = track.control_trajectory.center_aim_point();

    // 构建透传指令
    WeaponCommand cmd;
    cmd.timestamp_ns      = command_timestamp_ns;
    cmd.plan_timestamp_ns = track.timestamp_ns;
    cmd.plan_yaw          = aim.yaw;
    cmd.plan_pitch        = aim.pitch;
    cmd.plan_distance     = aim.distance;
    cmd.yaw               = aim.yaw;
    cmd.pitch             = aim.pitch;
    cmd.distance          = aim.distance;

    // 一阶前馈：取与 center_aim_point 同一时域步的角速度（rad/s）
    // state(1,k)=dyaw/dt，state(3,k)=dpitch/dt，单位与正方向同 cmd.yaw / cmd.pitch
    const int horizon = track.control_trajectory.horizon();
    if (horizon > 0) {
        int center = 0;
        for (int k = 1; k < horizon; ++k) {
            if (std::abs(track.control_trajectory.state(0, k))
                < std::abs(track.control_trajectory.state(0, center))) {
                center = k;
            }
        }
        cmd.yaw_vel   = track.control_trajectory.state(1, center);
        cmd.pitch_vel = track.control_trajectory.state(3, center);
        cmd.vel_valid = true; // 前馈角速度由参考轨迹导数给出
    }
    return cmd;
}
} // namespace

/**
 * @brief 从Track指令的fire_trajectory采样开火瞄准点
 *
 * 这是公开接口,调用内部的sample_reference_trajectory实现。
 */
std::optional<ReferenceTrajectory::AimPoint> sample_fire_trajectory(
    const L4::TrackCommand& track, const L4::ReferenceTrajectoryConfig& trajectory_cfg,
    uint64_t command_timestamp_ns) noexcept {
    return sample_reference_trajectory(
        track.fire_trajectory, trajectory_cfg, track.timestamp_ns, command_timestamp_ns);
}

/**
 * @brief 对Track指令应用开火门判断(公开接口)
 *
 * 这是公开接口,调用内部的fire_gate实现。
 */
WeaponCommand apply_track_fire_gate(
    WeaponCommand cmd, const L4::TrackCommand& track,
    const L4::ReferenceTrajectoryConfig& trajectory_cfg, const FireDecisionConfig& fire_cfg,
    double current_yaw, double current_pitch) noexcept {
    // 从fire_trajectory采样开火瞄准点
    const auto fire_target = sample_fire_trajectory(track, trajectory_cfg, cmd.timestamp_ns);

    // 如果采样失败,禁止开火
    if (!fire_target) {
        cmd.fire = false;
        return cmd;
    }

    // 应用开火门判断
    return fire_gate(cmd, fire_cfg, current_yaw, current_pitch, *fire_target);
}

/**
 * @brief 注册增强版武器系统到调度器(核心实现)
 *
 * 这是整个L5武器层的入口函数,负责:
 * 1. 初始化轨迹优化器(创建TinyMpcTrajectoryOptimizer实例)
 * 2. 将武器控制逻辑注册为fixed_rate系统(250Hz)
 * 3. 处理三种控制意图:Track、Shot、Hold
 *
 * 系统架构:
 * - 输入通道:ControlIntent(L4层的控制意图)
 * - 资源访问:CoordinateSystem(获取当前云台姿态)
 * - 输出通道:WeaponCommand(发送给硬件层)
 *
 * 工作流程(每4ms):
 * 1. 读取控制意图通道(非阻塞)
 * 2. 根据意图类型分支处理:
 *    - Track:MPC优化 → 开火门判断 → 写入武器指令
 *    - Shot:透传目标 → 开火门判断 → 写入武器指令
 *    - Hold:写入空指令(distance=-1) → 云台保持当前位置
 * 3. 错误处理:
 *    - MPC优化失败 → 使用降级透传指令
 *    - 云台姿态查询失败 → 记录错误日志

 * @brief 注册L5增强武器控制系统，注册进talos调度器
 * @param scheduler talos调度器实例
 * @param config L5层武器配置，配置会移动进入world资源
 *
 * 层级链路：
 * L4瞄准系统输出 ControlIntent（SPMC通道） → L5 enhanced_weapon_control(250Hz)
 * → 经过MPC轨迹优化、开火门判定 → WeaponCommand武器指令(SPMC输出)
 * → 下发L1硬件层，最终发给云台MCU，控制角度、开火信号
 *
 * 三种输入意图类型：
 * 1. TrackCommand：持续跟踪目标，使用MPC做预测弹道优化
 * 2. ShotCommand：单次打击指令，透传模式，不走MPC优化
 * 3. HoldCommand：保持当前云台姿态，不瞄准任何目标
 */
void register_enhanced_weapon_system(talos::Scheduler& scheduler, L5Config&& config) {
    // 步骤1:获取L4轨迹配置，从全局ECS资源读取参考弹道参数
    const auto trajectory_cfg = scheduler.world().get_res<L4::L4Config>()->reference_trajectory;

    // 步骤2:将L5配置插入资源容器，整个调度器内所有system都可以读取这份L5配置
    const bool mpc_enabled = config.mpc_weapon.enabled;
    scheduler.world().insert_resource(config);

    // 步骤3:创建轨迹优化器实例，使用shared_ptr避免大对象拷贝
    // TinyMpcTrajectoryOptimizer：MPC轨迹求解器，用于运动目标的预测弹道优化
    auto optimizer =
        std::make_shared<TinyMpcTrajectoryOptimizer>(config.mpc_weapon, trajectory_cfg);

    // 步骤4:注册武器控制系统，固定250Hz周期执行，周期4ms，控制强实时
    scheduler.add_system<talos::fixed_rate<250>>(
        "enhanced_weapon_control",
        // lambda捕获：系统私有持久状态，仅本system可以访问
        // optimizer：MPC优化器共享指针；trajectory_cfg：弹道参考配置；fire_cfg：开火判定参数
        [optimizer, trajectory_cfg, fire_cfg = config.fire_decision, mpc_enabled,
         intent_timeout_s = config.mpc_weapon.intent_timeout_s,
         trajectory_timeout_s = config.mpc_weapon.reference_age_threshold_s,
         last_intent_ns = std::make_shared<std::atomic<uint64_t>>(0),
         timeout_hold_sent = std::make_shared<std::atomic<bool>>(false)](
            // 输入SPMC通道：接收L4瞄准输出的控制意图
            talos::spmc<fcs::L4::ControlIntent, ControlIntentChannelTopic> intent_in,
            // 全局资源：fast_tf坐标变换缓存，查询云台当前姿态
            talos::res<fast_tf::CoordinateSystem> tf_buffer,
            // 输出SPMC通道：输出最终武器指令，下发给L1硬件层
            talos::spmc_mut<WeaponCommand, WeaponCommandChannelTopic> weapon_out) mutable {
            const uint64_t now = fcs::clock::now_ns();
            auto intent = intent_in.read();

            if (!intent) {
                const uint64_t last_ns = last_intent_ns->load(std::memory_order_relaxed);
                if (last_ns != 0
                    && !intent_timestamp_fresh(last_ns, now, intent_timeout_s)
                    && !timeout_hold_sent->exchange(true, std::memory_order_relaxed)) {
                    weapon_out.write(make_safe_hold_command(now, kSafetyReasonNoFreshIntent));
                }
                return;
            }

            const auto intent_timestamp = std::visit(
                [](const auto& value) { return value.timestamp_ns; }, *intent);
            if (!intent_timestamp_fresh(intent_timestamp, now, intent_timeout_s)) {
                weapon_out.write(make_safe_hold_command(
                    now, intent_timestamp == 0 ? kSafetyReasonInvalidTimestamp
                                               : kSafetyReasonStaleIntent));
                return;
            }

            last_intent_ns->store(now, std::memory_order_relaxed);
            timeout_hold_sent->store(false, std::memory_order_relaxed);

            // std::visit + overloaded：C++变体std::visit多路分发
            // ControlIntent是std::variant，可以存放 TrackCommand / ShotCommand / HoldCommand
            // 根据variant内部实际存储的类型，自动进入对应分支执行逻辑
            std::visit(
                overloaded{
                    // ==============================================
                    // 分支1：TrackCommand 持续跟踪模式（打移动装甲目标主要走这里）
                    // ==============================================
                    [&](const L4::TrackCommand& cmd) {
                        if (!intent_timestamp_fresh(
                                cmd.timestamp_ns, now, trajectory_timeout_s)) {
                            weapon_out.write(
                                make_safe_hold_command(now, kSafetyReasonStaleTrajectory));
                            return;
                        }

                        // 步骤1：生成武器指令。
                        // Daedalus 联调优先保证指令率稳定：mpc_weapon.enabled=false 时跳过 MPC，
                        // 直接使用 L4 参考轨迹中心点，避免 MPC 偶发长阻塞（统计里见过 388ms）。
                        WeaponCommand wc;
                        if (mpc_enabled) {
                            auto opt = optimizer->optimize(cmd, now);
                            wc = opt ? *opt : track_fallback(cmd, now);
                            if (!opt) {
                                wc.degradation_reason = opt.error();
                                SPDLOG_WARN("MPC optimization failed: {}", opt.error());
                            }
                        } else {
                            // 步骤2：使用降级透传指令，不跑MPC优化，直接使用L4参考轨迹中心点
                            // 降级透传指令：直接使用L4输出的目标角度，不进行MPC优化
                            wc = track_fallback(cmd, now);
                        }

                        // 步骤3：查询当前真实云台姿态（从fast_tf插值获取）
                        auto tf = L4::lookup_gimbal_transform(*tf_buffer, now);
                        if (tf) {
                            // 拿到云台欧拉角 r(roll) p(pitch俯仰) y(yaw偏航)
                            auto [r, p, y] = tf->euler_rot().rpy();
                            // 步骤4：应用【开火门fire‑gate】逻辑
                            // 判断：云台实际角度与瞄准解角度偏差是否小于阈值；角度误差大就禁止开火
                            wc = apply_track_fire_gate(wc, cmd, trajectory_cfg, fire_cfg, y, p);
                            if (!weapon_aim_finite(wc)) {
                                invalidate_for_safety(wc, kSafetyReasonInvalidAim);
                            }

                            // 开火门诊断日志：约5Hz，输出实际角误差与门限，
                            // 用于判断“移动目标打不出子弹”到底是跟踪误差还是门限太紧。
                            static uint64_t gate_diag_counter = 0;
                            if (++gate_diag_counter % 50 == 0) {
                                SPDLOG_INFO(
                                    "fire_gate fire={} yaw_err_deg={:.3f} range_yaw_deg={:.3f} "
                                    "pitch_err_deg={:.3f} range_pitch_deg={:.3f} speed={:.2f} "
                                    "horizon={:.3f} gimbal_yaw_deg={:.3f} gimbal_pitch_deg={:.3f} "
                                    "sent_yaw_deg={:.3f} sent_pitch_deg={:.3f} "
                                    "plan_yaw_deg={:.3f} plan_pitch_deg={:.3f} "
                                    "ref_yaw_deg={:.3f} ref_pitch_deg={:.3f} "
                                    "target_yaw_deg={:.3f} has_target={}",
                                    wc.fire, wc.yaw_error * kRadToDeg,
                                    wc.shooting_range_yaw * kRadToDeg,
                                    wc.pitch_error * kRadToDeg,
                                    wc.shooting_range_pitch * kRadToDeg,
                                    cmd.target_velocity.head<2>().norm(),
                                    cmd.prediction_horizon_s, y * kRadToDeg, -p * kRadToDeg,
                                    wc.yaw * kRadToDeg, -wc.pitch * kRadToDeg,
                                    wc.plan_yaw * kRadToDeg, wc.plan_pitch * kRadToDeg,
                                    wc.ref_yaw * kRadToDeg, wc.ref_pitch * kRadToDeg,
                                    cmd.target_bearing_yaw * kRadToDeg,
                                    cmd.has_target_bearing);
                            }
                        } else {
                            invalidate_for_safety(wc, kSafetyReasonTfUnavailable);
                            SPDLOG_ERROR("Gimbal transform lookup failed: {}", tf.error());
                        }

                        // 换目标/重新捕获保护：参考角跳变或指令断流时，
                        // 前 50ms 把角速度前馈强制置 0，避免云台被瞬变踢一记。
                        static uint64_t last_cmd_ns         = 0;
                        static double last_plan_yaw         = 0.0;
                        static double last_plan_distance    = 0.0;
                        static uint64_t rate_zero_until_ns  = 0;
                        if (cmd.timestamp_ns != last_cmd_ns) {
                            // 用控制轨迹中心点作为“当前参考角/距离”
                            const auto ref_aim = cmd.control_trajectory.center_aim_point();
                            const bool command_gap =
                                last_cmd_ns != 0
                                && cmd.timestamp_ns > last_cmd_ns + 100'000'000ULL;
                            const bool target_jump =
                                last_cmd_ns != 0
                                && (std::abs(normalize_angle(ref_aim.yaw - last_plan_yaw))
                                        > 0.087
                                    || std::abs(ref_aim.distance - last_plan_distance) > 1.0);
                            if (command_gap || target_jump) {
                                rate_zero_until_ns = now + 50'000'000ULL;
                            }
                            last_cmd_ns        = cmd.timestamp_ns;
                            last_plan_yaw      = ref_aim.yaw;
                            last_plan_distance = ref_aim.distance;
                        }
                        if (now < rate_zero_until_ns) {
                            wc.yaw_vel   = 0.0;
                            wc.pitch_vel = 0.0;
                        }

                        // 步骤5：把最终武器指令写入SPMC通道，输出到L1硬件层
                        weapon_out.write(wc);
                    },

                    // ==============================================
                    // 分支2：ShotCommand 单次打击指令
                    // 一般用于能量机关、LDM吊射，不需要MPC迭代优化，直接透传瞄准角度
                    // ==============================================
                    [&](const L4::ShotCommand& cmd) {
                        // 步骤1：passthrough透传接口，不跑MPC优化，直接生成武器指令
                        auto wc = optimizer->passthrough(cmd, now);

                        // 步骤2：继承上游传递过来的降级原因，用于可视化调试
                        if (cmd.degradation_reason) {
                            wc.degradation_reason = *cmd.degradation_reason;
                        }

                        // 步骤3：查询当前云台姿态
                        auto tf = L4::lookup_gimbal_transform(*tf_buffer, now);
                        if (tf) {
                            // 取出云台当前rpy欧拉角
                            auto [r, p, y] = tf->euler_rot().rpy();
                            // 组装目标点结构体，传入开火门判断函数
                            const ReferenceTrajectory::AimPoint target{
                                .yaw      = cmd.yaw,
                                .pitch    = cmd.pitch,
                                .distance = cmd.distance,
                            };
                            // 执行开火门校验，角度偏差过大关闭开火输出
                            wc = fire_gate(wc, fire_cfg, y, p, target);
                            if (!weapon_aim_finite(wc)) {
                                invalidate_for_safety(wc, kSafetyReasonInvalidAim);
                            }
                        } else {
                            invalidate_for_safety(wc, kSafetyReasonTfUnavailable);
                            SPDLOG_ERROR("Gimbal transform lookup failed: {}", tf.error());
                        }

                        // 步骤6：输出武器指令
                        weapon_out.write(wc);
                    },

                    // ==============================================
                    // 分支3：HoldCommand 保持姿态指令
                    // 没有可打击目标时进入该分支，云台维持现有角度，禁止开火
                    // ==============================================
                    [&](const L4::HoldCommand&) {
                        // 构造空武器指令
                        auto wc         = WeaponCommand{};
                        wc.timestamp_ns = now;
                        wc.distance     = -1.0; // distance=-1作为标记：无有效打击目标
                        weapon_out.write(wc);
                    },
                },
                *intent);                       // 把variant变体对象传入visit，完成类型分发
        });
}

} // namespace fcs::L5
