/**
 * @file control_contracts.hpp
 * @brief L5（火控输出）与 L1（硬件下发）之间的稳定控制契约
 *
 * 数据流向：
 *   L4 瞄准/规划 → ControlIntent → L5 enhanced_weapon_control(250Hz)
 *   → WeaponCommand（本文件）→ L1 output_interface → MCU
 *
 * 坐标/符号约定（重要）：
 * - 结构体内所有角度均为上位机 TF/odom 口径，单位弧度；
 * - pitch 在下发给 MCU 时才由 output_interface 取负转换为下位机口径，
 *   因此本结构体内不要提前取负，否则云台会反着动、开火门会算错误差。
 */

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace fcs::L5 {

/**
 * @brief 参考轨迹上的单个采样点（按预测时域离散）
 *
 * 一条 ReferenceTrajectory 由若干个采样点组成，每个点对应未来某一时刻
 * 云台应指向的角度、目标距离与子弹飞行时间。
 */
struct TrajectoryPlanSample {
    double yaw{0.0};     ///< 该采样时刻的期望云台 yaw（弧度，含 yaw 原点偏移）
    double pitch{0.0};   ///< 该采样时刻的期望云台 pitch（弧度）
    double distance{0.0};///< 该采样时刻的目标距离（米）
    double tof{0.0};     ///< 子弹飞行时间 time-of-flight（秒）
};

/**
 * @brief MPC 可视化调试数据（仅用于 Foxglove 画轨迹，不参与控制）
 *
 * 参考轨迹与优化轨迹是两套时域序列：
 * - reference_plan：L4 给出的原始期望序列（优化输入）
 * - optimized_plan：MPC 平滑后的实际下发序列（优化输出）
 * 两者叠在一起即可看出 MPC 做了多少平滑/提前量。
 */
struct WeaponVisualizationDebugData {
    std::vector<TrajectoryPlanSample> reference_plan; ///< MPC 参考轨迹（优化前）
    std::vector<TrajectoryPlanSample> optimized_plan; ///< MPC 优化轨迹（优化后）
    int center_index{0};                              ///< 当前时刻在时域窗口中的下标
    int lookahead_index{0};                           ///< 前向预测终点下标
};

/**
 * @brief 武器最终执行指令（L5 → L1 下发）
 *
 * 这是火控链路唯一的输出契约：L5 把瞄准角度、前馈、开火建议、
 * 距离与诊断信息全部打包在这里，L1 只负责按协议序列化后发给 MCU。
 *
 * 单位统一：角度 rad，角速度 rad/s，角加速度 rad/s²，距离 m，时间 s。
 * 默认值 -1 的字段表示"本帧未计算"（例如没走开火门），不要当作有效误差使用。
 */
struct WeaponCommand {
    uint64_t timestamp_ns{0};      ///< 本指令生成时间戳（ns）
    uint64_t plan_timestamp_ns{0}; ///< 对应 L4 规划帧的时间戳（ns），用于对齐诊断

    /// ===== MPC 优化前的原始期望（L4 输出）=====
    double plan_yaw{0.0};      ///< 原始期望 yaw（弧度）
    double plan_pitch{0.0};    ///< 原始期望 pitch（弧度）
    double plan_distance{0.0}; ///< 原始期望目标距离（米）

    /// ===== MPC 优化后的最终下发角度（真正发给云台的值）=====
    double yaw{0.0};   ///< 最终 yaw（弧度），下发时乘以 180/π 转成度
    double pitch{0.0}; ///< 最终 pitch（弧度），下发时取负并转成度（MCU 符号相反）

    /// ===== 角速度前馈（提高运动目标跟踪响应）=====
    double yaw_vel{0.0};        ///< yaw 前馈角速度（rad/s）
    double pitch_vel{0.0};      ///< pitch 前馈角速度（rad/s）
    bool vel_valid{false};      ///< 前馈是否有效：false 时下位机应按 0 处理

    /// ===== 角加速度前馈 =====
    double yaw_accel{0.0};   ///< yaw 前馈角加速度（rad/s²）
    double pitch_accel{0.0}; ///< pitch 前馈角加速度（rad/s²）

    /// ===== 开火门判定结果（由 is_on_target 计算）=====
    bool fire{false};                      ///< 开火建议：true 才允许下位机拨弹
    double yaw_error{-1.0};                ///< 云台实测 yaw 与瞄准点的夹角误差（rad），-1=未计算
    double pitch_error{-1.0};              ///< 云台实测 pitch 与瞄准点的夹角误差（rad），-1=未计算
    double shooting_range_yaw{-1.0};       ///< 当前距离档允许的 yaw 误差容差（rad）
    double shooting_range_pitch{-1.0};     ///< 当前距离档允许的 pitch 误差容差（rad）
    double ref_yaw{-1.0};                  ///< 开火门参考点 yaw（来自 fire_trajectory，rad）
    double ref_pitch{-1.0};                ///< 开火门参考点 pitch（来自 fire_trajectory，rad）

    /// ===== 弹道信息 =====
    double tof{0.0};      ///< 子弹飞行时间（秒）
    double distance{0.0}; ///< 预测目标距离（米），同时下发给 MCU 用于弹道补偿

    /// ===== 诊断/可视化（可选，不参与控制）=====
    std::optional<WeaponVisualizationDebugData> viz_debug; ///< MPC 轨迹调试数据
    std::optional<std::string> degradation_reason{};       ///< 降级原因：MPC 失败、目标遮挡、滤波发散等
};

}  // namespace fcs::L5
