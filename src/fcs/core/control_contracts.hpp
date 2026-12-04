#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace fcs::L5 {

struct TrajectoryPlanSample {
    double yaw{0.0};
    double pitch{0.0};
    double distance{0.0};
    double tof{0.0};
};

struct WeaponVisualizationDebugData {
    std::vector<TrajectoryPlanSample> reference_plan;
    std::vector<TrajectoryPlanSample> optimized_plan;
    int center_index{0};
    int lookahead_index{0};
};

// L5 输出、L1 下发共同依赖的稳定控制契约。角度单位为 rad，角速度为 rad/s。
struct WeaponCommand {
    uint64_t timestamp_ns{0};
    uint64_t plan_timestamp_ns{0};

    double plan_yaw{0.0};
    double plan_pitch{0.0};
    double plan_distance{0.0};

    double yaw{0.0};
    double pitch{0.0};

    double yaw_vel{0.0};
    double pitch_vel{0.0};
    bool vel_valid{false};

    double yaw_accel{0.0};
    double pitch_accel{0.0};

    bool fire{false};
    double yaw_error{-1.0};
    double pitch_error{-1.0};
    double shooting_range_yaw{-1.0};
    double shooting_range_pitch{-1.0};
    double ref_yaw{-1.0};
    double ref_pitch{-1.0};

    double tof{0.0};
    double distance{0.0};

    std::optional<WeaponVisualizationDebugData> viz_debug;
    std::optional<std::string> degradation_reason{};
};

}  // namespace fcs::L5
