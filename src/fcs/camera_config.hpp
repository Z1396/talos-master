// 头文件保护宏，等价#ifndef + #define，防止头文件被多次重复包含
#pragma once

// Eigen线性代数库，提供矩阵、矩阵类型（相机内参矩阵、畸变系数）
#include <Eigen/Core>
// 固定宽度整数类型 uint32_t
#include <cstdint>
// fmt格式化库，用于日志打印、对象格式化输出
#include <fmt/core.h>
// std::optional：可选值类型，可以表达「参数存在 / 参数缺失」两种状态
#include <optional>
// 标准字符串
#include <string>
// 动态数组：大华相机标定矩阵/畸变系数用 vector 表达“未提供”
#include <vector>

// magic_enum：编译期枚举反射库，可以不用宏，直接获取枚举名称字符串
#include <magic_enum.hpp>

// 海康相机驱动相关类型定义（相机SDK封装层）
#include "hik_camera.hpp"

// fcs框架顶层命名空间，所有组件收拢在此，避免全局命名冲突
namespace fcs {

// 从海康相机驱动命名空间导入旋转枚举类型，简化书写
using hikcamera::RotateType;

/**
 * @brief 相机工作参数配置（相机硬件属性、曝光、增益、触发模式）
 * 对应TOML配置里相机硬件控制相关参数
 */
struct CameraProfileConfig {
    // 相机是否开启硬触发模式：false 连续采集；true 外部信号触发拍照
    bool trigger_mode{false};
    // 是否图像镜像翻转
    bool invert_image{false};
    // 曝光时间，单位：微秒，默认3000us = 3ms
    uint32_t exposure_time_us{3000};
    // 模拟增益
    double gain{16.7};
    // 图像旋转方式，默认不旋转（RotateType::None）
    RotateType rotate_angle{RotateType::None};
    /**
     * 相机设备名称（可选）
     * std::optional含义：
     * TOML可以不填写此字段，代表自动搜索第一个可用相机；
     * 如果填写字符串，则根据名称精准打开指定相机
     */
    std::optional<std::string> device_name{};
};

/**
 * @brief 大华/华睿 IMVApi 专用覆盖参数
 *
 * 不填时回退到 [camera.profile] 里的海康参数，保证切换相机时只改 camera_type
 * 即可跑起来；需要针对大华调曝光/增益/白平衡时，再在 [camera.dahua] 里覆盖。
 */
struct DahuaProfileConfig {
    // 曝光时间（微秒）；为空时使用 [camera.profile].exposure_time_us
    std::optional<uint32_t> exposure_time_us{};
    // 增益；为空时使用 [camera.profile].gain
    std::optional<double> gain{};
    // 白平衡模式："Off" | "Once" | "Continuous"
    // 默认 Once：启动时自动白平衡一次，避免大华默认手动比例导致偏黄
    std::string white_balance_auto{"Once"};

    // 大华专属标定（可选）。空数组表示未提供，沿用 [camera] 的海康内参；
    // 用 vector 而不是 optional<Eigen::Matrix>，避免 TOML 反射解析的 Eigen 构造歧义。
    // camera_matrix 按行展开 9 个元素，distort_coefficient 为 k1,k2,p1,p2,k3。
    std::vector<double> camera_matrix{};
    std::vector<double> distort_coefficient{};
    // 标定时的分辨率，用于校验相机实际输出；避免内参和图像尺寸不是同一套
    std::optional<uint32_t> calibrated_width{};
    std::optional<uint32_t> calibrated_height{};
    // true：没有大华标定或标定分辨率与实际不符时直接拒绝启动；
    // false：仅打印强警告，方便还没标定完时先联调画面
    bool strict_calibration{false};
};

/**
 * @brief 相机完整配置结构体
 * 分为两大块：标定参数（几何） + 相机硬件参数（采集配置）
 */
struct CameraConfig {
    /**
     * 相机内参矩阵 3×3
     * Eigen::RowMajor：行优先存储（和OpenCV数据布局对齐，方便直接转换）
     */
    Eigen::Matrix<double, 3, 3, Eigen::RowMajor> camera_matrix{};
    /**
     * 畸变系数：5参数模型 k1,k2,p1,p2,k3
     * 顺序与OpenCV标准distCoeff保持一致
     */
    Eigen::Matrix<double, 1, 5> distort_coefficient{};
    // 图像分辨率宽度 默认1440
    uint32_t width{1440};
    // 图像分辨率高度 默认1080
    uint32_t height{1080};
    // 子结构体：相机采集硬件参数
    CameraProfileConfig profile{};
    // 大华专用覆盖参数（可选）
    DahuaProfileConfig dahua{};
    // 相机驱动类型："hikrobot"（默认）| "dahua"
    // 只需改 TOML 的 [camera] camera_type 即可在海康/大华之间切换
    std::string camera_type{"hikrobot"};
};

} // namespace fcs

// ============================================================================
// fmt::formatter specializations 格式化特化
// 作用：让fmt库可以直接打印枚举 RotateType，不用手动转字符串
// ============================================================================
namespace fmt {

// 对枚举 RotateType 进行formatter模板特化
template <>
struct formatter<fcs::RotateType> : formatter<std::string_view> {
    // 格式化函数：把枚举值转换成名字字符串，输出到日志
    auto format(fcs::RotateType type, format_context& ctx) const {
        // magic_enum::enum_name：编译期获取枚举字面名称 "None" / "Rotate90"等
        return formatter<std::string_view>::format(magic_enum::enum_name(type), ctx);
    }
};

} // namespace fmt