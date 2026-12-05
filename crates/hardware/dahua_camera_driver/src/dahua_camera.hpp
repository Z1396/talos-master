/**
 * @brief 大华/华睿 IMVApi 工业相机上层封装
 *
 * 与海康 hikcamera 保持相同的外部使用方式：
 *   - create() 打开相机并开始取流
 *   - read()   同步阻塞读取一帧 BGR 图像
 *   - valid()  判断相机是否在线
 *
 * 本头文件不包含任何 IMVApi SDK 类型，SDK 细节全部隐藏在 .cpp 的 PIMPL 中，
 * 避免上层业务代码依赖大华 SDK。
 */
#pragma once

#include <chrono>
#include <expected>
#include <fmt/format.h>
#include <memory>
#include <opencv2/core/mat.hpp>
#include <string>
#include <tuple>

namespace dahua {

/**
 * @brief 图像旋转方式，与海康驱动保持一致
 */
enum class RotateType {
    None,
    Clockwise90,
    Clockwise180,
    Clockwise270
};

/**
 * @brief 相机错误
 */
struct CameraError {
    std::string message;
    int error_code{0};

    explicit CameraError(std::string msg);
    CameraError(std::string msg, int code);

    [[nodiscard]] std::string what() const;
};

/**
 * @brief 判断错误是否意味着需要关闭旧句柄并重新打开相机
 *
 * IMVApi 的 IMV_IsOpen/IMV_IsGrabbing 只反映主机侧状态，USB 拔出后可能仍为 true；
 * 因此上层重连不能只依赖 valid()，还要看 GetFrame 的具体错误码。
 */
[[nodiscard]] bool is_disconnect_error(const CameraError& error) noexcept;

/**
 * @brief 相机采集参数
 */
class ImageCapturer final {
public:
    struct CameraProfile {
        bool trigger_mode{false};    ///< 是否软触发；false 为连续采集
        bool invert_image{false};    ///< 是否上下左右翻转（等价 180°）
        std::chrono::duration<float, std::micro> exposure_time{
            std::chrono::duration<float, std::micro>{5000.0f}}; ///< 曝光，微秒
        float gain{1.0f};                                    ///< 增益，大华范围通常 1~32
        RotateType rotate_type{RotateType::None};             ///< 后处理旋转
        std::string white_balance_auto{"Once"};               ///< "Off" | "Once" | "Continuous"
    };

    /**
     * @brief 打开相机并开始取流
     * @param profile 采集参数
     * @param user_defined_name 可选：相机自定义名/序列号/设备键/型号；
     *                         为空时选择枚举到的第一个相机
     */
    [[nodiscard]] static std::expected<std::unique_ptr<ImageCapturer>, CameraError>
        create(const CameraProfile& profile, const char* user_defined_name = nullptr) noexcept;

    ~ImageCapturer() noexcept;

    ImageCapturer(const ImageCapturer&)            = delete;
    ImageCapturer& operator=(const ImageCapturer&) = delete;

    /**
     * @brief 阻塞读取一帧，返回 BGR 三通道 cv::Mat
     */
    [[nodiscard]] std::expected<cv::Mat, CameraError>
        read(std::chrono::milliseconds timeout = std::chrono::seconds(5)) noexcept;

    /**
     * @brief 获取当前输出分辨率
     */
    [[nodiscard]] std::expected<std::tuple<int, int>, CameraError>
        get_width_height() const noexcept;

    /**
     * @brief 相机是否已打开且正在取流
     */
    [[nodiscard]] bool valid() const noexcept;

    /**
     * @brief 主动停止取流
     */
    [[nodiscard]] std::expected<void, CameraError> stop_grabbing() noexcept;

private:
    ImageCapturer() noexcept;

    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace dahua

namespace fmt {

template <>
struct formatter<dahua::CameraError> : formatter<std::string_view> {
    auto format(const dahua::CameraError& e, format_context& ctx) const {
        return formatter<std::string_view>::format(e.what(), ctx);
    }
};

} // namespace fmt
