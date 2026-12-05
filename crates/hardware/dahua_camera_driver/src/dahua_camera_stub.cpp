/**
 * @brief 大华相机驱动 stub
 *
 * 在非 x86_64 平台、未安装 IMVApi SDK 或显式 DAHUA_FORCE_STUB=ON 时编译。
 * 保证 talos 仍能正常构建，海康相机路径不受影响；只有 camera_type="dahua"
 * 时才会在运行期返回明确错误。
 */
#include "dahua_camera.hpp"

namespace dahua {

CameraError::CameraError(std::string msg)
    : message(std::move(msg)) {}

CameraError::CameraError(std::string msg, int code)
    : message(std::move(msg))
    , error_code(code) {}

std::string CameraError::what() const {
    if (error_code != 0) {
        return fmt::format("{} (IMV code {})", message, error_code);
    }
    return message;
}

bool is_disconnect_error(const CameraError&) noexcept {
    return false;
}

class ImageCapturer::Impl {};

ImageCapturer::ImageCapturer() noexcept
    : impl_(std::make_unique<Impl>()) {}

ImageCapturer::~ImageCapturer() noexcept = default;

std::expected<std::unique_ptr<ImageCapturer>, CameraError>
    ImageCapturer::create(const CameraProfile&, const char*) noexcept {
    return std::unexpected(
        CameraError{"Dahua IMVApi SDK is not available in this build (stub)"});
}

std::expected<cv::Mat, CameraError>
    ImageCapturer::read(std::chrono::milliseconds) noexcept {
    return std::unexpected(
        CameraError{"Dahua IMVApi SDK is not available in this build (stub)"});
}

std::expected<std::tuple<int, int>, CameraError>
    ImageCapturer::get_width_height() const noexcept {
    return std::unexpected(
        CameraError{"Dahua IMVApi SDK is not available in this build (stub)"});
}

bool ImageCapturer::valid() const noexcept {
    return false;
}

std::expected<void, CameraError> ImageCapturer::stop_grabbing() noexcept {
    return {};
}

} // namespace dahua
