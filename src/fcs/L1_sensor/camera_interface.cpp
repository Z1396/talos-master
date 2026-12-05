#include "L1_sensor/camera_interface.hpp"

#include "core/time.hpp"

#include <opencv2/imgproc.hpp>
#include <spdlog/spdlog.h>

#include <thread>
#include <utility>

namespace fcs::L1 {

// ============================================================================
// IpcInput：共享内存客户端取图实现
// 场景：相机单独进程采集图像放入共享内存，视觉进程通过ShmClient读取画面
// ============================================================================

IpcInput::IpcInput(std::shared_ptr<ipc::ShmClient> client, CameraConfig info) noexcept
    : client_(std::move(client))   // 共享内存客户端智能指针
    , info_(std::move(info)) {}     // 相机内参、分辨率等配置

IpcInput::~IpcInput() {
    SPDLOG_INFO("IpcInput destructed");
}

/**
 * @brief 非阻塞尝试获取一帧图像
 * @return 有帧返回Frame，无帧返回std::nullopt
 */
auto IpcInput::try_recv() const noexcept -> std::optional<Frame> {
    // 从共享内存读取原始图像数据
    auto result = client_->recv_image();
    if (!result) {
        // 没有新图像，返回空
        return std::nullopt;
    }
    // 关键注释解读：
    // 共享内存里的image是依附recv出来的临时对象的引用离开try_recv后就被销毁
    // 外部Frame生命周期更长，如果直接引用会悬垂引用，必须拷贝图像
    // clone() 完整拷贝Mat内存，分配独立内存，安全持久持有图像
    cv::Mat copied = result->image.clone();

    // 共享内存传输默认RGB格式，OpenCV处理图像习惯BGR，做颜色通道转换
    cv::cvtColor(copied, copied, cv::COLOR_RGB2BGR);

    // 封装成视觉层标准帧结构返回
    return Frame{
        .seq          = result->seq,                // 帧序列号
        .timestamp_ns = result->timestamp_ns,     // 相机侧时间戳(纳秒)
        .image        = std::move(copied),         // 图像Mat
    };
}

/**
 * @brief 阻塞式带超时等待取帧
 * @param timeout 最大阻塞等待时长
 * @return std::expected<帧数据, 错误码> 成功返回Frame，超时返回Timeout错误
 */
auto IpcInput::recv(const std::chrono::milliseconds timeout) const noexcept
    -> std::expected<Frame, InputError> {
    using clock         = std::chrono::steady_clock;
    // 计算超时截止时间点
    const auto deadline = clock::now() + timeout;

    // 在超时时间内循环轮询
    while (clock::now() < deadline) {
        if (auto frame = try_recv()) {
            // 读到图像直接返回该帧的Frame（和expect一样*表示引用内部数据，因为可能为空nullopt）
            return *frame;
        }
        // 没帧休眠1ms让出CPU，避免忙等占满CPU
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    // 超时未读到图像，返回超时错误
    return std::unexpected(Timeout{});
}

/**
 * @brief 获取相机标定配置（内参、畸变系数、分辨率）
 */
auto IpcInput::camera_info() const noexcept -> const CameraConfig& {
    return info_;
}

// ============================================================================
// HikInput：海康工业相机直采实现，进程直接调用海康SDK抓图
// ============================================================================

HikInput::HikInput(
    // 海康相机捕获句柄
    std::unique_ptr<hikcamera::ImageCapturer> camera,
    // 相机标定配置
    CameraConfig info,
    // 相机硬件配置：触发模式、曝光、增益、旋转等
    hikcamera::ImageCapturer::CameraProfile profile,
    // 曝光时长（微秒）
    std::chrono::duration<float, std::micro> exposure_time,
    // 相机设备名，用于断线重连查找设备
    std::optional<std::string> device_name) noexcept
    : camera_(std::move(camera))
    , info_(std::move(info))
    , profile_(profile)
    // 曝光时间转为纳秒存储，用于修正时间戳
    , exposure_time_ns_(
          static_cast<uint64_t>(
              std::chrono::duration_cast<std::chrono::nanoseconds>(exposure_time).count()))
    , device_name_(std::move(device_name)) {}

/**
 * @brief 非阻塞尝试读取海康相机图像
 */
auto HikInput::try_recv() noexcept -> std::optional<Frame> {
    using namespace std::chrono_literals;
    // 设计说明：不使用相机硬件时间戳，改用主机系统时间
    // 原因：主机与相机时钟同步难度高，高速运动场景下同步误差会造成时序错乱
    auto now_   = now_ns();
    // 阻塞1ms尝试读取
    auto result = camera_->read(1ms);
    if (!result) {
        return std::nullopt;
    }
    // 封装帧结构，seq自增作为帧序号
    return Frame{
        .seq          = seq_++,
        .timestamp_ns = now_,
        .image        = std::move(*result),
    };
}

/**
 * @brief 带超时阻塞取帧，内置断线自动重连逻辑
 */
auto HikInput::recv(const std::chrono::milliseconds timeout) noexcept
    -> std::expected<Frame, InputError> {
    // 调用海康SDK阻塞读取图像
    auto result = camera_->read(
        // std::chrono::duration_cast<unsigned int, std::milli>：将chrono::milliseconds转换为unsigned int，单位为毫秒
        // 海康SDK要求超时时间是毫秒级，所以需要转换为unsigned int
        std::chrono::duration_cast<std::chrono::duration<unsigned int, std::milli>>(timeout));

    if (!result) {
        // 读取失败，判断相机是否已经断开
        if (!camera_->valid()) {
            // 还有重连次数，则尝试重新创建相机实例
            if (retry_ > 0) {
                --retry_;
                const char* name = device_name_ ? device_name_->c_str() : nullptr;
                // 重新打开海康相机
                auto cam         = hikcamera::ImageCapturer::create(profile_, name);
                if (!cam) {
                    // 重连失败向上抛出错误
                    return std::unexpected(cam.error());
                }
                camera_ = std::move(cam.value());
            }
            // 断线断开错误
            return std::unexpected(Disconnected{result.error().what()});
        }
        // 普通读取失败，非断线
        return std::unexpected(result.error());
    }

    // 读取成功，重置重连计数
    retry_ = kReconnectRetryLimit;
    return Frame{
        .seq          = seq_++,
        .timestamp_ns = now_ns(), 
        .image        = std::move(*result),
    };
}

/**
 * 获取相机标定参数
 */
auto HikInput::camera_info() const noexcept -> const CameraConfig& {
    return info_;
}

/**
 * @brief 修正帧时间戳
 * 原理：相机曝光是一段区间 [曝光起始时刻 ~ 曝光结束时刻]
 * 图像真正成像的有效时刻是曝光中点，所以用系统当前时间减去一半曝光时长
 * 修正后时间戳更贴合画面实际成像时刻，提升PnP、滤波时序精度
 */
auto HikInput::now_ns() const noexcept -> uint64_t {
    const auto now = clock::now_ns();  // 获取当前系统时间戳（纳秒）
    return now - (exposure_time_ns_ / 2);  // 修正后时间戳
}

// ============================================================================
// DahuaInput：大华/华睿 IMVApi 直采实现，行为与 HikInput 对齐
// ============================================================================

DahuaInput::DahuaInput(
    std::unique_ptr<dahua::ImageCapturer> camera, CameraConfig info,
    dahua::ImageCapturer::CameraProfile profile,
    std::chrono::duration<float, std::micro> exposure_time,
    std::optional<std::string> device_name) noexcept
    : camera_(std::move(camera))
    , info_(std::move(info))
    , profile_(profile)
    , exposure_time_ns_(
          static_cast<uint64_t>(
              std::chrono::duration_cast<std::chrono::nanoseconds>(exposure_time).count()))
    , device_name_(std::move(device_name)) {}

auto DahuaInput::try_recv() noexcept -> std::optional<Frame> {
    using namespace std::chrono_literals;
    auto result = camera_->read(1ms);
    if (!result) {
        return std::nullopt;
    }
    return Frame{
        .seq          = seq_++,
        .timestamp_ns = now_ns(),
        .image        = std::move(*result),
    };
}

auto DahuaInput::recv(const std::chrono::milliseconds timeout) noexcept
    -> std::expected<Frame, InputError> {
    auto result = camera_->read(timeout);
    if (!result) {
        // USB 拔出时 IsOpen/IsGrabbing 可能仍为 true，因此不能只看 valid()；
        // 驱动已经把致命错误码标记为 not grabbing，这里再兜底判断一次。
        const bool disconnected =
            dahua::is_disconnect_error(result.error()) || !camera_->valid();
        if (disconnected) {
            if (retry_ > 0) {
                --retry_;
                const char* name = device_name_ ? device_name_->c_str() : nullptr;
                auto cam         = dahua::ImageCapturer::create(profile_, name);
                if (!cam) {
                    return std::unexpected(cam.error());
                }
                camera_ = std::move(cam.value());
            }
            return std::unexpected(Disconnected{result.error().what()});
        }
        return std::unexpected(result.error());
    }

    retry_ = kReconnectRetryLimit;
    return Frame{
        .seq          = seq_++,
        .timestamp_ns = now_ns(),
        .image        = std::move(*result),
    };
}

auto DahuaInput::camera_info() const noexcept -> const CameraConfig& {
    return info_;
}

auto DahuaInput::now_ns() const noexcept -> uint64_t {
    const auto now = clock::now_ns();
    return now - (exposure_time_ns_ / 2);
}

// ============================================================================
// CameraInterface：顶层统一相机接口，使用 std::variant 做多态封装
// mode_ 是 variant，内部存 IpcInput / HikInput / DahuaInput
// 上层调用完全不需要关心底层是IPC共享内存还是直连海康/大华相机
// ============================================================================

CameraInterface::CameraInterface(InputMode mode) noexcept
    : mode_(std::move(mode)) {}

/**
 * 统一非阻塞取帧，std::visit 自动分发到对应输入类的 try_recv
 */
auto CameraInterface::try_recv() noexcept -> std::optional<Frame> {
    return std::visit([](auto& input) { return input.try_recv(); }, mode_);
}

/**
 * 统一阻塞带超时取帧
 */
auto CameraInterface::recv(std::chrono::milliseconds timeout) noexcept
    -> std::expected<Frame, InputError> {
    return std::visit([timeout](auto& input) { return input.recv(timeout); }, mode_);
}

/**
 * 统一获取相机标定参数
 */
auto CameraInterface::camera_info() const noexcept -> const CameraConfig& {
    return std::visit(
        [](const auto& input) -> const CameraConfig& { return input.camera_info(); }, mode_);
}

// ============================================================================
// 工厂函数：两种创建相机的静态接口
// ============================================================================

/**
 * 创建IPC共享内存模式相机
 * @param client 共享内存客户端
 * @return 封装好的CameraInterface
 */
auto CameraInterface::create_ipc(std::shared_ptr<ipc::ShmClient> client) noexcept
    -> std::expected<CameraInterface, InputError> {
    // 从共享内存客户端读取相机标定信息
    const auto& ipc_info = client->camera_info();

    CameraConfig info;
    // 填充相机内参矩阵 3x3
    info.camera_matrix << ipc_info.fx, 0.0, ipc_info.cx,
                         0.0, ipc_info.fy, ipc_info.cy,
                         0.0, 0.0, 1.0;
    // 5阶畸变系数 k1,k2,p1,p2,k3
    info.distort_coefficient << ipc_info.distortion[0], ipc_info.distortion[1],
        ipc_info.distortion[2], ipc_info.distortion[3], ipc_info.distortion[4];
    info.width  = ipc_info.width;
    info.height = ipc_info.height;

    // 兜底：仿真端尚未发布 CameraInfo（UDP type=4）时，共享内存里 width/height 为 0。
    // Daedalus 模式的图像池尺寸是编译期固定的 IMAGE_WIDTH×IMAGE_HEIGHT，
    // 这里直接回退到该常量，避免把 0×0 传给下游 Quanta 编码器导致启动失败
    // （ffmpeg buffersrc 无法解析 video_size="0x0"）。
    if (info.width == 0 || info.height == 0) {
        SPDLOG_WARN(
            "ipc camera_info has empty resolution ({})x({}), fallback to {}x{}",
            ipc_info.width, ipc_info.height, ipc::IMAGE_WIDTH, ipc::IMAGE_HEIGHT);
        info.width  = ipc::IMAGE_WIDTH;
        info.height = ipc::IMAGE_HEIGHT;
    }
    // 内参全零说明仿真端还没发过标定参数，PnP 会失效，明确提示而不是静默继续
    if (ipc_info.fx == 0.0 || ipc_info.fy == 0.0) {
        SPDLOG_WARN("ipc camera_info intrinsics are zero (fx={}, fy={}); PnP will be invalid", ipc_info.fx, ipc_info.fy);
    }

    // 构造上层相机接口返回
    return CameraInterface(IpcInput(std::move(client), std::move(info)));
}

/**
 * 创建海康直连模式相机
 * @param config 相机完整配置（硬件参数+标定参数）
 */
auto CameraInterface::create_hik(const CameraConfig& config) noexcept
    -> std::expected<CameraInterface, InputError> {
    // 填充海康相机硬件配置结构体
    hikcamera::ImageCapturer::CameraProfile profile;
    profile.trigger_mode = config.profile.trigger_mode;    // 触发模式：软触发/硬触发
    profile.invert_image = config.profile.invert_image;    // 是否翻转图像
    profile.exposure_time =
        std::chrono::duration<float, std::micro>(config.profile.exposure_time_us); // 曝光
    profile.gain        = config.profile.gain;             // 模拟增益
    profile.rotate_type = config.profile.rotate_angle;     // 图像旋转角度

    // 打开海康相机设备
    const char* name = config.profile.device_name ? config.profile.device_name->c_str() : nullptr;
    auto result      = hikcamera::ImageCapturer::create(profile, name);
    if (!result) {
        // 相机打开失败返回错误
        return std::unexpected(result.error());
    }

    // 封装 HikInput 再塞进顶层 CameraInterface
    return CameraInterface(HikInput(
        std::move(*result), config, profile, profile.exposure_time, config.profile.device_name));
}

/**
 * 创建大华/华睿 IMVApi 直连模式相机
 * 参数复用 [camera.profile] 里的海康那套字段，只有驱动实现不同
 */
auto CameraInterface::create_dahua(const CameraConfig& config) noexcept
    -> std::expected<CameraInterface, InputError> {
    dahua::ImageCapturer::CameraProfile profile;
    profile.trigger_mode = config.profile.trigger_mode;
    profile.invert_image = config.profile.invert_image;

    // 大华专用覆盖优先；没填 [camera.dahua] 时继续用海康的 [camera.profile] 参数
    const uint32_t exposure_us =
        config.dahua.exposure_time_us.value_or(config.profile.exposure_time_us);
    const double gain = config.dahua.gain.value_or(config.profile.gain);
    profile.exposure_time = std::chrono::duration<float, std::micro>(exposure_us);
    profile.gain          = static_cast<float>(gain);
    profile.white_balance_auto = config.dahua.white_balance_auto;

    switch (config.profile.rotate_angle) {
    case hikcamera::RotateType::None: profile.rotate_type = dahua::RotateType::None; break;
    case hikcamera::RotateType::Clockwise90:
        profile.rotate_type = dahua::RotateType::Clockwise90;
        break;
    case hikcamera::RotateType::Clockwise180:
        profile.rotate_type = dahua::RotateType::Clockwise180;
        break;
    case hikcamera::RotateType::Clockwise270:
        profile.rotate_type = dahua::RotateType::Clockwise270;
        break;
    }

    const char* name = config.profile.device_name ? config.profile.device_name->c_str() : nullptr;
    auto result      = dahua::ImageCapturer::create(profile, name);
    if (!result) {
        return std::unexpected(result.error());
    }

    // 大华独立标定优先；没有 [camera.dahua] 标定时才回退到 [camera] 的海康内参。
    CameraConfig info = config;
    if (!config.dahua.camera_matrix.empty()) {
        if (config.dahua.camera_matrix.size() != 9) {
            return std::unexpected(ConfigError{
                "[camera.dahua] camera_matrix must contain exactly 9 numbers"});
        }
        info.camera_matrix = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
            config.dahua.camera_matrix.data());
    }
    if (!config.dahua.distort_coefficient.empty()) {
        if (config.dahua.distort_coefficient.size() != 5) {
            return std::unexpected(ConfigError{
                "[camera.dahua] distort_coefficient must contain exactly 5 numbers"});
        }
        info.distort_coefficient = Eigen::Map<const Eigen::Matrix<double, 1, 5>>(
            config.dahua.distort_coefficient.data());
    }

    // 大华实际分辨率可能和海康 TOML 里的 width/height 不同。
    // 这里用实际值覆盖 CameraConfig，避免下游拿到错误的分辨率；
    // 内参必须与大华标定分辨率匹配，否则 PnP 会有系统误差。
    auto actual = (*result)->get_width_height();
    if (!actual) {
        return std::unexpected(actual.error());
    }
    auto [width, height] = *actual;
    if (width <= 0 || height <= 0) {
        return std::unexpected(ConfigError{"dahua reported invalid resolution"});
    }

    if (config.dahua.calibrated_width
        && *config.dahua.calibrated_width != static_cast<uint32_t>(width)) {
        const auto msg = fmt::format(
            "dahua calibrated_width={} but actual width={}; recalibrate or fix [camera.dahua]",
            *config.dahua.calibrated_width, width);
        if (config.dahua.strict_calibration) {
            return std::unexpected(ConfigError{msg});
        }
        SPDLOG_WARN("{}", msg);
    }
    if (config.dahua.calibrated_height
        && *config.dahua.calibrated_height != static_cast<uint32_t>(height)) {
        const auto msg = fmt::format(
            "dahua calibrated_height={} but actual height={}; recalibrate or fix [camera.dahua]",
            *config.dahua.calibrated_height, height);
        if (config.dahua.strict_calibration) {
            return std::unexpected(ConfigError{msg});
        }
        SPDLOG_WARN("{}", msg);
    }

    if (!config.dahua.camera_matrix.empty()
        && (!config.dahua.calibrated_width || !config.dahua.calibrated_height)) {
        SPDLOG_WARN(
            "dahua camera_matrix provided without calibrated_width/height; "
            "assuming it matches actual {}x{}",
            width, height);
    }

    if (info.width != static_cast<uint32_t>(width)
        || info.height != static_cast<uint32_t>(height)) {
        SPDLOG_WARN(
            "dahua actual resolution {}x{} differs from config {}x{}; "
            "use actual resolution for downstream, please recalibrate intrinsics",
            width, height, info.width, info.height);
        info.width  = static_cast<uint32_t>(width);
        info.height = static_cast<uint32_t>(height);
    }

    if (config.dahua.camera_matrix.empty()) {
        const auto msg = fmt::format(
            "dahua calibration matrix not provided; PnP will use [camera] matrix for {}x{} "
            "while actual image is {}x{}; add [camera.dahua] camera_matrix / "
            "distort_coefficient / calibrated_width / calibrated_height",
            config.width, config.height, info.width, info.height);
        if (config.dahua.strict_calibration) {
            return std::unexpected(ConfigError{msg});
        }
        SPDLOG_WARN("{}", msg);
    }

    return CameraInterface(DahuaInput(
        std::move(*result), std::move(info), profile, profile.exposure_time,
        config.profile.device_name));
}

/**
 * 按 camera_type 自动选择相机驱动
 * TOML 示例：
 *   [camera]
 *   camera_type = "dahua"   # "hikrobot" | "dahua"
 */
auto CameraInterface::create(const CameraConfig& config) noexcept
    -> std::expected<CameraInterface, InputError> {
    if (config.camera_type == "dahua") {
        return create_dahua(config);
    }
    if (config.camera_type.empty() || config.camera_type == "hikrobot") {
        return create_hik(config);
    }
    return std::unexpected(
        ConfigError{fmt::format("unknown camera_type: '{}'", config.camera_type)});
}

} // namespace fcs::L1
