#include "dahua_camera.hpp"

// 大华/华睿新版 C 接口 SDK
#include "IMVApi.h"

#include <dlfcn.h>
#include <opencv2/imgproc.hpp>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <mutex>
#include <thread>
#include <type_traits>
#include <utility>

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

bool is_disconnect_error(const CameraError& error) noexcept {
    switch (error.error_code) {
    case IMV_NOT_CONNECTED:     // 设备未连接
    case IMV_INVALID_HANDLE:    // 句柄已失效
    case IMV_INVALID_RESOURCE:  // 相机/流资源无效
    case IMV_SYSTEM_ERROR:      // 系统接口错误，USB 拔出时常见
    case IMV_NOT_AVAILABLE:     // 连接不可达
        return true;
    default:
        // IMV_TIMEOUT、IMV_RECONNECT_DEVICE、IMV_RESTORE_STREAM 等不强制重建句柄
        return false;
    }
}

/**
 * @brief IMVApi 动态加载器
 *
 * 大华 libImageSave.so 自带一份 libjpeg/zlib 并以全局符号导出，
 * 会抢占 OpenCV/Foxglove 的 jpeg_CreateCompress，导致发 JPEG 图时跳飞。
 * 这里使用 dlopen(RTLD_LOCAL) 加载 libMVSDK，使大华 SDK 的符号只存在于
 * 本地作用域，不再污染进程全局符号表。
 *
 * 注意：句柄故意不在析构时 dlclose，避免静态析构顺序导致相机析构时
 * 调用已卸载的 IMV_* 函数；进程退出时由操作系统统一回收。
 */
class ImvApi {
public:
    static ImvApi& instance() noexcept {
        static ImvApi api;
        return api;
    }

    [[nodiscard]] bool ok() const noexcept { return handle_ != nullptr; }
    [[nodiscard]] const std::string& error() const noexcept { return error_; }

    decltype(&IMV_EnumDevices) EnumDevices{nullptr};
    decltype(&IMV_CreateHandle) CreateHandle{nullptr};
    decltype(&IMV_Open) Open{nullptr};
    decltype(&IMV_IsOpen) IsOpen{nullptr};
    decltype(&IMV_Close) Close{nullptr};
    decltype(&IMV_DestroyHandle) DestroyHandle{nullptr};
    decltype(&IMV_FeatureIsAvailable) FeatureIsAvailable{nullptr};
    decltype(&IMV_GetDoubleFeatureMin) GetDoubleFeatureMin{nullptr};
    decltype(&IMV_GetDoubleFeatureMax) GetDoubleFeatureMax{nullptr};
    decltype(&IMV_SetDoubleFeatureValue) SetDoubleFeatureValue{nullptr};
    decltype(&IMV_SetEnumFeatureSymbol) SetEnumFeatureSymbol{nullptr};
    decltype(&IMV_SetBufferCount) SetBufferCount{nullptr};
    decltype(&IMV_StartGrabbing) StartGrabbing{nullptr};
    decltype(&IMV_StartGrabbingEx) StartGrabbingEx{nullptr};
    decltype(&IMV_ClearFrameBuffer) ClearFrameBuffer{nullptr};
    decltype(&IMV_IsGrabbing) IsGrabbing{nullptr};
    decltype(&IMV_StopGrabbing) StopGrabbing{nullptr};
    decltype(&IMV_GetFrame) GetFrame{nullptr};
    decltype(&IMV_ReleaseFrame) ReleaseFrame{nullptr};
    decltype(&IMV_PixelConvert) PixelConvert{nullptr};
    decltype(&IMV_ExecuteCommandFeature) ExecuteCommandFeature{nullptr};
    decltype(&IMV_GetIntFeatureValue) GetIntFeatureValue{nullptr};
    decltype(&IMV_GetDoubleFeatureValue) GetDoubleFeatureValue{nullptr};

private:
    ImvApi() noexcept { load(); }

    void load() noexcept {
        // 优先用 CMake 写入的仓库内绝对路径，避免软链缺失时误加载 /opt 旧版 SDK；
        // 部署到其他目录时再回退到 soname + RPATH。
#ifdef DAHUA_SDK_LIBMVSDK_PATH
        handle_ = dlopen(DAHUA_SDK_LIBMVSDK_PATH, RTLD_NOW | RTLD_LOCAL);
        if (handle_ == nullptr) {
            handle_ = dlopen("libMVSDK.so", RTLD_NOW | RTLD_LOCAL);
        }
#else
        handle_ = dlopen("libMVSDK.so", RTLD_NOW | RTLD_LOCAL);
#endif
        if (handle_ == nullptr) {
            const char* err = dlerror();
            error_          = err != nullptr ? err : "dlopen libMVSDK.so failed";
            return;
        }

        auto resolve = [this](const char* name, auto& fn) -> bool {
            void* symbol = dlsym(handle_, name);
            if (symbol == nullptr) {
                const char* err = dlerror();
                error_          = fmt::format("dlsym {}: {}", name, err != nullptr ? err : "not found");
                return false;
            }
            fn = reinterpret_cast<std::remove_reference_t<decltype(fn)>>(symbol);
            return true;
        };

        const bool loaded =
            resolve("IMV_EnumDevices", EnumDevices)
            && resolve("IMV_CreateHandle", CreateHandle)
            && resolve("IMV_Open", Open)
            && resolve("IMV_IsOpen", IsOpen)
            && resolve("IMV_Close", Close)
            && resolve("IMV_DestroyHandle", DestroyHandle)
            && resolve("IMV_FeatureIsAvailable", FeatureIsAvailable)
            && resolve("IMV_GetDoubleFeatureMin", GetDoubleFeatureMin)
            && resolve("IMV_GetDoubleFeatureMax", GetDoubleFeatureMax)
            && resolve("IMV_SetDoubleFeatureValue", SetDoubleFeatureValue)
            && resolve("IMV_SetEnumFeatureSymbol", SetEnumFeatureSymbol)
            && resolve("IMV_SetBufferCount", SetBufferCount)
            && resolve("IMV_StartGrabbing", StartGrabbing)
            && resolve("IMV_IsGrabbing", IsGrabbing)
            && resolve("IMV_StopGrabbing", StopGrabbing)
            && resolve("IMV_GetFrame", GetFrame)
            && resolve("IMV_ReleaseFrame", ReleaseFrame)
            && resolve("IMV_PixelConvert", PixelConvert)
            && resolve("IMV_ExecuteCommandFeature", ExecuteCommandFeature)
            && resolve("IMV_GetIntFeatureValue", GetIntFeatureValue);

        if (!loaded) {
            dlclose(handle_);
            handle_ = nullptr;
            return;
        }

        // 可选符号：旧版 SDK 可能没有，缺失时走兼容路径
        auto resolve_optional = [this](const char* name, auto& fn) {
            if (void* symbol = dlsym(handle_, name); symbol != nullptr) {
                fn = reinterpret_cast<std::remove_reference_t<decltype(fn)>>(symbol);
            }
        };
        resolve_optional("IMV_StartGrabbingEx", StartGrabbingEx);
        resolve_optional("IMV_ClearFrameBuffer", ClearFrameBuffer);
        resolve_optional("IMV_GetDoubleFeatureValue", GetDoubleFeatureValue);
    }

    void* handle_{nullptr};
    std::string error_;
};

/**
 * @brief PIMPL 实现：所有 IMVApi 调用都在这里
 */
class ImageCapturer::Impl {
public:
    Impl() noexcept = default;
    ~Impl() noexcept { close(); }

    [[nodiscard]] std::expected<void, CameraError>
        init(const CameraProfile& profile, const char* user_defined_name) noexcept {
        profile_ = profile;

        if (!api_.ok()) {
            return std::unexpected(
                CameraError{fmt::format("load Dahua IMVApi: {}", api_.error())});
        }

#ifdef DAHUA_SDK_LIBMVSDK_PATH
        SPDLOG_INFO("dahua SDK path: {}", DAHUA_SDK_LIBMVSDK_PATH);
#endif

        // 1. 枚举设备。
        // USB 相机刚上电、上一个进程刚退出或 USB 重新枚举时，第一次 EnumDevices
        // 可能返回 0。这里 USB3/全部接口交替重试，避免偶发启动失败。
        IMV_DeviceList device_list{};
        int ret = IMV_OK;
        constexpr int kEnumAttempts = 10;
        for (int attempt = 0; attempt < kEnumAttempts; ++attempt) {
            device_list = IMV_DeviceList{};
            const unsigned int interface_type =
                (attempt % 2 == 0) ? interfaceTypeUsb3 : interfaceTypeAll;
            ret = api_.EnumDevices(&device_list, interface_type);
            if (ret == IMV_OK && device_list.nDevNum > 0) {
                break;
            }
            SPDLOG_WARN(
                "dahua enumerate attempt {}/{}: ret={} devices={}",
                attempt + 1, kEnumAttempts, ret, device_list.nDevNum);
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }
        if (ret != IMV_OK) {
            return std::unexpected(CameraError{"enumerate devices", ret});
        }
        if (device_list.nDevNum == 0) {
            return std::unexpected(
                CameraError{"no Dahua/IRAYPLE camera found after retries"});
        }

        // 2. 选择设备：支持自定义名、序列号、设备键、型号；为空取第一个
        unsigned int index = 0;
        if (user_defined_name != nullptr && user_defined_name[0] != '\0') {
            bool found = false;
            for (unsigned int i = 0; i < device_list.nDevNum; ++i) {
                const auto& info = device_list.pDevInfo[i];
                if (std::strcmp(info.cameraName, user_defined_name) == 0
                    || std::strcmp(info.serialNumber, user_defined_name) == 0
                    || std::strcmp(info.cameraKey, user_defined_name) == 0
                    || std::strcmp(info.modelName, user_defined_name) == 0) {
                    index = i;
                    found = true;
                    break;
                }
            }
            if (!found) {
                return std::unexpected(
                    CameraError{fmt::format("camera '{}' not found", user_defined_name)});
            }
        }

        const auto& selected = device_list.pDevInfo[index];
        SPDLOG_INFO(
            "dahua camera: model={} sn={} name={} key={}", selected.modelName,
            selected.serialNumber, selected.cameraName, selected.cameraKey);

        // 3. 创建句柄并打开
        ret = api_.CreateHandle(&handle_, modeByIndex, &index);
        if (ret != IMV_OK) {
            handle_ = nullptr;
            return std::unexpected(CameraError{"create handle", ret});
        }

        ret = api_.Open(handle_);
        if (ret != IMV_OK) {
            close();
            return std::unexpected(CameraError{"open camera", ret});
        }

        // 4. 配置触发 / 像素格式 / 曝光 / 增益。尽量复用 TOML 里海康的那套参数。
        if (profile_.trigger_mode) {
            if (auto r = set_enum("TriggerSelector", "FrameStart", true); !r) {
                close();
                return r;
            }
            if (auto r = set_enum("TriggerMode", "On", true); !r) {
                close();
                return r;
            }
            if (auto r = set_enum("TriggerSource", "Software", true); !r) {
                close();
                return r;
            }
        } else if (api_.FeatureIsAvailable(handle_, "TriggerMode")) {
            // 连续采集：必须确认触发模式已关闭，否则 GetFrame 会一直超时
            if (auto r = set_enum("TriggerMode", "Off", true); !r) {
                close();
                return r;
            }
        }

        // 固定 BayerRG8，保证 IMV_PixelConvert 的颜色通道排列符合预期；
        // 单色相机没有该节点或设置失败时只告警，不阻断连续采集。
        if (api_.FeatureIsAvailable(handle_, "PixelFormat")) {
            if (auto r = set_enum("PixelFormat", "BayerRG8", false); !r) {
                SPDLOG_WARN("dahua set PixelFormat=BayerRG8 failed: {}", r.error().what());
            }
        }

        // 曝光：大华 ExposureTime 单位为微秒，与 talos 的 exposure_time_us 一致
        if (api_.FeatureIsAvailable(handle_, "ExposureAuto")) {
            if (auto r = set_enum("ExposureAuto", "Off", true); !r) {
                close();
                return r;
            }
        }
        if (auto r = set_double("ExposureTime", profile_.exposure_time.count(), true); !r) {
            close();
            return r;
        }

        // 增益：优先 GainRaw，兼容只暴露 Gain 的型号
        if (api_.FeatureIsAvailable(handle_, "GainAuto")) {
            if (auto r = set_enum("GainAuto", "Off", true); !r) {
                close();
                return r;
            }
        }
        const char* gain_feature = nullptr;
        if (api_.FeatureIsAvailable(handle_, "GainRaw")) {
            gain_feature = "GainRaw";
        } else if (api_.FeatureIsAvailable(handle_, "Gain")) {
            gain_feature = "Gain";
        }
        if (gain_feature != nullptr) {
            if (auto r = set_double(gain_feature, profile_.gain, true); !r) {
                close();
                return r;
            }
        } else {
            SPDLOG_WARN("dahua camera has no GainRaw/Gain feature; gain not applied");
        }

        // 白平衡：大华默认手动比例可能是 Red=2.7、Blue=1.37，室内会明显偏黄。
        // 默认 Once：启动时自动白平衡一次，收敛后相机自己关掉，避免持续漂移。
        if (!profile_.white_balance_auto.empty() && profile_.white_balance_auto != "Off") {
            if (auto wb = set_enum(
                    "BalanceWhiteAuto", profile_.white_balance_auto.c_str(), false);
                !wb) {
                SPDLOG_WARN(
                    "dahua BalanceWhiteAuto={} failed: {}; trying Continuous",
                    profile_.white_balance_auto, wb.error().what());
                if (auto fallback = set_enum("BalanceWhiteAuto", "Continuous", false);
                    !fallback) {
                    SPDLOG_WARN(
                        "dahua BalanceWhiteAuto=Continuous failed: {}; manual WB remains",
                        fallback.error().what());
                }
            }
        }

        // 只保留少量缓存：顺序取流 + 5 帧缓存会让消费者拿到旧图。
        if (api_.SetBufferCount(handle_, 2) != IMV_OK) {
            SPDLOG_WARN("dahua SetBufferCount(2) failed; using SDK default buffer count");
        }

        // 5. 开始取流。优先使用最新帧策略，避免消费者比相机慢时延迟累积。
        if (api_.StartGrabbingEx != nullptr) {
            ret = api_.StartGrabbingEx(handle_, 0, grabStrartegyLatestImage);
            if (ret != IMV_OK) {
                SPDLOG_WARN(
                    "dahua latest-image grabbing failed ({}), fallback to sequential", ret);
                ret = api_.StartGrabbing(handle_);
            }
        } else {
            ret = api_.StartGrabbing(handle_);
        }
        if (ret != IMV_OK) {
            close();
            return std::unexpected(CameraError{"start grabbing", ret});
        }
        grabbing_ = true;

        // 清掉启动前可能残留的旧帧，避免首帧是历史图像
        if (api_.ClearFrameBuffer != nullptr) {
            (void)api_.ClearFrameBuffer(handle_);
        }

        // 6. 读取实际分辨率，供上层 CameraConfig 使用；失败直接拒绝启动，
        //    避免下游拿 1440x1080 的配置去处理 1280x1024 的图像。
        int64_t width  = 0;
        int64_t height = 0;
        ret            = api_.GetIntFeatureValue(handle_, "Width", &width);
        if (ret != IMV_OK || width <= 0) {
            close();
            return std::unexpected(CameraError{"read width", ret});
        }
        ret = api_.GetIntFeatureValue(handle_, "Height", &height);
        if (ret != IMV_OK || height <= 0) {
            close();
            return std::unexpected(CameraError{"read height", ret});
        }
        width_  = static_cast<int>(width);
        height_ = static_cast<int>(height);
        // 90/270 旋转后输出宽高会交换，先按最终输出方向上报
        if (profile_.rotate_type == RotateType::Clockwise90
            || profile_.rotate_type == RotateType::Clockwise270) {
            std::swap(width_, height_);
        }

        // 回读实际曝光/增益，避免日志只打印请求值（可能被相机钳制或忽略）
        double actual_exposure = static_cast<double>(profile_.exposure_time.count());
        if (api_.GetDoubleFeatureValue != nullptr) {
            double value = 0.0;
            if (api_.GetDoubleFeatureValue(handle_, "ExposureTime", &value) == IMV_OK) {
                actual_exposure = value;
            }
        }
        double actual_gain = static_cast<double>(profile_.gain);
        if (gain_feature != nullptr && api_.GetDoubleFeatureValue != nullptr) {
            double value = 0.0;
            if (api_.GetDoubleFeatureValue(handle_, gain_feature, &value) == IMV_OK) {
                actual_gain = value;
            }
        }

        SPDLOG_INFO(
            "dahua camera started: {}x{} exposure={:.1f}us gain={:.2f} trigger={}",
            width_, height_, actual_exposure, actual_gain,
            profile_.trigger_mode ? "software" : "continuous");
        return {};
    }

    [[nodiscard]] std::expected<cv::Mat, CameraError>
        read(std::chrono::milliseconds timeout) noexcept {
        std::lock_guard<std::mutex> lock(mutex_);

        if (handle_ == nullptr) {
            return std::unexpected(CameraError{"get frame: handle is null"});
        }
        if (!grabbing_ || !api_.IsGrabbing(handle_)) {
            return std::unexpected(CameraError{"get frame: camera is not grabbing"});
        }

        // 软触发模式下，每次取图前发一次触发命令
        if (profile_.trigger_mode) {
            int trigger_ret = api_.ExecuteCommandFeature(handle_, "TriggerSoftware");
            if (trigger_ret != IMV_OK) {
                return std::unexpected(CameraError{"software trigger", trigger_ret});
            }
        }

        IMV_Frame frame{};
        const auto timeout_ms = static_cast<unsigned int>(
            std::max<int64_t>(0, static_cast<int64_t>(timeout.count())));
        int ret = api_.GetFrame(handle_, &frame, timeout_ms);
        if (ret != IMV_OK) {
            // 关键：USB 拔出后 IsOpen/IsGrabbing 可能仍为 true，
            // 必须用 GetFrame 的错误码把相机标记为失效，触发上层重连。
            if (is_disconnect_error(CameraError{"get frame", ret})) {
                grabbing_ = false;
            }
            return std::unexpected(CameraError{"get frame", ret});
        }

        // 确保任何返回路径都会释放 SDK 帧缓存
        struct FrameGuard {
            ImvApi& api;
            IMV_HANDLE handle;
            IMV_Frame* frame;
            ~FrameGuard() {
                if (handle != nullptr && frame != nullptr) {
                    (void)api.ReleaseFrame(handle, frame);
                }
            }
        } guard{api_, handle_, &frame};

        // status != 0 表示丢包/图像错误，不能把坏帧送进检测和 PnP
        if (frame.frameInfo.status != 0) {
            return std::unexpected(
                CameraError{"bad frame status", static_cast<int>(frame.frameInfo.status)});
        }

        // blockId 是相机侧帧号，用它检测 SDK 内部丢帧；host seq 只在成功取帧时递增，
        // 检测不到相机内部丢帧。
        const uint64_t block_id = frame.frameInfo.blockId;
        if (block_id != 0) {
            if (last_block_id_ != 0 && block_id > last_block_id_ + 1) {
                SPDLOG_WARN(
                    "dahua dropped {} frame(s): last block={} current={}",
                    block_id - last_block_id_ - 1, last_block_id_, block_id);
            }
            last_block_id_ = block_id;
        }

        const int width  = static_cast<int>(frame.frameInfo.width);
        const int height = static_cast<int>(frame.frameInfo.height);
        if (width <= 0 || height <= 0) {
            return std::unexpected(CameraError{"get frame: invalid resolution"});
        }

        // 直接让 SDK 转码到 cv::Mat 自己的内存，避免额外的 new/delete 和 clone
        cv::Mat bgr(height, width, CV_8UC3);
        if (bgr.empty()) {
            return std::unexpected(CameraError{"get frame: allocate image failed"});
        }

        IMV_PixelConvertParam convert{};
        convert.nWidth        = static_cast<unsigned int>(width);
        convert.nHeight       = static_cast<unsigned int>(height);
        convert.ePixelFormat  = frame.frameInfo.pixelFormat;
        convert.pSrcData      = frame.pData;
        convert.nSrcDataLen   = frame.frameInfo.size;
        convert.nPaddingX     = frame.frameInfo.paddingX;
        convert.nPaddingY     = frame.frameInfo.paddingY;
        convert.eBayerDemosaic = demosaicEdgeSensing;
        convert.eDstPixelFormat = gvspPixelBGR8;
        convert.pDstBuf        = bgr.data;
        convert.nDstBufSize    = static_cast<unsigned int>(bgr.total() * bgr.elemSize());

        ret = api_.PixelConvert(handle_, &convert);
        if (ret != IMV_OK) {
            return std::unexpected(CameraError{"pixel convert", ret});
        }

        // 与海康驱动保持一致的图像后处理
        if (profile_.invert_image) {
            cv::flip(bgr, bgr, -1);
        }
        switch (profile_.rotate_type) {
        case RotateType::None: break;
        case RotateType::Clockwise90: cv::rotate(bgr, bgr, cv::ROTATE_90_CLOCKWISE); break;
        case RotateType::Clockwise180: cv::rotate(bgr, bgr, cv::ROTATE_180); break;
        case RotateType::Clockwise270:
            cv::rotate(bgr, bgr, cv::ROTATE_90_COUNTERCLOCKWISE);
            break;
        }

        // 以最终输出 Mat 的尺寸为准：90/270 旋转后宽高会交换
        width_  = bgr.cols;
        height_ = bgr.rows;
        return bgr;
    }

    [[nodiscard]] std::tuple<int, int> get_width_height() const noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        return {width_, height_};
    }

    [[nodiscard]] bool valid() const noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        return handle_ != nullptr && api_.IsOpen(handle_) && grabbing_ && api_.IsGrabbing(handle_);
    }

    [[nodiscard]] std::expected<void, CameraError> stop_grabbing() noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        if (handle_ == nullptr) {
            return {};
        }
        if (grabbing_) {
            int ret = api_.StopGrabbing(handle_);
            grabbing_      = false;
            last_block_id_ = 0;
            if (ret != IMV_OK) {
                return std::unexpected(CameraError{"stop grabbing", ret});
            }
        }
        return {};
    }

    void close() noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        if (handle_ == nullptr) {
            return;
        }
        if (grabbing_) {
            (void)api_.StopGrabbing(handle_);
            grabbing_ = false;
        }
        if (api_.IsOpen(handle_)) {
            (void)api_.Close(handle_);
        }
        (void)api_.DestroyHandle(handle_);
        handle_        = nullptr;
        last_block_id_ = 0;
    }

private:
    [[nodiscard]] std::expected<void, CameraError>
        set_double(const char* name, double value, bool required) noexcept {
        if (!api_.FeatureIsAvailable(handle_, name)) {
            if (required) {
                return std::unexpected(CameraError{fmt::format("feature '{}' not available", name)});
            }
            return {};
        }

        // 复用海康参数时，数值可能超出大华相机的可调范围，这里做一次钳制
        double clamped = value;
        double min_value = 0.0;
        double max_value = 0.0;
        if (api_.GetDoubleFeatureMin(handle_, name, &min_value) == IMV_OK
            && api_.GetDoubleFeatureMax(handle_, name, &max_value) == IMV_OK
            && max_value > min_value) {
            clamped = std::clamp(value, min_value, max_value);
            if (clamped != value) {
                SPDLOG_WARN(
                    "dahua feature '{}' value {} clamped to [{}, {}]", name, value, min_value,
                    max_value);
            }
        }

        int ret = api_.SetDoubleFeatureValue(handle_, name, clamped);
        if (ret != IMV_OK) {
            return std::unexpected(CameraError{fmt::format("set feature '{}'", name), ret});
        }
        return {};
    }

    [[nodiscard]] std::expected<void, CameraError>
        set_enum(const char* name, const char* value, bool required) noexcept {
        if (!api_.FeatureIsAvailable(handle_, name)) {
            if (required) {
                return std::unexpected(CameraError{fmt::format("feature '{}' not available", name)});
            }
            return {};
        }
        int ret = api_.SetEnumFeatureSymbol(handle_, name, value);
        if (ret != IMV_OK) {
            return std::unexpected(CameraError{fmt::format("set feature '{}'", name), ret});
        }
        return {};
    }

    ImvApi& api_{ImvApi::instance()};
    IMV_HANDLE handle_{nullptr};
    bool grabbing_{false};
    int width_{0};
    int height_{0};
    uint64_t last_block_id_{0};
    CameraProfile profile_{};
    mutable std::mutex mutex_;
};

ImageCapturer::ImageCapturer() noexcept
    : impl_(std::make_unique<Impl>()) {}

ImageCapturer::~ImageCapturer() noexcept = default;

std::expected<std::unique_ptr<ImageCapturer>, CameraError>
    ImageCapturer::create(const CameraProfile& profile, const char* user_defined_name) noexcept {
    auto capturer = std::unique_ptr<ImageCapturer>(new ImageCapturer());
    if (auto result = capturer->impl_->init(profile, user_defined_name); !result) {
        return std::unexpected(result.error());
    }
    return capturer;
}

std::expected<cv::Mat, CameraError>
    ImageCapturer::read(std::chrono::milliseconds timeout) noexcept {
    return impl_->read(timeout);
}

std::expected<std::tuple<int, int>, CameraError>
    ImageCapturer::get_width_height() const noexcept {
    auto [width, height] = impl_->get_width_height();
    if (width <= 0 || height <= 0) {
        return std::unexpected(CameraError{"camera resolution is not available"});
    }
    return std::make_tuple(width, height);
}

bool ImageCapturer::valid() const noexcept {
    return impl_->valid();
}

std::expected<void, CameraError> ImageCapturer::stop_grabbing() noexcept {
    return impl_->stop_grabbing();
}

} // namespace dahua
