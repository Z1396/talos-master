// 框架启动核心头文件
#include "fcs/runtime/boot.hpp"                   // 系统核心启动引导函数 fcs::boot
#include "fcs_visualization/foxglove_sink.hpp"    // Foxglove 可视化数据接收器
#include "fcs_visualization/foxglove_systems.hpp" // Foxglove 对应调度系统注册
#include "runtime/build_info.hpp"                 // 编译构建信息（Git分支、提交ID、编译时间等）
#include "runtime/config_loader.hpp"              // 配置文件加载器（解析 TOML 配置）
// SchedulerError 的 fmt formatter 特化，隐式依赖不可移除
#include "scheduler/error_formatter.hpp" // IWYU pragma: keep
#include "scheduler/scheduler.hpp"       // 核心任务调度器 talos::Scheduler
#include "spdlog_hook.hpp"               // 日志库 spdlog 初始化、标准流重定向钩子

// 标准库依赖
#include <atomic>  // 原子变量：线程安全标记，无锁跨线程通信
#include <chrono>  // 时间戳、时长计算，用于计时、休眠
#include <csignal> // 操作系统信号捕获（Ctrl+C、进程终止信号）
#include <cstdlib> // EXIT_SUCCESS / EXIT_FAILURE
#include <thread>  // 标准线程库，创建独立监听线程
#include <variant> // 变体类型，用于区分不同后端硬件配置

/**
 * @namespace 匿名命名空间
 * 作用：全局变量、工具函数仅当前文件可见，避免命名污染
 */
namespace {

/**
 * @brief 全局原子标记：请求程序退出
 * atomic 保证多线程读写安全，无需额外互斥锁
 */
std::atomic<bool> g_shutdown_requested{false};

/**
 * @brief 系统信号回调函数
 * 捕获操作系统下发的终止信号，置位退出标记
 * @param sig 信号值（未使用）
 */
void signal_handler(int /*sig*/) {
    // 内存序 release：保证本次写操作对后续读线程可见
    // 另一边必须用 memory_order_acquire（load 加载）acquire 屏障：load 之后的代码，不能被重排到
    // load 前面。
    /*Release 写：前面的不许往后跑
    Acquire 读：后面的不许往前跑
    Release 配 Acquire，建立线程间可见性同步*/
    g_shutdown_requested.store(true, std::memory_order_release);
}

} // namespace

/**
 * @brief 条件编译：若未定义 TALOS_DISABLE_PROGRAM_MAIN，则编译主函数
 * 作用：支持单元测试/动态库模式下禁用默认 main 函数，避免冲突
 */
#ifndef TALOS_DISABLE_PROGRAM_MAIN

/**
 * @brief 程序入口函数
 * 整体启动流程：
 * 1. 注册系统退出信号
 * 2. 初始化日志系统
 * 3. 加载构建信息、打印版本
 * 4. 解析 TOML 配置文件
 * 5. 初始化 Foxglove 可视化（ROS 生态可视化工具，用于机器人调试、数据回看）
 * 6. 执行框架引导初始化 fcs::boot
 * 7. 启动独立线程监听退出信号
 * 8. 运行核心调度器
 * 9. 等待监听线程退出、收尾、打印运行结果
 */
int main() {
    // ===================== 1. 注册系统信号处理器 =====================
    // 捕获 Ctrl+C 信号
    // std::signal(SIGINT, signal_handler) 注册 Ctrl+C 信号处理函数一运行就会一直监听不会阻塞程序执行
    std::signal(SIGINT, signal_handler);
    // 捕获进程终止信号（kill 命令、系统关闭等）
    std::signal(SIGTERM, signal_handler);

    // ===================== 2. 初始化日志与标准流重定向 =====================
    init_logger();  // 初始化 spdlog 日志器，配置日志级别、输出路径、格式
    hook_cstream(); // 劫持标准输出/标准错误流，统一重定向到日志系统、。

    // 记录程序启动时间点，用于统计整体初始化耗时
    const auto start = std::chrono::system_clock::now();

    // ===================== 3. 打印项目编译构建信息 =====================
    const auto build = fcs::build_info();
    // 输出：Git分支、编译日期、Git提交哈希、编译主机
    SPDLOG_INFO(
        "build version={}@{} git={} host={}", build.git_branch, build.build_date, build.git_commit,
        build.build_host);

    // ===================== 4. 加载配置文件 at_vision.toml =====================
    // 加载视觉业务对应的 TOML 配置文件得到一个 expected 对象，承载配置文件解析结果或错误信息。
    auto config = fcs::load_config("at_vision.toml");
    // 配置加载失败：打印致命日志，直接退出程序
    if (!config) {
        SPDLOG_CRITICAL("{}", config.error());
        return 1;
    }

    // ===================== 5. 提前提取可视化配置 =====================
    // 注释说明：fcs::boot 会消费主配置，而 Foxglove 属于独立可视化库
    // 必须在 boot 之前单独取出可视化配置，防止配置被释放/覆盖
    // config->foxglove 为什么可以用->
    // 因为 config 是一个 expected 对象，*config 是一个结构体指针，*config->foxglove 是一个结构体。
    // 所以可以用->
    // 如果用*，就会报错，因为*config 是一个结构体指针，不能用* 解引用。
    auto foxglove_cfg = config->foxglove;

    // ===================== 6. 创建核心调度器实例 =====================
    // 使用配置文件中的调度器参数（周期、线程数、优先级、任务拓扑等）初始化调度器
    // 在
    talos::Scheduler scheduler(config->scheduler);

    // ===================== 7. 初始化 Foxglove 可视化模块 =====================
    // 判断配置是否启用可视化功能
    if (foxglove_cfg.enabled) {
        // 创建 Foxglove 服务实例（返回 expected，承载结果或错误信息）
        auto server_result = fcs::visualization::create_foxglove_server(foxglove_cfg);
        if (server_result) {
            // 服务创建成功：转移所有权到智能指针
            /*std::move 本质只有一句话
            std::move(任意变量) 功能：不管你传进去是左值还是右值，强制转换成右值引用。
            它和 * 没有绑定关系，* 只是解 expected/ 智能指针拿出内部对象。
            区分两个东西不要混：
            *x：解引用运算符，取出容器内部存储的实体，结果一定是左值；
            std::move(val)：把 val 转右值引用。*/
            /*因为标准库 专门为这个转换写了一个构造函数 ——`shared_ptr` 有一个接收`unique_ptr&&` 的移动构造：
            unique_ptr<FoxgloveServer> ──移动构造──> shared_ptr<FoxgloveServer>
            1. 接管裸指针：FoxgloveServer* 从 unique_ptr 手里转到 shared_ptr（指针值原样搬）
            2. 创建控制块：shared_ptr 额外分配一块"引用计数"内存，初始 count = 1
            3. 释放源：unique_ptr 置空（此后它不再是所有者，析构时不会 delete）
            效果就是 所有权模式从“独占”平滑升级为“共享” ：*/
            std::shared_ptr<fcs::visualization::FoxgloveServer> server = std::move(*server_result);

            // 挂载数据接收器：业务数据转发至 Foxglove 服务
            fcs::visualization::attach_foxglove_sink(*server);

            // 将 Foxglove 服务作为全局资源插入 ECS World，供所有系统访问
            scheduler.world().insert_resource(server);

            // 注册 Foxglove 对应的调度系统（数据发布、话题转换、帧转换等任务）
            // 第二个参数：判断后端硬件类型，区分不同机器人设备的适配逻辑
            /*  std::holds_alternative<T>(var)	判断当前是否存 T，返回 bool	分支判断、if 条件
                std::get<T>(var)	取出 T 类型的值，类型不匹配抛异常	已确认类型后取值
                std::get_if<T>(&var)	取 T 的指针，不匹配返回 nullptr	不想抛异常、安全取值

                2. 执行流程
                编译阶段：编译器校验 DaedalusConfig 是否在 backend 的 variant
               类型列表中，不在直接编译报错； 运行阶段：variant
               内部维护一个类型索引下标，holds_alternative 对比下标是否对应
               DaedalusConfig，无内存拷贝，性能极高； 返回布尔结果供 if/else 分支使用。*/
            fcs::visualization::register_foxglove_systems(
                std::holds_alternative<fcs::hardware::DaedalusConfig>(config->backend), scheduler,
                &scheduler);

            // 根据传输类型打印启动信息
            if (foxglove_cfg.transport == fcs::FoxgloveTransport::WebSocket) {
                // WebSocket 模式：实时在线可视化（Foxglove Studio 网页/客户端连接）
                SPDLOG_INFO(
                    "Foxglove WebSocket enabled on ws://{}:{}", foxglove_cfg.host,
                    foxglove_cfg.port);
            } else {
                // MCAP 文件模式：离线录制数据，事后回放分析
                SPDLOG_INFO("Foxglove MCAP enabled at {}", foxglove_cfg.mcap_path);
            }
        } else {
            // 服务创建失败：打印警告，可视化功能降级关闭
            SPDLOG_WARN(
                "Foxglove transport failed to initialize: {}. Visualization disabled",
                server_result.error());
        }
    } else {
        // 配置显式关闭可视化
        SPDLOG_INFO("Foxglove visualization disabled by config");
    }

    // ===================== 8. 执行框架全局引导初始化 =====================
    // 加载所有业务系统、组件、通道、时序逻辑，完成整个机器人框架初始化
    // 传入调度器 + 转移配置对象所有权
    /*3. 等价传统写法（C++11/14，更啰嗦）
    auto r = fcs::boot(scheduler, std::move(config.value()));
    if (!r)
    {
        // 错误处理
    }*/
    if (auto r = fcs::boot(scheduler, std::move(config.value())); !r) {
        // 引导初始化失败，致命错误，退出程序
        SPDLOG_CRITICAL("{}", r.error());
        return 1;
    }

    // 统计并打印整体初始化耗时
    SPDLOG_INFO(
        "init done. ({}ms)", std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::system_clock::now() - start)
                                 .count());

    // ===================== 9. 启动独立线程：监听退出信号 =====================
    // 原子标记：标记调度器是否已运行结束
    std::atomic<bool> scheduler_finished{false};

    // 新建后台监听线程
    // &scheduler, &scheduler_finished: 引用捕获相当于传递指针，确保线程内可以访问调度器状态
    std::thread shutdown_watcher([&scheduler, &scheduler_finished]() {
        bool shutdown_logged = false; // 保证“收到退出信号”日志只打印一次
        // 循环监听：调度器未结束则持续轮询 
        while (!scheduler_finished.load(std::memory_order_acquire)) {
            // 读取全局退出标记
            if (g_shutdown_requested.load(std::memory_order_acquire)) {
                // 仅首次触发时打印日志
                if (!shutdown_logged) {
                    SPDLOG_INFO( // NOLINT(bugprone-lambda-function-name)
                        "shutdown signal received, stopping scheduler...");
                    shutdown_logged = true;
                }
                // 调用调度器停止接口：优雅停止所有周期任务、线程
                scheduler.stop();
            }
            // 休眠 50ms，降低 CPU 占用，避免死循环空转
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    });

    // ===================== 10. 启动核心调度器（主业务循环） =====================
    // 阻塞执行：调度器开始周期运行所有系统、任务
    const auto result = scheduler.run();

    // 标记调度器已退出，唤醒监听线程退出循环
    scheduler_finished.store(true, std::memory_order_release);

    // 等待监听线程正常退出，防止线程残留
    if (shutdown_watcher.joinable()) {
        shutdown_watcher.join();
    }

    // ===================== 11. 收尾检查 =====================
    // 调度器异常退出：打印致命日志
    if (!result) {
        SPDLOG_CRITICAL("run scheduler: {}", result.error());
        if (result.error() == talos::SchedulerError::SystemException) {
            SPDLOG_CRITICAL("system exception: {}", scheduler.last_system_error());
        }
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}

#endif

/*
                       启动期调用链                                    
main.cpp
  ├─ load_config() ───────────────────> RuntimeConfig
  ├─ Scheduler scheduler(cfg) ─────────> Scheduler + World
  ├─ create_foxglove_server() ─────────> FoxgloveServer
  ├─ world.insert_resource(server) ────> World 持有
  ├─ fcs::boot(scheduler, config)
  │     ├─ world.emplace_resource<CoordinateSystem>()
  │     ├─ std::visit(backend) ─────────> init_coordinate_system + 弹道资源
  │     ├─ setup_l1() ─────────────────> HIK 相机 + camera_reader 系统
  │     ├─ create_detector_backend_handle() ─> ONNX/TensorRT 后端
  │     ├─ register_detection_systems() ─> L2 系统 × 3
  │     ├─ register_tracker_systems() ──> L3 系统 × 3
  │     ├─ register_l4_planning_systems() ─> L4 系统 × 2
  │     ├─ register_enhanced_weapon_system() ─> L5 系统
  │     ├─ register_quanta_stream_systems() ─> H.265 视频流
  │     └─ scheduler.build() ──────────> 拓扑分析 + 线程池 + 冻结
  │
  └─ scheduler.run() ─────────────────> 阻塞启动所有线程
        ├─ fixed_rate 线程组
        │     └─ camera_reader: camera->recv() → cam_out.write()
        │                                    ↓
        └─ compute 线程池（TBB）
              ├─ armor_detection: img_in.read() → detector->infer() → det_out.write()
              ├─ armor_tracker:   det_in.read() → tracker->update() → trk_out.write()
              ├─ aimer:           trk_in.read() → aimer->aim()      → ctrl_out.write()
              └─ fire_control:    ctrl_in.read() → fc->decide()     → wpn_out.write()
                                                                          ↓
                                                                     云台/电调/开火*/