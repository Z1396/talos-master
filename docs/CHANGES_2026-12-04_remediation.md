# 本次大规模代码变更说明（2026-12-04 审查整改）

> 适用仓库：`/home/pldx/Desktop/talos-master`
> 变更范围：架构评审整改队列 Task 1～22 + 两轮独立评审整改
> 工作区状态：**未提交 git**，全部改动保留在工作区，共 **54 个已跟踪文件被修改、15 个新文件**。

---

## 0. 总览

本次变更来自一轮“全面架构与代码设计评审”，目标不是新增业务玩法，而是修复可靠性、实时性、架构边界和构建可复现性问题。核心目标可以概括为五条：

1. **故障必须可见**：系统抛异常、测试失败、调度器退出，都必须反映到退出码或错误信息，不能静默通过。
2. **实时任务不能补跑历史周期**：定频线程被阻塞后只处理当前周期，不突发补偿。
3. **火控失效必须关闭**：上游断流、时间戳异常、TF 失败、数值非有限时，禁止开火并输出安全 Hold。
4. **跨层契约唯一、依赖方向可控**：消除 L1→L5 反向依赖，重复实现合并，依赖可见性收紧。
5. **构建可复现、可验证**：第三方缓存强制 SHA-256、覆盖率参数真正生效、无硬件 CI 可运行。

最终验证基线：

- Clang 21 全新目录构建：**192/192 目标成功**
- 全量 CTest：**31/32 个测试可执行目标通过**
- 唯一失败：`ldm_detector_solver_test` 中 3 个依赖 `datasets/ldm/4pair`、`datasets/ldm/3-4pair` 的用例，因数据集缺失而 `images.empty()`，非算法回归
- 独立评审：R1 = fail（4 项整改 + 1 项建议）→ 全部整改 → R2 = pass

> 注意：工作区里还有两处**你本人临时改的配置**，不是本次代码整改内容：
> - `at_vision.toml`：`backend = "ImuOnly"` → `"Daedalus"`
> - `config/vision_base.toml`：`detect_color = "Red"` → `"Blue"`
>
> 文档第 7 节单独说明。若仿真敌方是红色，请把 `detect_color` 改回 `Red`。

---

## 1. 新增内容清单

### 1.1 新增源文件与头文件

| 文件 | 作用 | 关键接口/内容 |
|---|---|---|
| `src/fcs/core/control_contracts.hpp` | L5 输出、L1 下发共同依赖的**唯一控制契约**，消除 L1 直接包含 L5 的反向依赖 | `TrajectoryPlanSample`、`WeaponVisualizationDebugData`、`WeaponCommand` |
| `src/fcs/L2_perception/armor/backends/traditional_postprocess.hpp` | 传统装甲检测的“分类 → 统一过滤”可测试管线 | `ClassificationDebug`、`classify_detections()`、`should_keep_detection()`、`filter_classified_detections()`、`process_detections()` |
| `src/fcs/L2_perception/ldm/ldm_matching.hpp` | LDM 灯条不重叠配对的统一有界核心，供两条业务路径复用 | `PairCandidate`、`MatchResult`、`better_match()`、`GreedyMatchResult`、`kExactMatchingMaxBlobs = 12`、`greedy_match_pairs()`、`select_pair_indices()` |
| `src/fcs/L5_weapon/enhanced/weapon_safety.hpp` | 火控失效安全的统一原因、Hold 指令和时效判定 | `kSafetyReason*` 常量、`weapon_aim_finite()`、`disable_weapon_motion()`、`make_safe_hold_command()`、`invalidate_for_safety()`、`intent_timestamp_fresh()` |
| `crates/primitive/src/primitive/shared_triple_buffer_ops.hpp` | 跨进程三缓冲原子操作的单一实现，供 Daedalus 与 Chiral 共用 | `SharedTripleBufferOps<BufferType, SlotType>`、`SHM_FLAG_NEW=0x80`、`SHM_INDEX_MASK=0x03`、`borrow_mut()`、`publish()`、`borrow()`、`has_new_data()` |
| `crates/scheduler/src/scheduler/scheduler_mermaid.cpp` | 从 `scheduler.cpp` 拆出的 Mermaid 导出实现 | `print_mermaid_wake_chains()`、`print_mermaid_data_flow()`、`print_mermaid_execution_levels()` 及标签/统计辅助 |
| `src/fcs/tests/weapon_safety_test.cpp` | 火控失效安全与输出门禁测试（7 项） | 陈旧/未来时间戳、非有限角度、非法开火、安全 Hold、TF 缺失、陈旧轨迹 |
| `src/fcs/tests/traditional_postprocess_test.cpp` | 传统检测“先分类后过滤”回归测试（5 项） | 全量分类、单个分类失败、空数字图、类型过滤顺序、空集合 |
| `src/fcs/tests/backend_capabilities_test.cpp` | 后端能力分支测试（4 项） | Direct / CameraOnly / ImuOnly / Daedalus 的相机、MCU、武器算法开关 |
| `crates/scheduler/tests/deadline_schedule_test.cpp` | 定频逾期不补跑测试（1 项） | 长阻塞后不出现历史 tick 突发 |
| `crates/scheduler/tests/system_exception_test.cpp` | 系统异常边界测试（4 项） | 定频/计算系统异常、未知异常、正常停止 |
| `scripts/check_architecture.py` | 分层 include 方向静态检查 | 阻断 L1→L5；登记 L3→L2、L4→L2、L5→L4 历史例外 |
| `scripts/check_model_assets.py` | 当前配置引用的模型/标签路径存在性检查 | 校验 `model_path`、`engine_path`、`classifier_model_path`、`label_path` |
| `scripts/talos.env.example` | systemd 部署环境变量模板 | `TALOS_ROOT`、`TALOS_BIN`、可选 `LD_LIBRARY_PATH` |
| `.github/workflows/no-hardware-ci.yml` | 无硬件 CI：Clang 安装、构建、静态检查、非硬件测试 | 排除硬件/数据集测试，补跑 LDM 非数据集回归 |

### 1.2 新增函数/接口（按文件）

| 文件 | 新增接口 | 作用 |
|---|---|---|
| `crates/scheduler/src/scheduler/scheduler.hpp` | `last_system_error()`、`execute_system()` | 记录首个系统异常；统一捕获定频/计算系统异常 |
| 同上 | `FixedRateStats::deadline_miss_count`、`skipped_tick_count` | 逾期次数与放弃补偿的 tick 数 |
| `crates/scheduler/src/scheduler/error.hpp` | `SchedulerError::SystemException` | 运行期系统异常的稳定错误码 |
| `src/fcs/L2_perception/ldm/ldm_detector.hpp` | `build_light_pairs_for_test()` | 直接验证生产 `build_light_pairs()` 的大聚类分支 |
| `src/fcs/runtime/l1_l2_setup.hpp` | `BackendCapabilities`、`backend_capabilities()` | 把后端差异（相机/MCU/武器算法）变成可测试纯函数 |
| `src/fcs/runtime/boot.cpp` | `initialize_vision_resources()`、`register_algorithm_systems()` | 启动资源注入与 L2～L5 注册的等价提取 |
| `src/fcs/L1_sensor/output_interface.hpp` | `valid_weapon_output()` | 输出前校验有限性和开火距离 |
| `crates/quanta/.../ffmpeg_encode_backend.cpp` | `set_frame_key_flag()` | 兼容 FFmpeg 新旧关键帧 API |
| `cmake/fetch-content-helper.cmake` | `_verify_archive_sha256()` | 本地缓存与下载包统一摘要校验 |

### 1.3 新增构建选项/配置项

| 名称 | 默认值 | 作用 |
|---|---|---|
| `TALOS_REDACT_BUILD_PATHS` | `ON` | 将二进制内 `__FILE__`/调试路径中的项目绝对路径映射为相对路径 |
| `ENABLE_COVERAGE` | `OFF` | 真正启用覆盖率插桩：Clang 用 `-fprofile-instr-generate -fcoverage-mapping`，GCC 用 `--coverage` |
| `TALOS_ENABLE_CUDA_PREPROCESS` | `OFF` | 仅在显式开启且找到 CUDA 时编译 `letterbox.cu` |
| `TALOS_BTBN_FFMPEG_ARCHIVE_SHA256` | x86_64 有固定摘要，其他平台为空 | BtbN FFmpeg 包摘要；为空则回退系统 FFmpeg |
| `ONNXRUNTIME_ARCHIVE_SHA256` | x86_64 有固定摘要，其他平台为空 | ONNX Runtime 包摘要；非 x64 平台必须显式提供 |
| `FOXGLOVE_ARCHIVE_SHA256` | 按平台登记 | Foxglove 预编译 SDK 摘要 |
| `<NAME>_ARCHIVE_SHA256` | 按依赖登记 | `fetch_dependency` 的通用 ZIP 摘要入口 |
| `crate(... PUBLIC_DEPS/PRIVATE_DEPS)` | 无 | CMake crate 依赖可见性拆分 |
| `WeaponControllerConfig::intent_timeout_s` | `0.1` 秒 | 超过该时长未收到新控制意图则输出安全 Hold |

---

## 2. 原有代码的修改与重构

### 2.1 调度器与基础设施

| 文件/位置 | 变更 | 原因 |
|---|---|---|
| `crates/scheduler/src/scheduler/system/system.hpp` `SystemBase::run` | 移除 `noexcept` | 允许系统抛异常，由调度器边界统一捕获，避免 `std::terminate` |
| `crates/scheduler/src/scheduler/rclcompat/system.hpp`、`timer_system.hpp` | 对应 `run()` 同步移除 `noexcept` | 与基类签名一致，异常可传播到调度器边界 |
| `crates/scheduler/src/scheduler/error.hpp` | 新增 `SystemException` | 让运行失败有稳定、可判断的错误码 |
| `crates/scheduler/src/scheduler/scheduler.cpp` `execute_system`（约 L603） | 新增统一异常捕获，记录系统名与 `what()`；未知异常也记录 | 避免一个系统异常导致进程崩溃或静默退出 |
| `scheduler.cpp` `Scheduler::run()`（约 L353） | 线程结束后若有 `last_system_error_`，返回 `SystemException` | 让调用方感知运行期失败 |
| `scheduler.cpp` 定频循环（约 L1020-1030） | 逾期时累计 `deadline_miss_count`、`skipped_tick_count`，并把 `next_tick` 重置到当前完成时刻 | 阻塞后不补跑历史 tick，避免“突发补偿”打爆下游 |
| `scheduler.cpp` `get_stats_json()`（约 L876） | 输出 `deadline_misses`、`skipped_ticks` | 让逾期行为可观测 |
| `scheduler.cpp` Mermaid 导出（约 950 行） | 三个导出函数及辅助结构整体移至 `scheduler_mermaid.cpp` | 降低单文件体量，职责拆分；函数正文未改 |
| `scheduler.cpp` `run_compute_selective()`（约 L1238/L1259） | 计算系统统一经 `execute_system()` 执行 | 计算路径也有异常边界 |
| `crates/scheduler/src/scheduler/scheduler.hpp` | 新增统计字段、错误访问器、异常记录锁 | 支撑上述行为 |
| `crates/scheduler/src/scheduler/world.hpp` | `lifetime_token_` 默认初始化 `make_shared<WorldLifetimeToken>()` | 修复未初始化导致 `ResourceAccessor` 校验失败 |
| `crates/scheduler/CMakeLists.txt` | `DEPS` 拆为 `PUBLIC_DEPS`/`PRIVATE_DEPS`，`spdlog` 补为公开依赖 | 公开头文件需要 spdlog；TBB/JSON/magic_enum 仅实现使用 |

### 2.2 L1 传感器/输出

| 文件/位置 | 变更 | 原因 |
|---|---|---|
| `src/fcs/L1_sensor/output_interface.hpp` | 从包含 `L5_weapon/fire_control.hpp` 改为包含 `core/control_contracts.hpp`；声明 `valid_weapon_output()` | 消除 L1→L5 反向依赖 |
| `src/fcs/L1_sensor/output_interface.cpp` `send()` | 输出前校验角度/前馈有限，开火时距离必须有限且非负；不合法直接拒绝并打日志 | 防止 NaN、默认值或降级值被下位机当作有效指令 |
| `src/fcs/L5_weapon/fire_control.hpp` | 原结构体定义迁移到 `core/control_contracts.hpp`，本文件仅兼容转发包含 | 契约唯一归属，旧包含路径仍可用 |

### 2.3 L2 感知

| 文件/位置 | 变更 | 原因 |
|---|---|---|
| `src/fcs/L2_perception/armor/backends/traditional.cpp` `TraditionalBackend::detect_impl()` 步骤5 | 由“边分类边 erase”改为 `traditional_detail::process_detections()`：先对全部候选分类，再统一过滤 | 旧逻辑在循环中 `erase` 会移动索引、跳过候选，且未分类候选可能被提前删除 |
| `src/fcs/L2_perception/ldm/ldm_detector.cpp` 投影配对路径（约 L954） | 删除本地 DP/回溯实现，改用 `ldm_detail::select_pair_indices()` | 与普通配对路径共用同一核心，消除重复 |
| `ldm_detector.cpp` 普通灯对路径（约 L1313） | 同上，构造 `matching_candidates` 后调用共享核心 | 统一“配对数优先、总分次之”的择优语义 |
| `ldm_detector.cpp`（约 L1601） | 新增 `build_light_pairs_for_test()`，委托生产 `build_light_pairs()` | 让测试覆盖真实大聚类分支，而不是只测 helper |
| `src/fcs/L2_perception/ldm/ldm_detector.hpp` | 声明测试入口 | 同上 |

### 2.4 L4 瞄准规划

| 文件/位置 | 变更 | 原因 |
|---|---|---|
| `src/fcs/L4_planning/aimer/aimer_systems.cpp` `CandidateEvaluation`（约 L131） | `L3::TrackerOutput tracker` 值成员改为 `const L3::TrackerOutput* tracker` | 热路径避免每个候选深拷贝跟踪输出；指针只在当前调用期有效 |
| `aimer_systems.cpp` 构造/使用点（约 L837、L881、L886、L1156、L1160） | 改为取地址/解引用 | 配合非拥有视图 |
| `src/fcs/L4_planning/aimer/armor_target_decider.hpp`（约 L64） | 决策器候选改为非拥有指针 | 避免再次拷贝 |
| `armor_target_decider.cpp`（约 L76-132 两处比较器） | `tracker.` 改为 `tracker->` | 配合指针成员 |
| `src/fcs/L4_planning/aimer/aimer.cpp` `select_armor_id()`（约 L227） | `delta_angles` 改为 `std::array<double, N>`；删除 `filter_front_window`；新增 `build_delta_angles()` 数组版；`pick_best_by_min_delta()` 模板数组版 | 消除每帧临时 `std::vector` 堆分配，去掉失效的二次过滤函数 |
| `aimer.cpp` `select_armor_id()` 高层选择（约 L254-263） | `WholeCarPair` 且上下层高度差 > 5cm 时，前向窗口内优先奇数 ID（高层） | 补齐测试中“有高度差选高层”的契约，之前只有阶段标记没有选择逻辑 |
| `aimer.cpp` `aim_generic()`（约 L511-660） | 新增 `high_layer_pair`；高层资格用粗预测相位判定；前向窗口最优加入高层优先；`preferred_armor_id` 仍最高优先 | 避免慢速弹长时间外推使高层板失去候选资格；保持偏好 ID 不被高层规则覆盖 |
| `aimer.cpp` 粗选 ID（约 L646） | `rough_selected_armor_id` 改为“仅补偿系统延迟”的独立预测，不再复制最终 ID | 让粗选/精选职责分离，飞行时间交接可观测 |

### 2.5 L5 武器控制

| 文件/位置 | 变更 | 原因 |
|---|---|---|
| `src/fcs/L5_weapon/config.hpp` | 新增 `intent_timeout_s{0.1}` | 控制意图断流超时阈值可配置 |
| `src/fcs/L5_weapon/enhanced/weapon_systems.cpp` `enhanced_weapon_control`（约 L280 起） | 新增意图/轨迹时效检查、断流安全 Hold、TF 失败失效、NaN 失效 | 火控失效安全（fail-closed）：异常时禁火并保持 |
| `weapon_systems.cpp` `TrackCommand`/`ShotCommand` 分支 | 轨迹年龄超过 `reference_age_threshold_s` 拒绝；TF 失败 `invalidate_for_safety`；瞄准非有限值失效 | 防止使用过期/无效参考轨迹开火 |
| `src/fcs/L5_weapon/fire_control.hpp` | 改为兼容转发头 | 契约迁移 |

### 2.6 运行时与启动

| 文件/位置 | 变更 | 原因 |
|---|---|---|
| `src/fcs/runtime/boot.cpp`（约 L160/L172） | 提取 `initialize_vision_resources()` 与 `register_algorithm_systems()`，`boot()` 调用它们 | 降低启动函数体量；保持原注册顺序和系统名 |
| `boot.cpp`（约 L373） | 用 `runtime::backend_capabilities(config.backend)` 替代局部 `std::get_if` | 后端能力判断单一来源，可单测 |
| `src/fcs/runtime/l1_l2_setup.hpp` | 新增 `BackendCapabilities` / `backend_capabilities()` | Direct / CameraOnly / ImuOnly / Daedalus 分支纯函数化 |
| `src/fcs/runtime/config_loader.cpp`（约 L211） | `foxglove.transport="Mcap"` 时强制要求 `mcap_path` 非空 | 启动前拦截无效配置，避免运行期空路径 |
| `src/main.cpp`（约 L237-246） | `run()` 失败返回 `EXIT_FAILURE`；`SystemException` 额外打印 `last_system_error()` | 进程退出码反映真实失败，便于 systemd/脚本判断 |

### 2.7 硬件与并发原语

| 文件/位置 | 变更 | 原因 |
|---|---|---|
| `crates/hardware_daedalus/src/shm_triple_buffer.hpp` | 190 行独立 `TripleBufferOps` 实现替换为 `SharedTripleBufferOps` 别名；`ImageOps`/`PoseOps`/`GimbalOps` 保留 | 去重，保持共享内存布局和 CAS/内存序不变 |
| `crates/chiral/src/chiral/shm_triple_buffer.hpp` | 同上（约 96 行删除） | 同上 |
| `crates/chiral/src/chiral/navigation.hpp` | 补 `#include <chrono>` | 依赖收紧后头文件需自包含 |
| `crates/hardware_daedalus/CMakeLists.txt`、`crates/chiral/CMakeLists.txt` | 增加 `primitive` 依赖 | 新共享头文件所在库 |
| `crates/primitive/src/primitive/spmc_triple_buffer.hpp` | 类名 `SpmcTripleBuffer` → `SpmcLatestBuffer`，旧名为模板别名 | 名称与“单槽版本化、读写锁”实现一致 |
| `crates/hardware/at_gimbal/src/talos_gimbal/packet.hpp` | 修正下行 `target_yaw/pitch`、前馈单位注释为“度”；补充方向取负说明 | 原注释写 rad 与实际 `kRadToDeg` 下发不符 |

### 2.8 构建系统与部署

| 文件/位置 | 变更 | 原因 |
|---|---|---|
| `CMakeLists.txt` | 新增覆盖率编译/链接参数；ASan/TSan/覆盖互斥；CUDA 预处理选项；ONNX/OpenVINO 转 PRIVATE；CTest 工作目录/超时；路径脱敏选项 | 构建可验证、依赖可见性收紧、测试按部署约定读配置 |
| `cmake/crate-utils.cmake` | 支持 `PUBLIC_DEPS`/`PRIVATE_DEPS`；`DEPS` 保持 PUBLIC 兼容；INTERFACE 目标拒绝 PRIVATE_DEPS | 让库作者明确声明依赖边界 |
| `cmake/dependencies.cmake` | fmt/spdlog 改为固定版本官方 URL；fmt/spdlog/tomlplusplus/libusb 增加 SHA-256；Foxglove 按平台登记摘要 | 新克隆环境可重现；缓存被篡改时失败 |
| `cmake/fetch-content-helper.cmake` | 下载与本地缓存统一 SHA-256 校验；`FetchContent` 增加 `URL_HASH`；缺摘要直接失败 | 禁止未校验 ZIP 进入构建 |
| `cmake/fetch-onnxruntime.cmake` | 增加 `ONNXRUNTIME_ARCHIVE_SHA256`，x86_64 固定摘要，其他平台必须显式提供 | 避免未校验下载 |
| `cmake/ffmpeg.cmake` | BtbN 包必须匹配固定摘要；不匹配回退系统 FFmpeg；删除 latest checksum 下载函数 | 滚动 `latest` 不能作为不可变版本 |
| `cmake/compiler-spec.cmake` | `-fvectorize`/`-fslp-vectorize` 仅 Clang；GCC 使用 `-ftree-vectorize`/`-ftree-slp-vectorize` | 修复 GCC 下未知参数 |
| `cmake/test.cmake` | 删除重复 `ENABLE_COVERAGE` 声明与空日志分支 | 覆盖率参数统一由根配置应用 |
| `build.sh` | `REDACT_BUILD_OUTPUT` 映射到 `TALOS_REDACT_BUILD_PATHS`；文案改为“二进制源码路径脱敏” | 选项真正生效，名称不再误导 |
| `scripts/talos.service` | 支持 `/etc/talos/talos.env`、`TALOS_ROOT`/`TALOS_BIN`、可覆盖 User/Group | 部署路径/用户/环境可配置，保留 `/root/talos` 默认兼容 |

### 2.9 测试修改（既有测试）

| 文件 | 变更 | 原因 |
|---|---|---|
| `crates/scheduler/tests/scheduler_ecs_test.cpp` | 手写 `ERROR` 改为 `TEST_ERROR` 累加 `g_test_failures`；`main` 返回真实退出码 | 测试失败不再以 0 退出 |
| `crates/scheduler/tests/bevy_ecs_test.cpp` | `Scheduler scheduler(world)` → `Scheduler scheduler` | 适配当前调度器 API |
| `crates/scheduler/tests/primitives_test.cpp` | `SpmcTripleBuffer` 改用 `SpmcLatestBuffer`，加类型别名 `static_assert`；清理多余命名空间括号 | 新名称 + 兼容性验证 |
| `crates/toml/tests/reflection_test.cpp` | `toml/ext/core.hpp` → `toml/core.hpp`；注释修正 | 头文件已迁移，测试恢复可编译 |
| `crates/quanta/tests/stream_transport_test.cpp` | 缓冲深度测试改为按 `kFrameBufferDepth` 动态构造；超限测试显式传 6 分片 | 测试与实现常量（30 帧/15 分片）同步，保留原测试意图 |
| `src/fcs/tests/read_config_test.cpp` | 迁移到 `backend='Direct'/'Daedalus'`；使用 `std::get_if<DirectConfig>`；同步错误文案；完整复制基础配置后仅破坏 `backend_type` | 适配配置结构变更，避免无关字段先报错 |
| `src/fcs/tests/config_parse_test.cpp` | `yaw_log_k` 0.005→0.0005；`enable_luma_quantization` true→false；新增 `openvino_device=="GPU"` 断言 | 与当前 `vision_base.toml` 一致 |
| `src/fcs/tests/at_legacy_pnp_solver_test.cpp` | 测试模型 135×55mm → 132×52mm | 与生产 PnP 模型一致，消除约 9cm 深度偏差 |
| `src/fcs/tests/aimer_phase_test.cpp` | 新增 `wait_for_named_target_after()`；修正跳变测试输入为非零且可见的 1 号板；Manned 用例按目标名+时间戳等待；两个目标选择用例补 `set_following(false)`；正弦角速度用例 `sigma_a_yaw=40`；新增 WholeCarPair 偏好 ID 测试 | 消除测试前置条件缺失与最新值通道竞态，补齐选择契约 |
| `src/fcs/tests/ldm_detector_solver_test.cpp` | 新增 2 项 LdmMatching 测试（贪心 helper + 13 光斑生产入口） | 覆盖有界匹配真实分支、确定性与不重叠 |

---

## 3. 核心逻辑变化点与影响

这一节只列**行为会变化**的点，按影响面排序。

### 3.1 系统异常从“终止/静默”变为“受控停止 + 失败退出”

- **变化**：`SystemBase::run` 不再 `noexcept`；调度器用 `execute_system()` 捕获 `std::exception`/未知异常，记录 `系统名: 原因`；`run()` 返回 `SystemException`；`main` 打印后返回 `EXIT_FAILURE`。
- **影响**：
  - 任一业务系统抛异常会停止调度器，而不是 `std::terminate` 或继续带病运行。
  - systemd/脚本能通过退出码发现失败。
  - 以前依赖“吞异常继续跑”的临时调试行为不再成立。

### 3.2 定频逾期不补跑历史 tick

- **变化**：当一次执行完成时间 `finished > next_tick` 时，累计 `deadline_miss_count` 和 `skipped_tick_count`，并把 `next_tick` 设为 `finished`。
- **影响**：
  - 长时间阻塞后只执行当前一轮，不会瞬间连发 N 次“补账”。
  - 下游看到的频率会短暂下降，但不会出现时间戳密集的突发帧。
  - `/stats` JSON 新增 `deadline_misses`、`skipped_ticks`，可用于定位实时性问题。

### 3.3 火控失效安全（fail-closed）

新增判定链：

1. 控制意图时间戳为 0、过旧（`intent_timeout_s`）或明显来自未来 → 安全 Hold。
2. 超过 `intent_timeout_s` 没有新意图 → 只输出一次安全 Hold，避免重复刷指令。
3. `TrackCommand` 参考轨迹年龄超过 `reference_age_threshold_s` → 安全 Hold。
4. TF 查询失败 → `invalidate_for_safety`。
5. 云台角/角速度/角加速度非有限 → `invalidate_for_safety`。
6. L1 输出前再次校验：非有限直接丢弃；`fire=true` 但距离无效/负值直接拒绝。

**影响**：

- 任何上游异常都趋向“禁止开火、保持云台”，而不是继续使用旧值。
- 安全 Hold 的 `distance = -1.0`，并携带 `degradation_reason`，便于可视化定位原因。
- 在仿真/联调中如果时间戳源不稳定，可能表现为“可以跟但不开火”，需要检查 `last_system_error`、意图时间戳和 `degradation_reason`，这是设计预期。

### 3.4 传统检测：先分类，再统一过滤

- **变化**：旧代码在遍历 `detections` 的同时对同一容器 `erase`，且过滤发生在后续候选尚未分类之前；新代码先对全部候选分类，再用一次 `remove_if` 统一过滤。
- **影响**：
  - 不会因为索引移动而跳过候选，也不会把“尚未分类、默认 Invalid/0 置信度”的候选提前删掉。
  - 过滤条件本身未变（置信度阈值、`Invalid`、大/小装甲类型矛盾）。
  - 对传统后端更稳定；对 ONNX/TensorRT 路径无影响。

### 3.5 瞄准目标选择：高层优先、粗选/精选分离

- **变化**：
  1. 小数组替代临时 `std::vector`，候选不再深拷贝 `TrackerOutput`。
  2. `WholeCarPair` 且上下层高度差 > 0.05m：前向窗口内优先奇数 ID（高层）。
  3. `preferred_armor_id` 仍最高优先，不被高层规则覆盖。
  4. `rough_selected_armor_id` 使用“仅系统延迟”的预测；`selected_armor_id` 使用飞行时间迭代后的最终预测。
- **影响**：
  - 双板/有高度差目标会优先打高层，单层目标仍走最小角差。
  - 粗选与精选 ID 可能不同，这是职责分离，不是 bug；ROI/调试看粗选，实际瞄准/开火看精选。
  - 对既有单层目标、偏好锁定目标的行为保持不变。

### 3.6 LDM 大聚类匹配有界化

- **变化**：光斑数 ≤ 12 使用状态压缩 DP（最多 2^12 状态）；> 12 使用确定性贪心；两条业务路径共用 `select_pair_indices()`。
- **影响**：
  - 最坏情况不再分配 2^N 状态，避免大聚类导致内存/耗时爆炸。
  - 大聚类结果可能不是全局最优（贪心），但确定、可复现、不重复使用光斑。
  - 小聚类仍保持原来的“配对数优先、总分次之”最优语义。

### 3.7 跨层契约与依赖方向

- **变化**：`WeaponCommand` 等结构体唯一归属 `core/control_contracts.hpp`；L1 不再包含 L5；架构检查脚本阻断 L1→L5，并登记 6 条历史例外。
- **影响**：
  - 结构体字段布局未变，ABI 兼容。
  - 旧包含 `L5_weapon/fire_control.hpp` 仍可用（转发头）。
  - 新增 L1→L5、未登记的 L3→L2/L4→L2/L5→L4 依赖会被脚本拦截。

### 3.8 共享内存三缓冲去重

- **变化**：Daedalus/Chiral 各自维护的 `TripleBufferOps` 合并为 `SharedTripleBufferOps`；`SHM_FLAG_NEW`、`SHM_INDEX_MASK`、`exchange`/`compare_exchange_strong` 内存序保持不变。
- **影响**：
  - 共享内存布局与 ABI 不变。
  - 两端行为一致，减少“只修了一边”的风险。
  - 旧的 `ipc::TripleBufferOps` 名称通过别名保留。

### 3.9 构建可复现与依赖可见性

- **变化**：
  - 所有 ZIP 依赖必须有 SHA-256；缺失或篡改直接失败。
  - `crate()` 支持 PUBLIC/PRIVATE 依赖；ONNX Runtime、OpenVINO 改为 fcs 私有。
  - 覆盖率参数真正进入编译与链接；ASan/TSan/覆盖率互斥。
  - GCC 不再收到 Clang 专属 `-fvectorize`。
  - CI 不使用滚动 FFmpeg，使用系统 FFmpeg；LDM 非数据集测试单独运行。
- **影响**：
  - 干净克隆可以仅靠仓库 + 固定摘要重建；新增平台必须补摘要。
  - 第三方消费者不再被动获得 ONNX/OpenVINO 的 include/宏。
  - 本机 GCC 版本过旧（不支持 C++23 `<expected>`）仍无法构建，这是环境限制；项目实际使用 Clang。

### 3.10 启动、配置与部署

- **变化**：
  - `boot.cpp` 等价提取视觉资源注入与算法注册；三种后端共用 `backend_capabilities()`。
  - `foxglove.transport="Mcap"` 时 `mcap_path` 必填。
  - systemd 支持 `TALOS_ROOT`/`TALOS_BIN` 和 `/etc/talos/talos.env`。
  - CTest 统一从项目根目录运行，超时 120 秒。
- **影响**：
  - 启动注册顺序和系统名保持不变，行为等价。
  - 以前缺 `mcap_path` 可能运行期才失败，现在启动即报错。
  - 部署不再绑死 `/root/talos`，但默认值仍兼容旧路径。

---

## 4. 移除/废弃内容说明

| 内容 | 处理方式 | 原因 |
|---|---|---|
| `scheduler.cpp` 内嵌的 Mermaid 导出与绘图辅助（约 950 行） | 移出到 `scheduler_mermaid.cpp` | 单文件过大，职责拆分；函数实现未改 |
| Daedalus `TripleBufferOps` 独立实现（约 190 行） | 删除，改为 `SharedTripleBufferOps` 别名 | 去重 |
| Chiral `TripleBufferOps` 独立实现（约 96 行） | 删除，改为别名 | 去重 |
| LDM 两处 DP/回溯实现 | 删除，统一到 `ldm_detail::select_pair_indices()` | 消除重复核心与行为漂移 |
| `_talos_ffmpeg_download_latest_checksum()` | 删除 | 不再信任滚动 `latest` 的在线 checksum |
| `aimer.cpp` 的 `filter_front_window()` | 删除 | 该函数已不参与选择流程，保留会误导 |
| `fire_control.hpp` 内 `TrajectoryPlanSample`/`WeaponVisualizationDebugData`/`WeaponCommand` 定义 | 迁移到 `core/control_contracts.hpp` | 契约唯一归属；旧头文件保留转发 |
| `cmake/test.cmake` 中重复的 `ENABLE_COVERAGE` 声明与空实现分支 | 删除 | 根 CMakeLists 统一应用参数 |
| `SpmcTripleBuffer` 类名 | 重命名为 `SpmcLatestBuffer`，旧名为模板别名 | 名称与实现一致；保留源码兼容 |
| `bevy_ecs_test.cpp` 中 `World world` 局部变量 | 删除 | 调度器构造不再接收 World |
| `primitives_test.cpp` 中多余命名空间闭合 | 删除 | 修复编译 |
| `TALOS_HAS_CUDA_RUNTIME` 的 PUBLIC 暴露 | 改为 PRIVATE | 宏只在实现内使用 |
| `TALOS_HAS_OPENVINO` 的 PUBLIC 定义/链接 | 改为 PRIVATE | 只在 `ort.cpp` 使用 |
| `packet.hpp` 中“rad”单位注释 | 修正为“度” | 实际下发使用 `kRadToDeg` |

**没有删除任何生产文件、模型、数据集或教学目录。** `learning_practice/`、`datasets/` 未改动；`datasets/ldm/4pair`、`3-4pair` 本来就缺失。

---

## 5. 兼容性与迁移注意事项

1. **旧包含路径**：`#include "L5_weapon/fire_control.hpp"` 仍可用，但新代码应使用 `core/control_contracts.hpp`。
2. **`SpmcTripleBuffer`**：仍可作为类型使用；新代码建议 `SpmcLatestBuffer`。
3. **自定义 ZIP 依赖**：必须传 `SHA256` 或设置 `<NAME>_ARCHIVE_SHA256`，否则配置直接失败。
4. **非 x86_64 ONNX Runtime**：必须显式 `-DONNXRUNTIME_ARCHIVE_SHA256=...`。
5. **BtbN FFmpeg**：摘要不匹配或未登记时回退系统 FFmpeg；需要新版本时要显式更新摘要。
6. **systemd**：旧 `/root/talos` 部署无需改动；新路径通过 `/etc/talos/talos.env` 设置。
7. **CTest**：测试工作目录改为项目根，依赖相对 `at_vision.toml`/`config/` 的测试不再因目录错误失败。
8. **火控行为**：上游断流/时间戳异常/NaN 会禁止开火，这是安全策略变化；联调时先检查 `degradation_reason` 和意图时间戳。
9. **配置校验**：`foxglove.transport="Mcap"` 必须提供 `mcap_path`。

---

## 6. 验证结果与未执行项

### 6.1 已验证

| 项目 | 结果 |
|---|---|
| Clang 21 全新目录构建 | 192/192 成功 |
| 全量 CTest | 31/32 目标通过 |
| `aimer_phase_test` | 28/28，连续 5 次通过 |
| `weapon_safety_test` | 7/7 |
| `traditional_postprocess_test` | 5/5 |
| `at_legacy_readback_roi_test` | 5/5 |
| `deadline_schedule_test` | 1/1 |
| `system_exception_test` | 4/4 |
| `backend_capabilities_test` | 4/4 |
| `rclcompat_test` | 63/63 |
| `capturer_test` | 12/12 |
| `stream_transport_test` | 4/4 |
| 架构检查 | 通过（6 条唯一历史例外） |
| 模型资产检查 | 5 个当前引用路径全部存在 |
| systemd 静态校验 | `systemd-analyze verify` 返回 0 |
| SHA-256 篡改/缺摘要 | 均按预期配置失败 |

### 6.2 明确未执行

- 无 MCU、相机、共享内存对端：Direct/Daedalus **真实设备启动、云台联调、真实回放未执行**。
- 本机无 TensorRT/CUDA：`TALOS_ENABLE_CUDA_PREPROCESS=ON` 只验证了配置分支，**未实际编译 `.cu`**。
- GitHub Actions 未在远端实际运行，只在本地验证 YAML 与等价命令。
- 本机 GCC 版本过旧，不支持 C++23 `<expected>`；GCC 构建不作为通过证据。

---

## 7. 本地配置临时改动（非本次代码整改）

| 文件 | 当前值 | 说明 |
|---|---|---|
| `at_vision.toml` | `backend = "Daedalus"` | 由你临时从 `ImuOnly` 改为 `Daedalus`；用于仿真链路 |
| `config/vision_base.toml` | `detect_color = "Blue"` | 由你临时从 `Red` 改为 `Blue`；若仿真敌方是红色，会导致检测不到目标，看起来像“自瞄没了” |
| `config/vision_base.toml` | TensorRT `engine_path` 注释 | 本次整改新增：注明 `sm87` 引擎仅适用于对应架构 |

---

## 附录 A：已修改文件完整清单（54 个）

| 文件 | 变更摘要 |
|---|---|
| `CMakeLists.txt` | 覆盖率/消毒器互斥、CUDA 选项、依赖可见性、CTest 工作目录、路径脱敏 |
| `at_vision.toml` | （你本人）`backend` 改为 `Daedalus` |
| `build.sh` | 接通 `TALOS_REDACT_BUILD_PATHS`，文案修正 |
| `cmake/compiler-spec.cmake` | 向量化参数按编译器条件化 |
| `cmake/crate-utils.cmake` | 新增 `PUBLIC_DEPS`/`PRIVATE_DEPS` |
| `cmake/dependencies.cmake` | fmt/spdlog 官方 URL、ZIP SHA-256、Foxglove 平台摘要 |
| `cmake/fetch-content-helper.cmake` | 缓存/下载统一 SHA-256，缺摘要失败 |
| `cmake/fetch-onnxruntime.cmake` | ONNX 摘要变量与平台要求 |
| `cmake/ffmpeg.cmake` | BtbN 固定摘要、回退系统 FFmpeg、删除 latest checksum |
| `cmake/test.cmake` | 删除重复 `ENABLE_COVERAGE` 声明 |
| `config/vision_base.toml` | （你本人）颜色改 Blue；本次整改补充引擎适用注释 |
| `crates/chiral/CMakeLists.txt` | 增加 `primitive` 依赖 |
| `crates/chiral/src/chiral/navigation.hpp` | 补 `<chrono>` |
| `crates/chiral/src/chiral/shm_triple_buffer.hpp` | 改用共享三缓冲操作别名 |
| `crates/hardware/at_gimbal/src/talos_gimbal/packet.hpp` | 下行角度/前馈单位注释修正 |
| `crates/hardware_daedalus/CMakeLists.txt` | 增加 `primitive` 依赖 |
| `crates/hardware_daedalus/src/shm_triple_buffer.hpp` | 改用共享三缓冲操作别名 |
| `crates/primitive/src/primitive/spmc_triple_buffer.hpp` | 新名称 `SpmcLatestBuffer` + 旧别名 |
| `crates/quanta/src/quanta/encode_backend/ffmpeg/ffmpeg_encode_backend.cpp` | FFmpeg 4.4 关键帧 API 兼容 |
| `crates/quanta/tests/stream_transport_test.cpp` | 缓冲深度/分片上限测试与实现同步 |
| `crates/scheduler/CMakeLists.txt` | 依赖 PUBLIC/PRIVATE 拆分，补 spdlog |
| `crates/scheduler/src/scheduler/error.hpp` | 新增 `SystemException` |
| `crates/scheduler/src/scheduler/rclcompat/system.hpp` | `run()` 移除 `noexcept` |
| `crates/scheduler/src/scheduler/rclcompat/timer_system.hpp` | `run()` 移除 `noexcept` |
| `crates/scheduler/src/scheduler/scheduler.cpp` | 异常边界、逾期统计、Mermaid 移出、计算路径边界 |
| `crates/scheduler/src/scheduler/scheduler.hpp` | 新统计字段/接口/错误锁 |
| `crates/scheduler/src/scheduler/system/system.hpp` | `run()` 移除 `noexcept` |
| `crates/scheduler/src/scheduler/world.hpp` | 生命周期令牌默认初始化 |
| `crates/scheduler/tests/bevy_ecs_test.cpp` | 适配 `Scheduler` 构造 |
| `crates/scheduler/tests/primitives_test.cpp` | 新缓冲名 + 兼容断言 + 括号清理 |
| `crates/scheduler/tests/scheduler_ecs_test.cpp` | 失败计数与真实退出码 |
| `crates/toml/tests/reflection_test.cpp` | 头文件路径与注释修正 |
| `scripts/talos.service` | 环境文件、可配置根目录/二进制/用户 |
| `src/fcs/L1_sensor/output_interface.cpp` | 输出前安全校验与拒绝日志 |
| `src/fcs/L1_sensor/output_interface.hpp` | 改用 core 契约，声明校验函数 |
| `src/fcs/L2_perception/armor/backends/traditional.cpp` | 先分类后统一过滤 |
| `src/fcs/L2_perception/ldm/ldm_detector.cpp` | 共享配对核心、测试入口 |
| `src/fcs/L2_perception/ldm/ldm_detector.hpp` | 测试入口声明 |
| `src/fcs/L4_planning/aimer/aimer.cpp` | 数组化、高层优先、粗选/精选分离 |
| `src/fcs/L4_planning/aimer/aimer_systems.cpp` | 跟踪输出改非拥有指针 |
| `src/fcs/L4_planning/aimer/armor_target_decider.cpp` | 适配指针成员 |
| `src/fcs/L4_planning/aimer/armor_target_decider.hpp` | 指针成员 |
| `src/fcs/L5_weapon/config.hpp` | 新增 `intent_timeout_s` |
| `src/fcs/L5_weapon/enhanced/weapon_systems.cpp` | 时效/断流/TF/NaN 安全门禁 |
| `src/fcs/L5_weapon/fire_control.hpp` | 兼容转发头 |
| `src/fcs/runtime/boot.cpp` | 启动资源/算法注册提取，后端能力复用 |
| `src/fcs/runtime/config_loader.cpp` | MCAP 路径必填校验 |
| `src/fcs/runtime/l1_l2_setup.hpp` | 后端能力结构/纯函数 |
| `src/fcs/tests/aimer_phase_test.cpp` | 测试同步、跳变/偏好/高层、正弦参数 |
| `src/fcs/tests/at_legacy_pnp_solver_test.cpp` | PnP 模型尺寸与生产一致 |
| `src/fcs/tests/config_parse_test.cpp` | 配置断言同步 |
| `src/fcs/tests/ldm_detector_solver_test.cpp` | 新增有界匹配测试 |
| `src/fcs/tests/read_config_test.cpp` | 配置结构/错误文案/变体读取迁移 |
| `src/main.cpp` | 失败退出码与系统异常打印 |

## 附录 B：新增文件完整清单（15 个）

见 1.1 表格。
