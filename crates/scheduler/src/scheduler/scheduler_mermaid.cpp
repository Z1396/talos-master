/*这个文件是 调度器拓扑图的 Mermaid 导出实现 ，本次整改时从`scheduler.cpp` 原样拆出来的独立编译单元（约 1100 行）。它实现`Scheduler` 的三个`const` 成员函数：

1. print_mermaid_wake_chains() ：打印“谁唤醒谁”的依赖图——定频源 → 计算系统、计算系统之间的唤醒边，并把节点分为外部源、流水线、Sink、内部根节点。
2. print_mermaid_data_flow() ：打印数据流图——按通道/话题连线，标注读写关系、共享资源访问，跳过非法通道并输出注释。
3. print_mermaid_execution_levels() ：打印拓扑执行层级、每层系统数、每个系统的输入/输出通道数，以及流水线深度、最大并行度等分析信息。
辅助代码包括通道 IO 计数、类型名 demangle、通道标签去重、拓扑未构建时的提示图等。

它的输出就是控制台文本（````mermaid` 代码块），用于文档/调试时把调度器结构贴到 Mermaid 渲染器里看， 不参与调度、不在热路径、不影响运行行为 。目前调用方主要是`rclcompat_test` 和 README 示例，生产主流程没有调用它。
本次整改对它的处理只是“从`scheduler.cpp` 移到单独文件”，函数体没有改，目的是降低原文件接近 2900 行的体量、把诊断导出与调度核心分开。声明仍在 scheduler.hpp 。*/
#include "scheduler.hpp"

#include "demangle.hpp"

#include <algorithm>
#include <bit>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <utility>
#include <vector>

namespace talos::scheduler {

/// 通道IO统计结构体：记录单个系统的读写通道数量
struct ChannelIoCounts {
    std::size_t inputs  = 0; // 读通道总数（spsc_reader / spmc_reader）
    std::size_t outputs = 0; // 写通道总数（spsc_writer / spmc_writer）
};

/// 累加一组通道的读写数量，写入counts（noexcept 保证无异常抛出）
template <typename Channels>
static void accumulate_channel_io_counts(const Channels& channels, ChannelIoCounts& counts) noexcept {
    for (const auto& channel : channels) {
        // 根据通道类型区分输入/输出
        switch (channel.kind) {
        // 读通道，输入计数+1
        case channel_kind::spsc_reader:
        case channel_kind::spmc_reader: counts.inputs++; break;
        // 写通道，输出计数+1
        case channel_kind::spsc_writer:
        case channel_kind::spmc_writer: counts.outputs++; break;
        // 非法通道类型，直接终止程序，不可能走到此处
        default: std::unreachable();
        }
    }
}

/// 统计单个系统全部SPSC+SPMC通道的读写总数
static auto count_channel_io(const SystemMeta& meta) noexcept -> ChannelIoCounts {
    ChannelIoCounts counts;
    // 统计SPSC通道
    accumulate_channel_io_counts(meta.spsc_channels, counts);
    // 统计SPMC通道
    accumulate_channel_io_counts(meta.spmc_channels, counts);
    return counts;
}


/// 通道绘图标签结构体：存储消繁后的话题名、数据类型名
struct ChannelLabelNames {
    std::string topic_name; // 话题type_index消繁可读字符串
    std::string type_name;  // 数据承载类型type_index消繁可读字符串
};

/// 构建全局共享资源（ECS只读/可变组件）type_index → 可读名称映射，用于Mermaid绘图
template <typename Systems>
static auto build_resource_label_map(const Systems& systems)
    -> std::map<std::type_index, std::string> {
    std::map<std::type_index, std::string> resource_labels;
    for (const auto& entry : systems) {
        const auto& meta = entry.system->meta();
        // 遍历系统只读资源
        for (const auto& type : meta.reads) {
            // 消繁类型名并插入映射，已存在则不覆盖
            resource_labels.try_emplace(type, talos::scheduler::detail::demangle(type.name()));
        }
        // 遍历系统可变修改资源
        for (const auto& type : meta.writes) {
            resource_labels.try_emplace(type, talos::scheduler::detail::demangle(type.name()));
        }
    }
    return resource_labels;
}

/// 收集所有通道的唯一Key与消繁名称，存入有序map
template <typename Systems>
static void collect_channel_label_names(
    const Systems& systems, std::map<ChannelKey, ChannelLabelNames>& channel_names) {
    for (const auto& entry : systems) {
        const auto& meta = entry.system->meta();
        // 内部复用闭包，统一处理SPSC/SPMC两类通道
        auto collect = [&](const auto& channels) {
            for (const auto& channel : channels) {
                // 通道唯一键：数据类型 + 话题类型
                const ChannelKey key{channel.type, channel.topic};
                // 插入通道名称信息，key重复会覆盖旧值
                channel_names.try_emplace(
                    key, ChannelLabelNames{
                             .topic_name = talos::scheduler::detail::demangle(channel.topic.name()),
                             .type_name  = talos::scheduler::detail::demangle(channel.type.name()),
                         });
            }
        };
        collect(meta.spsc_channels);
        collect(meta.spmc_channels);
    }
}

/// 构建通道唯一key → Mermaid绘图展示标签映射
/// 规则：同一话题存在多种数据类型时，标签追加[类型名]区分
template <typename FixedSystems, typename ComputeSystems>
static auto build_channel_label_map(
    const FixedSystems& fixed_systems, const ComputeSystems& compute_systems)
    -> std::map<ChannelKey, std::string> {
    std::map<ChannelKey, ChannelLabelNames> channel_names;
    // 收集定时系统通道名称
    collect_channel_label_names(fixed_systems, channel_names);
    // 收集计算系统通道名称
    collect_channel_label_names(compute_systems, channel_names);

    // 统计每个话题名出现次数，用于判断是否需要追加类型后缀
    std::unordered_map<std::string, std::size_t> topic_name_counts;
    for (const auto& [_, names] : channel_names) {
        topic_name_counts[names.topic_name]++;
    }

    std::map<ChannelKey, std::string> channel_labels;
    for (const auto& [key, names] : channel_names) {
        std::string label = names.topic_name;
        // 同名话题存在多个数据类型，拼接类型名区分
        if (topic_name_counts[names.topic_name] > 1) {
            label += " [";
            label += names.type_name;
            label += "]";
        }
        channel_labels.emplace(key, std::move(label));
    }

    return channel_labels;
}

/// 拓扑未构建时打印Mermaid提示图
static void print_mermaid_rebuild_hint(const char* message) {
    printf("```mermaid\n");
    printf("flowchart LR\n\n");
    printf("    BuildRequired[\"%s\"]\n", message);
    printf("```\n");
}


/// 打印Mermaid唤醒触发依赖图（展示系统间唤醒传递关系）
void Scheduler::print_mermaid_wake_chains() const {
    // 拓扑未构建完成，输出提示Mermaid图
    if (lifecycle_state() == LifecycleState::Configuring) {
        print_mermaid_rebuild_hint(
            "Scheduler graph not built. Call build() to render wake chains.");
        return;
    }

    // Mermaid横向流程图
    printf("```mermaid\n");
    printf("flowchart LR\n\n");

    // 判断系统是否为外部信号触发源
    const auto is_external_compute_source = [&](const std::size_t idx) {
        return compute_systems_[idx].system->as_external_compute() != nullptr;
    };
    // 预构建通道绘图标签映射
    const auto channel_labels = build_channel_label_map(fixed_rate_systems_, compute_systems_);

    // 统计每个Compute系统入边、出边数量，用于系统分类
    std::vector<std::size_t> in_edges(compute_systems_.size(), 0);
    std::vector<std::size_t> out_edges(compute_systems_.size(), 0);

    // 统计每个计算系统的下游出边数量
    for (std::size_t i = 0; i < compute_systems_.size(); ++i) {
        out_edges[i] = (i < compute_affects_.size()) ? std::popcount(compute_affects_[i]) : 0;
    }

    // 统计计算系统互相依赖的入边
    for (std::size_t i = 0; i < compute_systems_.size(); ++i) {
        for (std::size_t j = 0; j < compute_systems_.size(); ++j) {
            if (i != j && (compute_affects_[i] & (1UL << j))) {
                in_edges[j]++;
            }
        }
    }

    // 累加定时系统指向计算系统的入边
    for (std::size_t i = 0; i < fixed_rate_systems_.size(); ++i) {
        if (!fixed_rate_systems_[i].policy.notifies) {
            continue;
        }
        auto affects = i < fixed_rate_affects_.size() ? fixed_rate_affects_[i] : 0U;
        for (std::size_t j = 0; j < compute_systems_.size(); ++j) {
            if (affects & (1UL << j)) {
                in_edges[j]++;
            }
        }
    }

    // 根据入边/出边数量分类计算系统类型
    auto classify_system = [&](std::size_t idx) -> const char* {
        // 外部信号触发源
        if (is_external_compute_source(idx)) {
            return "external";
        }
        const bool has_out = out_edges[idx] > 0;
        const bool has_in  = in_edges[idx] > 0;

        if (has_out && has_in)
            return "pipeline"; // 有输入、有输出，中间流水线节点
        if (!has_out)
            return "sink";     // 只有输入无输出，终点节点
        return "internal";     // 只有输出无输入，起点节点
    };

    // 判断是否存在可唤醒外部的定时系统
    bool has_notifying_fixed_rate = false;
    for (const auto& entry : fixed_rate_systems_) {
        has_notifying_fixed_rate |= entry.policy.notifies;
    }
    if (has_notifying_fixed_rate) {
        printf("    subgraph ExternalWake[Notifying FixedRate Sources]\n");
        printf("        direction TB\n");
        for (std::size_t i = 0; i < fixed_rate_systems_.size(); ++i) {
            if (!fixed_rate_systems_[i].policy.notifies) {
                continue;
            }
            const auto& name = fixed_rate_systems_[i].system->meta().name;
            const auto freq  = fixed_rate_systems_[i].policy.frequency_hz;
            printf("        E%d[\"%s<br/>%dHz\"]:::fixedStyle\n", (int)i, name.c_str(), freq);
        }
        printf("    end\n\n");
    }

    // 判断是否存在仅提供数据、不触发下游的静默定时系统
    bool has_silent_fixed_rate = false;
    for (const auto& sys : fixed_rate_systems_) {
        if (!sys.policy.notifies) {
            has_silent_fixed_rate = true;
            break;
        }
    }
    if (has_silent_fixed_rate) {
        printf("    subgraph SilentInputs[Silent FixedRate Side Inputs]\n");
        printf("        direction TB\n");
        for (std::size_t i = 0; i < fixed_rate_systems_.size(); ++i) {
            if (fixed_rate_systems_[i].policy.notifies) {
                continue;
            }
            const auto& name = fixed_rate_systems_[i].system->meta().name;
            const auto freq  = fixed_rate_systems_[i].policy.frequency_hz;
            printf("        E%d[\"%s<br/>%dHz\"]:::fixedStyle\n", (int)i, name.c_str(), freq);
        }
        printf("    end\n\n");
    }

    // 按类型划分所有计算系统下标
    std::vector<std::size_t> external_compute_systems, pipeline_systems, sink_systems,
        internal_systems;
    for (std::size_t i = 0; i < compute_systems_.size(); ++i) {
        const auto* type = classify_system(i);
        if (strcmp(type, "external") == 0)
            external_compute_systems.push_back(i);
        else if (strcmp(type, "sink") == 0)
            sink_systems.push_back(i);
        else if (strcmp(type, "internal") == 0)
            internal_systems.push_back(i);
        else
            pipeline_systems.push_back(i);
    }

    // 打印外部计算源子图
    if (!external_compute_systems.empty()) {
        printf("    subgraph ExternalCompute[External Compute Sources]\n");
        printf("        direction TB\n");
        for (auto i : external_compute_systems) {
            const auto& name = compute_systems_[i].system->meta().name;
            printf("        C%d[\"%s\"]:::inputStyle\n", (int)i, name.c_str());
        }
        printf("    end\n\n");
    }

    // 打印流水线中间节点子图
    if (!pipeline_systems.empty()) {
        printf("    subgraph Pipeline[Pipeline Systems]\n");
        printf("        direction TB\n");
        for (auto i : pipeline_systems) {
            const auto& name = compute_systems_[i].system->meta().name;
            printf("        C%d[\"%s\"]:::pipelineStyle\n", (int)i, name.c_str());
        }
        printf("    end\n\n");
    }

    // 打印终点Sink系统子图
    if (!sink_systems.empty()) {
        printf("    subgraph Sink[Sink Systems]\n");
        printf("        direction TB\n");
        for (auto i : sink_systems) {
            const auto& name = compute_systems_[i].system->meta().name;
            printf("        C%d[\"%s\"]:::outputStyle\n", (int)i, name.c_str());
        }
        printf("    end\n\n");
    }

    // 打印无输入内部起点系统子图
    if (!internal_systems.empty()) {
        printf("    subgraph Internal[Internal Compute Roots]\n");
        printf("        direction TB\n");
        for (auto i : internal_systems) {
            const auto& name = compute_systems_[i].system->meta().name;
            printf("        C%d[\"%s\"]:::orphanStyle\n", (int)i, name.c_str());
        }
        printf("    end\n\n");
    }

    /// 查找两个系统之间连通的所有通道话题名称
    auto get_channel_topics = [&](const SystemBase* writer,
                                  const SystemBase* reader) -> std::string {
        std::vector<std::string> topics;
        const auto& writer_meta = writer->meta();
        const auto& reader_meta = reader->meta();

        // 遍历两组系统的所有读写通道，匹配同类型同话题通道
        auto check_channels = [&](const auto& writer_channels, const auto& reader_channels) {
            for (const auto& wc : writer_channels) {
                // 仅匹配写通道
                if (wc.kind != channel_kind::spsc_writer && wc.kind != channel_kind::spmc_writer) {
                    continue;
                }
                for (const auto& rc : reader_channels) {
                    // 仅匹配读通道
                    if (rc.kind != channel_kind::spsc_reader
                        && rc.kind != channel_kind::spmc_reader) {
                        continue;
                    }
                    // 通道数据类型、话题完全匹配
                    if (wc.type == rc.type && wc.topic == rc.topic) {
                        const ChannelKey key{wc.type, wc.topic};
                        if (auto it = channel_labels.find(key); it != channel_labels.end()) {
                            topics.push_back(it->second);
                        }
                    }
                }
            }
        };

        // 组合所有通道匹配场景
        check_channels(writer_meta.spsc_channels, reader_meta.spsc_channels);
        check_channels(writer_meta.spsc_channels, reader_meta.spmc_channels);
        check_channels(writer_meta.spmc_channels, reader_meta.spmc_channels);

        // 无连通通道返回空字符串
        if (topics.empty()) {
            return "";
        }
        // 去重、排序通道名称
        std::sort(topics.begin(), topics.end());
        topics.erase(std::unique(topics.begin(), topics.end()), topics.end());
        // 单个通道直接返回名称
        if (topics.size() == 1) {
            return topics[0];
        }
        // 多通道用逗号拼接
        std::string result;
        for (const auto& t : topics) {
            if (!result.empty())
                result += ", ";
            result += t;
        }
        return result;
    };

    // 绘制定时系统 → 计算系统唤醒边
    for (std::size_t i = 0; i < fixed_rate_systems_.size(); ++i) {
        if (!fixed_rate_systems_[i].policy.notifies) {
            continue;
        }
        auto affects = i < fixed_rate_affects_.size() ? fixed_rate_affects_[i] : 0U;
        for (std::size_t j = 0; j < compute_systems_.size(); ++j) {
            if (affects & (1UL << j)) {
                const auto* writer = fixed_rate_systems_[i].system.get();
                const auto* reader = compute_systems_[j].system.get();
                const auto topic   = get_channel_topics(writer, reader);
                if (topic.empty()) {
                    printf("    E%d --> C%d\n", (int)i, (int)j);
                } else {
                    printf("    E%d -->|\"%s\"| C%d\n", (int)i, topic.c_str(), (int)j);
                }
            }
        }
    }

    // 绘制计算系统互相依赖唤醒边
    for (std::size_t i = 0; i < compute_systems_.size(); ++i) {
        auto affects = i < compute_affects_.size() ? compute_affects_[i] : 0U;
        for (std::size_t j = 0; j < compute_systems_.size(); ++j) {
            if ((affects & (1UL << j)) && i != j) {
                const auto* writer       = compute_systems_[i].system.get();
                const auto* reader       = compute_systems_[j].system.get();
                const auto channel_topic = get_channel_topics(writer, reader);
                if (channel_topic.empty()) {
                    printf("    C%d --> C%d\n", (int)i, (int)j);
                } else {
                    printf("    C%d -->|\"%s\"| C%d\n", (int)i, channel_topic.c_str(), (int)j);
                }
            }
        }
    }

    printf("```\n");
}

// 输出Mermaid横向数据流图：系统+通道消息流+全局共享资源读写关系
void Scheduler::print_mermaid_data_flow() const {
    // Mermaid流程图起始标记
    printf("```mermaid\n");
    // LR = Left Right 横向布局，数据流从左到右
    printf("flowchart LR\n\n");

    // 内部lambda：判断指定下标Compute系统是否为外部信号触发源（外部IO主动唤醒）
    const auto is_external_compute_source = [&](const std::size_t idx) {
        // as_external_compute()非空代表该系统由外部硬件/网络信号驱动，不靠内部通道唤醒
        return compute_systems_[idx].system->as_external_compute() != nullptr;
    };
    // 预构建通道Key -> 绘图显示名称映射（同名话题多类型自动拼接类型后缀）
    const auto channel_labels = build_channel_label_map(fixed_rate_systems_, compute_systems_);

    // 定义10种不同颜色，每条唯一通道使用统一颜色，区分不同数据流
    const char* path_colors[] = {
        "#e53935", // Red 红
        "#1e88e5", // Blue 蓝
        "#43a047", // Green 绿
        "#fb8c00", // Orange 橙
        "#8e24aa", // Purple 紫
        "#00acc1", // Cyan 青
        "#fdd835", // Yellow 黄
        "#6d4c41", // Brown 棕
        "#546e7a", // Blue Grey 灰蓝
        "#d81b60", // Pink 粉
    };
    // 颜色数组总长度
    constexpr std::size_t num_colors = sizeof(path_colors) / sizeof(path_colors[0]);

    // ========================================================================
    // 数据结构定义：构建通道图、共享资源访问图
    // ========================================================================

    // 通道端点：标记一个读写端点属于哪个系统、是定时系统还是计算系统
    struct ChannelEndpoint {
        std::size_t system_idx; // 系统在数组中的下标
        bool is_fixed_rate;     // true=FixedRate定时系统；false=Compute计算系统
    };

    // 单条通道完整连接关系：同一个(type+topic)下所有写者、读者
    struct ChannelConnection {
        std::vector<ChannelEndpoint> writers; // 该通道所有发布/写者
        std::vector<ChannelEndpoint> readers; // 该通道所有订阅/读者
        std::type_index type;                 // 通道承载数据类型
        std::type_index topic;                // 通道话题标识类型
        channel_kind kind;                    // 通道类型：SPSC/SPMC Reader/Writer
    };

    // 哈希表：ChannelKey(数据类型+话题) → 完整通道连接信息，存储全部Pub/Sub通道
    std::unordered_map<ChannelKey, ChannelConnection, ChannelKeyHash> channel_graph;

    // 共享资源访问结构：全局资源被哪些系统读、哪些系统修改
    struct ResourceAccess {
        std::vector<ChannelEndpoint> readers;  // 只读该资源的系统
        std::vector<ChannelEndpoint> mutators; // 读写/修改该资源的系统
    };
    // 有序Map：资源type_index → 读写访问记录
    std::map<std::type_index, ResourceAccess> resource_graph;

    // 获取两类系统总数
    const std::size_t fixed_count   = fixed_rate_systems_.size();
    const std::size_t compute_count = compute_systems_.size();

    // 构建资源类型 -> 可读名称映射（消繁模板类型名）
    const auto fixed_resource_labels   = build_resource_label_map(fixed_rate_systems_);
    const auto compute_resource_labels = build_resource_label_map(compute_systems_);
    // 合并定时系统、计算系统的资源名称映射
    std::map<std::type_index, std::string> resource_labels = fixed_resource_labels;
    resource_labels.insert(compute_resource_labels.begin(), compute_resource_labels.end());

    // 内部工具lambda：遍历单个系统所有SPSC/SPMC通道、共享资源读写，填入两张图
    // idx：系统下标；is_fixed：是否定时系统；meta：系统元数据（通道、资源声明）
    auto process_system_channels = [&](std::size_t idx, bool is_fixed, const SystemMeta& meta) {
        ChannelEndpoint endpoint{idx, is_fixed};

        // 1. 处理系统内所有SPSC单生产者单消费者通道
        for (const auto& ch : meta.spsc_channels) {
            ChannelKey key{ch.type, ch.topic};
            // 查找该话题通道，不存在则新建ChannelConnection
            auto it = channel_graph.find(key);
            if (it == channel_graph.end()) {
                it = channel_graph
                         .emplace(
                             key,
                             ChannelConnection{
                                 .writers = {},
                                 .readers = {},
                                 .type    = ch.type,
                                 .topic   = ch.topic,
                                 .kind    = ch.kind})
                         .first;
            }

            // 根据通道类型区分写入写者列表/读者列表
            if (ch.kind == channel_kind::spsc_writer) {
                it->second.writers.push_back(endpoint);
            } else if (ch.kind == channel_kind::spsc_reader) {
                it->second.readers.push_back(endpoint);
            }
        }

        // 2. 处理系统内所有SPMC单生产者多消费者通道
        for (const auto& ch : meta.spmc_channels) {
            ChannelKey key{ch.type, ch.topic};
            auto it = channel_graph.find(key);
            if (it == channel_graph.end()) {
                it = channel_graph
                         .emplace(
                             key,
                             ChannelConnection{
                                 .writers = {},
                                 .readers = {},
                                 .type    = ch.type,
                                 .topic   = ch.topic,
                                 .kind    = ch.kind})
                         .first;
            }

            if (ch.kind == channel_kind::spmc_writer) {
                it->second.writers.push_back(endpoint);
            } else if (ch.kind == channel_kind::spmc_reader) {
                it->second.readers.push_back(endpoint);
            }
        }

        // 3. 处理全局共享资源只读声明
        for (const auto& type : meta.reads) {
            resource_graph[type].readers.push_back(endpoint);
        }
        // 4. 处理全局共享资源修改声明
        for (const auto& type : meta.writes) {
            resource_graph[type].mutators.push_back(endpoint);
        }
    };

    // 遍历全部定时系统，填充通道图、资源访问图
    for (std::size_t i = 0; i < fixed_count; ++i) {
        const auto& meta = fixed_rate_systems_[i].system->meta();
        process_system_channels(i, true, meta);
    }
    // 遍历全部计算系统，填充通道图、资源访问图
    for (std::size_t i = 0; i < compute_count; ++i) {
        const auto& meta = compute_systems_[i].system->meta();
        process_system_channels(i, false, meta);
    }

    // 根据系统发布/订阅行为分类Compute系统
    auto classify_compute_by_data_flow = [&](const std::size_t idx) -> const char* {
        // 外部信号驱动系统，单独分类
        if (is_external_compute_source(idx)) {
            return "external";
        }

        const auto& meta = compute_systems_[idx].system->meta();
        // has_pub：是否存在输出通道 或 修改共享资源（产生数据输出）
        const bool has_pub = std::any_of(
                                 meta.spsc_channels.begin(), meta.spsc_channels.end(),
                                 [](const auto& c) { return c.kind == channel_kind::spsc_writer; })
                          || std::any_of(
                                 meta.spmc_channels.begin(), meta.spmc_channels.end(),
                                 [](const auto& c) { return c.kind == channel_kind::spmc_writer; })
                          || !meta.writes.empty();
        // has_sub：是否存在输入通道 或 读取共享资源（依赖外部数据）
        const bool has_sub = std::any_of(
                                 meta.spsc_channels.begin(), meta.spsc_channels.end(),
                                 [](const auto& c) { return c.kind == channel_kind::spsc_reader; })
                          || std::any_of(
                                 meta.spmc_channels.begin(), meta.spmc_channels.end(),
                                 [](const auto& c) { return c.kind == channel_kind::spmc_reader; })
                          || !meta.reads.empty() || !meta.writes.empty();

        // 有输入有输出：流水线中间节点
        if (has_pub && has_sub)
            return "pipeline";
        // 只有输入无输出：终点Sink
        if (!has_pub && has_sub)
            return "sink";
        // 只有输出无输入：内部数据源起点
        if (has_pub && !has_sub)
            return "internal";
        // 无输入无输出：孤立无用系统
        return "orphan";
    };

    // 系统分类容器
    std::vector<std::size_t> notifying_fixed_systems, silent_fixed_systems,
        external_compute_systems, pipeline_systems, sink_systems, internal_systems, orphan_systems;

    // 划分定时系统：可唤醒下游 / 静默仅发数据不唤醒
    for (std::size_t i = 0; i < fixed_count; ++i) {
        if (fixed_rate_systems_[i].policy.notifies) {
            notifying_fixed_systems.push_back(i);
        } else {
            silent_fixed_systems.push_back(i);
        }
    }

    // 划分计算系统类别
    for (std::size_t i = 0; i < compute_count; ++i) {
        const auto* type = classify_compute_by_data_flow(i);
        if (strcmp(type, "external") == 0)
            external_compute_systems.push_back(i);
        else if (strcmp(type, "pipeline") == 0)
            pipeline_systems.push_back(i);
        else if (strcmp(type, "sink") == 0)
            sink_systems.push_back(i);
        else if (strcmp(type, "internal") == 0)
            internal_systems.push_back(i);
        else
            orphan_systems.push_back(i);
    }

    // 工具函数：打印单个系统Mermaid节点
    auto print_system_node = [&](std::size_t idx, bool is_fixed, const char* style) {
        const auto& meta = is_fixed ? fixed_rate_systems_[idx].system->meta()
                                    : compute_systems_[idx].system->meta();
        // E前缀=FixedRate定时系统；C前缀=Compute计算系统
        const char* prefix = is_fixed ? "E" : "C";
        if (is_fixed) {
            // 定时系统额外打印运行频率Hz
            const auto freq = fixed_rate_systems_[idx].policy.frequency_hz;
            printf(
                "        %s%d[\"%s<br/>%dHz\"]:::%s\n", prefix, (int)idx, meta.name.c_str(), freq,
                style);
        } else {
            // 计算系统仅打印名称
            printf("        %s%d[\"%s\"]:::%s\n", prefix, (int)idx, meta.name.c_str(), style);
        }
    };

    // 打印【可唤醒定时系统】子图
    if (!notifying_fixed_systems.empty()) {
        printf("    subgraph NotifyingFixed[Notifying FixedRate Sources]\n");
        for (auto idx : notifying_fixed_systems) {
            print_system_node(idx, true, "fixedStyle");
        }
        printf("    end\n\n");
    }

    // 打印【静默定时系统】子图（只发数据，不触发下游执行）
    if (!silent_fixed_systems.empty()) {
        printf("    subgraph SilentFixed[Silent FixedRate Side Inputs]\n");
        for (auto idx : silent_fixed_systems) {
            print_system_node(idx, true, "fixedStyle");
        }
        printf("    end\n\n");
    }

    // 打印【外部触发计算源】子图
    if (!external_compute_systems.empty()) {
        printf("    subgraph ComputeSources[External Compute Sources]\n");
        for (auto idx : external_compute_systems) {
            print_system_node(idx, false, "inputStyle");
        }
        printf("    end\n\n");
    }

    // 打印【流水线中间系统】子图
    if (!pipeline_systems.empty()) {
        printf("    subgraph Pipeline[Pipeline Systems]\n");
        for (auto idx : pipeline_systems) {
            print_system_node(idx, false, "pipelineStyle");
        }
        printf("    end\n\n");
    }

    // 打印【终点Sink系统】子图（无输出）
    if (!sink_systems.empty()) {
        printf("    subgraph Sink[Sink Systems]\n");
        for (auto idx : sink_systems) {
            print_system_node(idx, false, "outputStyle");
        }
        printf("    end\n\n");
    }

    // 打印【内部数据源系统】子图（无输入，仅输出）
    if (!internal_systems.empty()) {
        printf("    subgraph Internal[Internal Compute Roots]\n");
        for (auto idx : internal_systems) {
            print_system_node(idx, false, "orphanStyle");
        }
        printf("    end\n\n");
    }

    // 打印【孤立无交互系统】子图
    if (!orphan_systems.empty()) {
        printf("    subgraph Orphan[Orphan Systems]\n");
        for (auto idx : orphan_systems) {
            print_system_node(idx, false, "orphanStyle");
        }
        printf("    end\n\n");
    }

    // 分配共享资源绘图ID，给每个唯一资源分配R开头节点编号
    std::map<std::type_index, std::size_t> resource_indices;
    std::size_t next_resource_idx = 0;
    for (const auto& [type, access] : resource_graph) {
        // 跳过无任何系统读写的无效资源
        if (access.readers.empty() && access.mutators.empty()) {
            continue;
        }
        resource_indices.emplace(type, next_resource_idx++);
    }
    // 输出共享资源子图
    if (!resource_indices.empty()) {
        printf("    subgraph Resources[Shared Resources]\n");
        for (const auto& [type, idx] : resource_indices) {
            const auto label_it = resource_labels.find(type);
            if (label_it == resource_labels.end()) {
                continue;
            }
            printf(
                "        R%d[\"%s<br/>resource\"]:::resourceStyle\n", (int)idx,
                label_it->second.c_str());
        }
        printf("    end\n\n");
        // 注释说明虚线含义
        printf("    %% Dashed grey edges below indicate shared resource access only\n\n");
    }

    // ========================================================================
    // 绘制通道Pub/Sub彩色实线数据流
    // ========================================================================

    // 记录每个通道分配的颜色下标，同一通道所有连线保持同色
    std::map<ChannelKey, std::size_t> channel_color_map;
    std::size_t next_color_idx = 0;

    // 存储最终边文本 + 对应linkStyle样式
    std::vector<std::pair<std::string, std::string>> styled_edges;
    // 存储非法通道注释（多写者、无写者等警告）
    std::vector<std::string> channel_comments;

    // 遍历全部通道连接关系
    for (const auto& [key, conn] : channel_graph) {
        const auto label_it = channel_labels.find(key);
        if (label_it == channel_labels.end()) {
            continue;
        }
        const auto& channel_label = label_it->second;

        // 非法通道1：存在多个写者（SPSC/SPMC规范单写），跳过并打印注释警告
        if (conn.writers.size() > 1) {
            channel_comments.push_back(
                "    %% Skipped invalid channel \"" + channel_label + "\": multiple writers");
            continue;
        }
        // 非法通道2：无写者只有读者，无数据源，跳过
        if (conn.writers.empty()) {
            if (!conn.readers.empty()) {
                channel_comments.push_back(
                    "    %% Skipped invalid channel \"" + channel_label + "\": no writer");
            }
            continue;
        }
        // 无读者，无连线需求，直接跳过
        if (conn.readers.empty()) {
            continue;
        }

        // 获取唯一写者端点
        const auto& writer        = conn.writers.front();
        const char* writer_prefix = writer.is_fixed_rate ? "E" : "C";

        // 为该通道分配固定颜色下标，循环复用10种颜色
        if (!channel_color_map.contains(key)) {
            channel_color_map[key] = next_color_idx % num_colors;
            next_color_idx++;
        }
        const std::size_t color_idx = channel_color_map[key];

        // 写者连接每一个读者，生成边字符串存入styled_edges
        for (const auto& reader : conn.readers) {
            const char* reader_prefix = reader.is_fixed_rate ? "E" : "C";
            char edge_buf[256];
            // 生成：E0 -->|"话题名称"| C1 格式文本
            snprintf(
                edge_buf, sizeof(edge_buf), "    %s%d -->|\"%s\"| %s%d", writer_prefix,
                (int)writer.system_idx, channel_label.c_str(), reader_prefix,
                (int)reader.system_idx);
            // 绑定线条样式：对应颜色、粗实线
            styled_edges.emplace_back(
                edge_buf, "stroke:" + std::string(path_colors[color_idx]) + ",stroke-width:2px");
        }
    }

    // 处理共享资源灰色虚线（去重，避免重复绘制同一条资源访问边）
    std::vector<std::string> seen_resource_edge_defs;
    // 判断资源边是否已经生成过
    auto has_seen_resource_edge = [&](const std::string& edge_def) {
        return std::find(seen_resource_edge_defs.begin(), seen_resource_edge_defs.end(), edge_def)
            != seen_resource_edge_defs.end();
    };
    // 保存资源边，加入绘制列表
    auto remember_resource_edge = [&](std::string edge_def) {
        if (has_seen_resource_edge(edge_def)) {
            return;
        }
        seen_resource_edge_defs.push_back(edge_def);
        // 灰色虚线样式
        styled_edges.emplace_back(
            std::move(edge_def), "stroke:#7f8c8d,stroke-width:2px,stroke-dasharray: 5 5");
    };

    // 遍历所有全局共享资源，生成读写虚线
    for (const auto& [type, access] : resource_graph) {
        const auto resource_it = resource_indices.find(type);
        const auto label_it    = resource_labels.find(type);
        if (resource_it == resource_indices.end() || label_it == resource_labels.end()) {
            continue;
        }

        const auto resource_idx = resource_it->second;
        // 资源读：资源R → 系统（单向虚线）
        for (const auto& reader : access.readers) {
            const char* reader_prefix = reader.is_fixed_rate ? "E" : "C";
            char edge_buf[256];
            snprintf(
                edge_buf, sizeof(edge_buf), "    R%d -->|\"res\"| %s%d", (int)resource_idx,
                reader_prefix, (int)reader.system_idx);
            remember_resource_edge(edge_buf);
        }
        // 资源修改：双向虚线，系统读+写资源
        for (const auto& mutator : access.mutators) {
            const char* mutator_prefix = mutator.is_fixed_rate ? "E" : "C";
            // 资源 → 系统读
            char read_edge_buf[256];
            snprintf(
                read_edge_buf, sizeof(read_edge_buf), "    R%d -->|\"res_mut\"| %s%d",
                (int)resource_idx, mutator_prefix, (int)mutator.system_idx);
            remember_resource_edge(read_edge_buf);
            // 系统 → 资源写
            char write_edge_buf[256];
            snprintf(
                write_edge_buf, sizeof(write_edge_buf), "    %s%d -->|\"res_mut\"| R%d",
                mutator_prefix, (int)mutator.system_idx, (int)resource_idx);
            remember_resource_edge(write_edge_buf);
        }
    }

    // 输出非法通道警告注释
    for (const auto& comment : channel_comments) {
        printf("%s\n", comment.c_str());
    }
    // 空行分隔注释与连线
    if ((!channel_comments.empty() || !resource_indices.empty()) && !styled_edges.empty()) {
        printf("\n");
    }

    // 输出所有连线文本
    for (const auto& [edge_def, _] : styled_edges) {
        printf("%s\n", edge_def.c_str());
    }

    // 批量设置每条连线的样式（linkStyle N 样式）
    for (std::size_t i = 0; i < styled_edges.size(); ++i) {
        const auto& style = styled_edges[i].second;
        printf("    linkStyle %zu %s\n", i, style.c_str());
    }

    // Mermaid结束标记
    printf("```\n");
}

// 输出Mermaid拓扑分层执行图：展示Kahn排序后的并行执行层级、系统输入输出通道、层级依赖
void Scheduler::print_mermaid_execution_levels() const {
    // 拓扑未构建，直接输出提示图
    if (lifecycle_state() == LifecycleState::Configuring) {
        print_mermaid_rebuild_hint(
            "Scheduler graph not built. Call build() to render execution levels.");
        return;
    }

    printf("```mermaid\n");
    // LR横向布局，层级从左到右依次执行
    printf("flowchart LR\n\n");

    // 判断Compute系统是否外部触发源
    const auto is_external_compute_source = [&](const std::size_t idx) {
        return compute_systems_[idx].system->as_external_compute() != nullptr;
    };

    // 标记是否存在两类定时系统
    bool has_notifying_fixed_rate = false;
    bool has_silent_fixed_rate    = false;
    for (const auto& entry : fixed_rate_systems_) {
        has_notifying_fixed_rate |= entry.policy.notifies;
        has_silent_fixed_rate |= !entry.policy.notifies;
    }

    // 打印可唤醒定时系统子图
    if (has_notifying_fixed_rate) {
        printf("    subgraph Wakers[Notifying FixedRate Sources]\n");
        printf("        direction TB\n"); // 子图内部垂直排列
        for (std::size_t i = 0; i < fixed_rate_systems_.size(); ++i) {
            if (!fixed_rate_systems_[i].policy.notifies) {
                continue;
            }
            const auto& name = fixed_rate_systems_[i].system->meta().name;
            const auto freq  = fixed_rate_systems_[i].policy.frequency_hz;
            printf(
                "        E%d[\"E%d: %s<br/>%dHz\"]:::fixedStyle\n", (int)i, (int)i, name.c_str(),
                freq);
        }
        printf("    end\n\n");
    }

    // 打印静默定时系统子图
    if (has_silent_fixed_rate) {
        printf("    subgraph SideInputs[Silent FixedRate Side Inputs]\n");
        printf("        direction TB\n");
        for (std::size_t i = 0; i < fixed_rate_systems_.size(); ++i) {
            if (fixed_rate_systems_[i].policy.notifies) {
                continue;
            }
            const auto& name = fixed_rate_systems_[i].system->meta().name;
            const auto freq  = fixed_rate_systems_[i].policy.frequency_hz;
            printf(
                "        E%d[\"E%d: %s<br/>%dHz\"]:::fixedStyle\n", (int)i, (int)i, name.c_str(),
                freq);
        }
        printf("    end\n\n");
    }

    // 无执行层级直接提示
    if (levels_.empty()) {
        printf("    NoLevels[\"No execution levels computed\"]\n");
        printf("```\n");
        return;
    }

    // 统计每个Compute系统入边、出边数量，用于分类
    std::vector<std::size_t> in_edges(compute_systems_.size(), 0);
    std::vector<std::size_t> out_edges(compute_systems_.size(), 0);

    // 计算系统间互相唤醒出边总数
    for (std::size_t i = 0; i < compute_systems_.size(); ++i) {
        out_edges[i] = (i < compute_affects_.size()) ? std::popcount(compute_affects_[i]) : 0;
    }

    // 统计系统间互相唤醒入边
    for (std::size_t i = 0; i < compute_systems_.size(); ++i) {
        for (std::size_t j = 0; j < compute_systems_.size(); ++j) {
            if (i != j && (compute_affects_[i] & (1UL << j))) {
                in_edges[j]++;
            }
        }
    }

    // 叠加定时系统指向计算系统的入边
    for (std::size_t i = 0; i < fixed_rate_systems_.size(); ++i) {
        if (!fixed_rate_systems_[i].policy.notifies) {
            continue;
        }
        auto affects = i < fixed_rate_affects_.size() ? fixed_rate_affects_[i] : 0U;
        for (std::size_t j = 0; j < compute_systems_.size(); ++j) {
            if (affects & (1UL << j)) {
                in_edges[j]++;
            }
        }
    }

    // 根据入/出边数量划分系统类型
    auto classify_by_edges = [&](std::size_t idx) -> const char* {
        if (is_external_compute_source(idx)) {
            return "external";
        }
        const bool has_out = out_edges[idx] > 0;
        const bool has_in  = in_edges[idx] > 0;

        if (has_out && has_in)
            return "pipeline"; // 中间流水线节点
        if (!has_out)
            return "sink";     // 终点无输出
        return "internal";     // 起点无输入
    };

    // 分层打印拓扑层级子图（Level 0 ~ Level N）
    for (std::size_t level_idx = 0; level_idx < levels_.size(); ++level_idx) {
        const auto& level = levels_[level_idx];
        printf(
            "    subgraph L%d[\"Level %d: %zu systems\"]\n", (int)level_idx, (int)level_idx,
            level.size());
        printf("        direction TB\n");

        // 打印层级内所有并行系统，附带输入/输出通道计数
        for (const auto sys_idx : level) {
            const auto& name = compute_systems_[sys_idx].system->meta().name;
            const auto& meta = compute_systems_[sys_idx].system->meta();
            // 统计该系统读写通道总数
            const auto io_counts = count_channel_io(meta);

            const auto* sys_type = classify_by_edges(sys_idx);
            // 分配绘图样式
            const char* style_class = (strcmp(sys_type, "external") == 0) ? "inputStyle"
                                    : (strcmp(sys_type, "sink") == 0)     ? "outputStyle"
                                                                          : "pipelineStyle";
            // 外部系统额外标记文字
            const char* extra = (strcmp(sys_type, "external") == 0) ? " [external]" : "";

            // 节点文本：系统名 + (输入通道数,输出通道数)
            printf(
                "        C%d[\"C%d: %s%s\\n(%d in, %d out)\"]:::%s\n", (int)sys_idx, (int)sys_idx,
                name.c_str(), extra, (int)io_counts.inputs, (int)io_counts.outputs, style_class);
        }

        printf("    end\n\n");
    }

    // ========================================================================
    // 绘制唤醒依赖连线
    // ========================================================================

    // 1. 定时系统 → 计算系统 唤醒边
    for (std::size_t i = 0; i < fixed_rate_systems_.size(); ++i) {
        if (!fixed_rate_systems_[i].policy.notifies) {
            continue;
        }
        auto affects = i < fixed_rate_affects_.size() ? fixed_rate_affects_[i] : 0U;
        for (std::size_t j = 0; j < compute_systems_.size(); ++j) {
            if (affects & (1UL << j)) {
                printf("    E%d --> C%d\n", (int)i, (int)j);
            }
        }
    }

    // 2. 计算系统互相唤醒边（包含跨层级直接依赖，不局限相邻层级）
    for (std::size_t src_idx = 0; src_idx < compute_systems_.size(); ++src_idx) {
        auto src_affects = src_idx < compute_affects_.size() ? compute_affects_[src_idx] : 0U;
        // 循环取出掩码每一个置1的bit
        while (src_affects != 0) {
            // countr_zero 获取最低置1位下标
            const auto dst_idx = static_cast<std::size_t>(std::countr_zero(src_affects));
            // 清除最低bit
            src_affects &= src_affects - 1;
            if (src_idx != dst_idx) {
                printf("    C%d --> C%d\n", (int)src_idx, (int)dst_idx);
            }
        }
    }

    printf("```\n");
    // 追加流水线性能统计注释
    printf("\n%% Pipeline Analysis:\n");

    // 统计各类计算系统数量
    std::size_t external_count = 0, pipeline_count = 0, sink_count = 0, internal_count = 0;
    for (std::size_t i = 0; i < compute_systems_.size(); ++i) {
        const auto* sys_type = classify_by_edges(i);
        if (strcmp(sys_type, "external") == 0)
            external_count++;
        else if (strcmp(sys_type, "sink") == 0)
            sink_count++;
        else if (strcmp(sys_type, "internal") == 0)
            internal_count++;
        else
            pipeline_count++;
    }

    // 输出统计注释
    printf(
        "%% - Notifying fixed_rate sources: %zu\n",
        std::count_if(
            fixed_rate_systems_.begin(), fixed_rate_systems_.end(),
            [](const auto& entry) { return entry.policy.notifies; }));
    printf(
        "%% - Silent fixed_rate side inputs: %zu\n",
        std::count_if(
            fixed_rate_systems_.begin(), fixed_rate_systems_.end(),
            [](const auto& entry) { return !entry.policy.notifies; }));
    printf("%% - Total depth: %zu levels\n", (std::size_t)levels_.size());
    printf(
        "%% - Compute system types: %zu external, %zu pipeline, %zu sink, %zu internal\n",
        external_count, pipeline_count, sink_count, internal_count);
    printf("%% - Max parallelism: ");
    // 查找并行度最大的层级（同一层可同时运行系统最多）
    std::size_t max_parallel = 0;
    std::size_t max_level    = 0;
    for (std::size_t i = 0; i < levels_.size(); ++i) {
        if (levels_[i].size() > max_parallel) {
            max_parallel = levels_[i].size();
            max_level    = i;
        }
    }
    printf("%zu systems at Level %zu\n", max_parallel, max_level);
}


} // namespace talos::scheduler
