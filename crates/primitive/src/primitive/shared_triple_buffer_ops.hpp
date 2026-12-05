#pragma once

#include <atomic>
#include <cstdint>
#include <optional>

namespace talos::primitive {

// 标志位：最高位标记“有新数据发布”
inline constexpr std::uint8_t SHM_FLAG_NEW   = 0x80;
// 掩码：取出低 2 位，三缓冲索引只需要 0,1,2
inline constexpr std::uint8_t SHM_INDEX_MASK = 0x03;

/**
 * @brief 共享内存上的 SPSC 三缓冲操作封装
 *
 * 约束：传入的 BufferType 布局必须包含这几个成员：
 *   std::atomic<uint8_t> state;   // 状态字：最高位 SHM_FLAG_NEW + 低两位索引
 *   uint8_t read_idx;             // 消费者当前正在读的 slot 下标
 *   uint8_t write_idx;            // 生产者当前正在写的 slot 下标
 *   SlotType slots[3];           // 三块缓冲
 *
 * 模型：单生产者、单消费者（SPSC），三缓冲无锁。
 * 生产者：写一块 → publish 切换；消费者：捞最新发布块，标记已消费。
 */
template <typename BufferType, typename SlotType>
class SharedTripleBufferOps {
public:
    /// 构造：绑定到外部共享内存缓冲区（不拥有它，只是指针）
    explicit SharedTripleBufferOps(BufferType* buffer) noexcept
        : buffer_(buffer) {}

    /**
     * @brief 生产者：拿到当前可以写的缓冲引用
     * @return 待写入的 slot，直接修改它
     */
    [[nodiscard]] SlotType& borrow_mut() noexcept {
        return buffer_->slots[buffer_->write_idx];
    }

    /**
     * @brief 生产者发布：把刚写完的缓冲对外暴露给消费者
     *
     * state 编码规则：SHM_FLAG_NEW | 新就绪索引
     * exchange：原子交换，拿到旧的 state
     * 旧 state 的低两位，作为下一轮 write_idx（轮换写缓冲）
     */
    void publish() noexcept {
        // 把「当前写索引 + 新数据标记」原子写入 state
        // 同时取出旧 state
        const auto old = buffer_->state.exchange(
            buffer_->write_idx | SHM_FLAG_NEW, std::memory_order_acq_rel);

        // 旧 state 里的索引，成为下一次要写的缓冲下标
        // 实现三块缓冲轮换
        buffer_->write_idx = old & SHM_INDEX_MASK;
    }

    /**
     * @brief 消费者：尝试获取最新就绪数据
     *
     * 如果没有新数据返回 nullopt；成功则返回就绪块指针。
     * 成功之后，内部 read_idx 被更新到这个新下标。
     *
     * 逻辑：
     * 1. load state，看是否带 SHM_FLAG_NEW
     * 2. CAS 尝试清除标记，把 state 改成当前 read_idx（清除“新数据”标志）
     * 3. CAS 失败时重试一次，仍然失败就放弃，避免自旋卡死
     */
    [[nodiscard]] std::optional<const SlotType*> borrow() noexcept {
        // acquire：保证后面读 slots 能看到生产者的写入
        auto expected = buffer_->state.load(std::memory_order_acquire);

        // 没有新数据标记，直接返回空
        if (!(expected & SHM_FLAG_NEW)) {
            return std::nullopt;
        }

        // 就绪缓冲下标
        auto ready_idx = expected & SHM_INDEX_MASK;

        // desired：目标状态 = 当前 read_idx（清除 SHM_FLAG_NEW）
        if (auto desired = buffer_->read_idx; !buffer_->state.compare_exchange_strong(
                expected, desired, std::memory_order_acq_rel, std::memory_order_acquire)) {
            // CAS 失败，expected 已经被更新为最新 state
            if (!(expected & SHM_FLAG_NEW)) {
                // 中途生产者已经把新标记清掉了，没有新数据
                return std::nullopt;
            }

            // 拿到新的就绪索引，再试一次 CAS
            ready_idx = expected & SHM_INDEX_MASK;
            desired   = buffer_->read_idx;

            // 第二次 CAS，失败直接放弃
            if (!buffer_->state.compare_exchange_strong(
                    expected, desired, std::memory_order_acq_rel, std::memory_order_relaxed)) {
                return std::nullopt;
            }
        }

        // CAS 成功：我们接管了这块就绪缓冲，更新消费者读下标
        buffer_->read_idx = ready_idx;
        return &buffer_->slots[ready_idx];
    }

    /**
     * @brief 消费者：拿到上一次成功 borrow 选定的缓冲
     * 不会拉取新数据，只是访问当前正在读的那块
     */
    [[nodiscard]] const SlotType& current() const noexcept {
        return buffer_->slots[buffer_->read_idx];
    }

    /**
     * @brief 检查是否存在未被消费的新数据
     */
    [[nodiscard]] bool has_new_data() const noexcept {
        return buffer_->state.load(std::memory_order_acquire) & SHM_FLAG_NEW;
    }

private:
    // 指向外部共享内存的缓冲区，生命周期由调用方保证
    BufferType* buffer_;
};

}  // namespace talos::primitive
