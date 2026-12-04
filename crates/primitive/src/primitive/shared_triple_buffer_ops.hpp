#pragma once

#include <atomic>
#include <cstdint>
#include <optional>

namespace talos::primitive {

inline constexpr std::uint8_t SHM_FLAG_NEW   = 0x80;
inline constexpr std::uint8_t SHM_INDEX_MASK = 0x03;

// 与具体共享内存布局无关的 SPSC 三缓冲操作。BufferType 必须包含：
// state(std::atomic<uint8_t>)、read_idx、write_idx、slots[3]。
template <typename BufferType, typename SlotType>
class SharedTripleBufferOps {
public:
    explicit SharedTripleBufferOps(BufferType* buffer) noexcept
        : buffer_(buffer) {}

    [[nodiscard]] SlotType& borrow_mut() noexcept {
        return buffer_->slots[buffer_->write_idx];
    }

    void publish() noexcept {
        const auto old = buffer_->state.exchange(
            buffer_->write_idx | SHM_FLAG_NEW, std::memory_order_acq_rel);
        buffer_->write_idx = old & SHM_INDEX_MASK;
    }

    [[nodiscard]] std::optional<const SlotType*> borrow() noexcept {
        auto expected = buffer_->state.load(std::memory_order_acquire);
        if (!(expected & SHM_FLAG_NEW)) {
            return std::nullopt;
        }

        auto ready_idx = expected & SHM_INDEX_MASK;
        if (auto desired = buffer_->read_idx; !buffer_->state.compare_exchange_strong(
                expected, desired, std::memory_order_acq_rel, std::memory_order_acquire)) {
            if (!(expected & SHM_FLAG_NEW)) {
                return std::nullopt;
            }
            ready_idx = expected & SHM_INDEX_MASK;
            desired   = buffer_->read_idx;
            if (!buffer_->state.compare_exchange_strong(
                    expected, desired, std::memory_order_acq_rel, std::memory_order_relaxed)) {
                return std::nullopt;
            }
        }

        buffer_->read_idx = ready_idx;
        return &buffer_->slots[ready_idx];
    }

    [[nodiscard]] const SlotType& current() const noexcept {
        return buffer_->slots[buffer_->read_idx];
    }

    [[nodiscard]] bool has_new_data() const noexcept {
        return buffer_->state.load(std::memory_order_acquire) & SHM_FLAG_NEW;
    }

private:
    BufferType* buffer_;
};

}  // namespace talos::primitive
