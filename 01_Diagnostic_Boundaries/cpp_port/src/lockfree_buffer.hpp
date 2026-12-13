#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace rt {

// Wait-free Single-Writer, Lock-Free Multi-Reader latest-value snapshot buffer (SeqLock).
// Zero mutexes, zero heap allocations, zero priority inversion on the writer path.
template <typename T>
class SeqLockBuffer {
    static_assert(std::is_trivially_copyable_v<T>,
                  "SeqLockBuffer requires a trivially copyable payload");

public:
    SeqLockBuffer() = default;

    // Wait-free write (single producer only)
    void write(const T& value) noexcept {
        const std::uint64_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1, std::memory_order_relaxed); // Odd: write in progress
        std::atomic_thread_fence(std::memory_order_release); // Keep data_ write after odd seq on weakly-ordered CPUs
        data_ = value;
        seq_.store(s + 2, std::memory_order_release); // Even: consistent snapshot ready
    }

    // Lock-free consistent read (returns false if no value has been published yet)
    bool read(T& out) const noexcept {
        while (true) {
            const std::uint64_t s1 = seq_.load(std::memory_order_acquire);
            if (s1 == 0) {
                return false;
            }
            if ((s1 & 1ULL) != 0ULL) {
                continue; // Writer currently updating
            }
            const T copy = data_;
            std::atomic_thread_fence(std::memory_order_acquire);
            const std::uint64_t s2 = seq_.load(std::memory_order_relaxed);
            if (s1 == s2) {
                out = copy;
                return true;
            }
        }
    }

private:
    alignas(64) std::atomic<std::uint64_t> seq_{0};
    T data_{};
};

// Wait-free Single-Producer Single-Consumer (SPSC) bounded ring buffer.
// Cache-line padded head and tail indices avoid false sharing across CPU cores.
template <typename T, std::size_t Capacity>
class SpscRingBuffer {
    static_assert((Capacity >= 2) && ((Capacity & (Capacity - 1)) == 0),
                  "SpscRingBuffer Capacity must be a power of two >= 2");
    static_assert(std::is_trivially_copyable_v<T>,
                  "SpscRingBuffer requires a trivially copyable payload");

public:
    bool push(const T& item) noexcept {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        const std::size_t next = (tail + 1) & MASK;
        if (next == head_.load(std::memory_order_acquire)) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false; // Full
        }
        buffer_[tail] = item;
        tail_.store(next, std::memory_order_release);
        return true;
    }

    bool pop(T& out) noexcept {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        if (head == tail_.load(std::memory_order_acquire)) {
            return false; // Empty
        }
        out = buffer_[head];
        head_.store((head + 1) & MASK, std::memory_order_release);
        return true;
    }

    std::uint64_t droppedCount() const noexcept {
        return dropped_.load(std::memory_order_relaxed);
    }

private:
    static constexpr std::size_t MASK = Capacity - 1;

    alignas(64) std::atomic<std::size_t> head_{0};
    alignas(64) std::atomic<std::size_t> tail_{0};
    alignas(64) std::atomic<std::uint64_t> dropped_{0};
    std::array<T, Capacity> buffer_{};
};

} // namespace rt
