#pragma once
// Bounded wait-free single-producer / single-consumer ring buffer.
//
//  * Slots are pre-allocated and value-initialised once (Disruptor style); push/pop never
//    allocate, so the hot path is free of malloc and of the page faults that come with it.
//  * head_ (consumer) and tail_ (producer) live on separate cache lines to avoid false sharing.
//  * Each side keeps a private cached copy of the other side's index and only re-reads the
//    shared atomic when the cache says "full"/"empty". In steady state a push or pop therefore
//    touches no cache line owned by the other thread.
//  * Two-phase API (try_begin_push/commit_push and front/pop) lets callers construct large
//    elements directly inside the slot, e.g. recv() straight into the ring.
//
// Exactly one thread may call the producer functions and exactly one the consumer functions.

#include <atomic>
#include <cstddef>
#include <memory>
#include <type_traits>
#include <utility>

namespace te {

inline constexpr std::size_t kCacheLineSize = 64;

inline std::size_t round_up_pow2(std::size_t v) noexcept {
    std::size_t p = 1;
    while (p < v) p <<= 1;
    return p;
}

template <typename T>
class SpscRing {
    static_assert(std::is_default_constructible<T>::value, "slots are pre-constructed");

public:
    /// Capacity is rounded up to a power of two so that indexing is a single AND.
    explicit SpscRing(std::size_t min_capacity)
        : capacity_(round_up_pow2(min_capacity < 2 ? 2 : min_capacity)),
          mask_(capacity_ - 1),
          slots_(new T[capacity_]()) {}

    SpscRing(const SpscRing&) = delete;
    SpscRing& operator=(const SpscRing&) = delete;

    // ---- producer side ---------------------------------------------------------------------

    /// Returns the slot the next element should be written into, or nullptr if the ring is full.
    T* try_begin_push() noexcept {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail - head_cache_ >= capacity_) {
            head_cache_ = head_.load(std::memory_order_acquire);
            if (tail - head_cache_ >= capacity_) return nullptr;
        }
        return &slots_[tail & mask_];
    }

    /// Publishes the slot obtained from try_begin_push().
    void commit_push() noexcept {
        tail_.store(tail_.load(std::memory_order_relaxed) + 1, std::memory_order_release);
    }

    template <typename U>
    bool try_push(U&& value) {
        T* slot = try_begin_push();
        if (slot == nullptr) return false;
        *slot = std::forward<U>(value);
        commit_push();
        return true;
    }

    // ---- consumer side ---------------------------------------------------------------------

    /// Returns the oldest element without removing it, or nullptr if the ring is empty.
    T* front() noexcept {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        if (head == tail_cache_) {
            tail_cache_ = tail_.load(std::memory_order_acquire);
            if (head == tail_cache_) return nullptr;
        }
        return &slots_[head & mask_];
    }

    /// Removes the element returned by front().
    void pop() noexcept {
        head_.store(head_.load(std::memory_order_relaxed) + 1, std::memory_order_release);
    }

    bool try_pop(T& out) {
        T* slot = front();
        if (slot == nullptr) return false;
        out = std::move(*slot);
        pop();
        return true;
    }

    // ---- any thread ------------------------------------------------------------------------

    /// Approximate number of queued elements (exact when called from the producer or consumer).
    std::size_t size_approx() const noexcept {
        const std::size_t head = head_.load(std::memory_order_acquire);
        const std::size_t tail = tail_.load(std::memory_order_acquire);
        const std::size_t n = tail - head;
        return n > capacity_ ? capacity_ : n;
    }
    bool empty_approx() const noexcept { return size_approx() == 0; }
    std::size_t capacity() const noexcept { return capacity_; }

private:
    const std::size_t capacity_;
    const std::size_t mask_;
    const std::unique_ptr<T[]> slots_;

    alignas(kCacheLineSize) std::atomic<std::size_t> tail_{0};  // written by the producer
    std::size_t head_cache_ = 0;                                // producer-private

    alignas(kCacheLineSize) std::atomic<std::size_t> head_{0};  // written by the consumer
    std::size_t tail_cache_ = 0;                                // consumer-private

    char pad_[kCacheLineSize - sizeof(std::atomic<std::size_t>) - sizeof(std::size_t)] = {};
};

}  // namespace te
