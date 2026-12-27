#pragma once
// SeqLock<T>: single-writer, multi-reader snapshot of a trivially copyable value.
//
// The telemetry thread publishes vehicle state hundreds of times per second while the UI
// thread reads it at display rate. A mutex would let a slow reader stall the writer; a
// seqlock makes the writer wait-free and readers lock-free (they retry if a write raced).
//
// The payload is stored as an array of relaxed atomics rather than a plain struct. A textbook
// seqlock memcpy()s a plain struct while it may be concurrently written, which is a data race
// (undefined behaviour) in the C++ memory model even though the torn value is discarded. Using
// atomic words keeps the same machine code on x86/ARM but is well-defined and ThreadSanitizer
// clean.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace te {

template <typename T>
class SeqLock {
    static_assert(std::is_trivially_copyable<T>::value, "SeqLock requires a trivially copyable type");
    static constexpr std::size_t kWords = (sizeof(T) + sizeof(std::uint64_t) - 1) / sizeof(std::uint64_t);

public:
    SeqLock() noexcept {
        for (std::size_t i = 0; i < kWords; ++i) words_[i].store(0, std::memory_order_relaxed);
    }

    /// Writer (one thread only).
    void store(const T& value) noexcept {
        std::uint64_t tmp[kWords] = {};
        std::memcpy(tmp, &value, sizeof(T));
        const std::uint64_t seq = seq_.load(std::memory_order_relaxed);
        seq_.store(seq + 1, std::memory_order_relaxed);  // odd: write in progress
        std::atomic_thread_fence(std::memory_order_release);
        for (std::size_t i = 0; i < kWords; ++i) words_[i].store(tmp[i], std::memory_order_relaxed);
        seq_.store(seq + 2, std::memory_order_release);  // even: stable
    }

    /// Reader (any thread). Always returns a consistent snapshot.
    T load() const noexcept {
        std::uint64_t tmp[kWords];
        for (;;) {
            const std::uint64_t before = seq_.load(std::memory_order_acquire);
            if (before & 1u) continue;  // writer active
            for (std::size_t i = 0; i < kWords; ++i) tmp[i] = words_[i].load(std::memory_order_relaxed);
            std::atomic_thread_fence(std::memory_order_acquire);
            if (seq_.load(std::memory_order_relaxed) == before) break;
        }
        T out;
        std::memcpy(&out, tmp, sizeof(T));
        return out;
    }

    /// Number of completed writes (useful for "has anything changed since I last looked?").
    std::uint64_t version() const noexcept { return seq_.load(std::memory_order_acquire) >> 1; }

private:
    std::atomic<std::uint64_t> seq_{0};
    std::atomic<std::uint64_t> words_[kWords];
};

}  // namespace te
