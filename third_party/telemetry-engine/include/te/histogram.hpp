#pragma once
// LatencyHistogram: fixed-memory log-linear histogram (HdrHistogram style) for latency samples.
// Each power-of-two range is split into 16 linear sub-buckets, giving <= 6.25 % relative error
// from nanoseconds to hours in about 5.5 KiB of counters. Recording is a handful of instructions and
// never allocates, so it can sit on the hot path of the dispatcher thread.

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#if defined(_MSC_VER)
#include <intrin.h>
#endif

namespace te {

/// Index of the most significant set bit (v must be non-zero).
inline int msb_index(std::uint64_t v) noexcept {
#if defined(__GNUC__) || defined(__clang__)
    return 63 - __builtin_clzll(v);
#elif defined(_MSC_VER) && defined(_M_X64)
    unsigned long idx = 0;
    _BitScanReverse64(&idx, v);
    return static_cast<int>(idx);
#else
    int msb = 63;
    while (((v >> msb) & 1u) == 0) --msb;
    return msb;
#endif
}

class LatencyHistogram {
public:
    static constexpr int kSubBits = 4;  // 16 sub-buckets per octave
    static constexpr int kSub = 1 << kSubBits;
    static constexpr int kOctaves = 44;  // up to ~4.8 hours in nanoseconds
    static constexpr int kBuckets = kOctaves * kSub;

    /// Single writer. Readers may call the query functions concurrently (values are approximate
    /// while the writer is active).
    void record(std::uint64_t value) noexcept {
        const int b = bucket_of(value);
        counts_[static_cast<std::size_t>(b)].store(counts_[static_cast<std::size_t>(b)].load(std::memory_order_relaxed) + 1,
                                                   std::memory_order_relaxed);
        count_.store(count_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
        sum_.store(sum_.load(std::memory_order_relaxed) + value, std::memory_order_relaxed);
        if (value > max_.load(std::memory_order_relaxed)) max_.store(value, std::memory_order_relaxed);
        if (value < min_.load(std::memory_order_relaxed)) min_.store(value, std::memory_order_relaxed);
    }

    std::uint64_t count() const noexcept { return count_.load(std::memory_order_relaxed); }
    std::uint64_t max() const noexcept { return count() ? max_.load(std::memory_order_relaxed) : 0; }
    std::uint64_t min() const noexcept { return count() ? min_.load(std::memory_order_relaxed) : 0; }
    double mean() const noexcept {
        const std::uint64_t n = count();
        return n ? static_cast<double>(sum_.load(std::memory_order_relaxed)) / static_cast<double>(n) : 0.0;
    }

    /// Value at quantile q in [0, 1] (upper edge of the bucket containing it).
    std::uint64_t percentile(double q) const noexcept {
        const std::uint64_t n = count();
        if (n == 0) return 0;
        std::uint64_t target = static_cast<std::uint64_t>(q * static_cast<double>(n) + 0.5);
        if (target < 1) target = 1;
        if (target > n) target = n;
        std::uint64_t seen = 0;
        for (int b = 0; b < kBuckets; ++b) {
            seen += counts_[static_cast<std::size_t>(b)].load(std::memory_order_relaxed);
            if (seen >= target) {
                const std::uint64_t hi = upper_edge(b);
                const std::uint64_t mx = max();
                return hi < mx ? hi : mx;
            }
        }
        return max();
    }

    void reset() noexcept {
        for (auto& c : counts_) c.store(0, std::memory_order_relaxed);
        count_.store(0, std::memory_order_relaxed);
        sum_.store(0, std::memory_order_relaxed);
        max_.store(0, std::memory_order_relaxed);
        min_.store(~std::uint64_t{0}, std::memory_order_relaxed);
    }

    static int bucket_of(std::uint64_t v) noexcept {
        if (v < static_cast<std::uint64_t>(kSub)) return static_cast<int>(v);  // exact for tiny values
        const int msb = msb_index(v);
        const int octave = msb - kSubBits + 1;
        const int sub = static_cast<int>((v >> (msb - kSubBits)) & static_cast<std::uint64_t>(kSub - 1));
        const int b = octave * kSub + sub;
        return b < kBuckets ? b : kBuckets - 1;
    }

    static std::uint64_t upper_edge(int bucket) noexcept {
        if (bucket < kSub) return static_cast<std::uint64_t>(bucket);
        const int octave = bucket / kSub;
        const int sub = bucket % kSub;
        const int shift = octave - 1;
        return ((static_cast<std::uint64_t>(kSub + sub) + 1) << shift) - 1;
    }

private:
    std::array<std::atomic<std::uint64_t>, kBuckets> counts_{};
    std::atomic<std::uint64_t> count_{0};
    std::atomic<std::uint64_t> sum_{0};
    std::atomic<std::uint64_t> max_{0};
    std::atomic<std::uint64_t> min_{~std::uint64_t{0}};
};

}  // namespace te
