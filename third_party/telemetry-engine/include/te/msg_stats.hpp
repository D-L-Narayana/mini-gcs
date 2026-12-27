#pragma once
// MsgStats: per (system id, message id) counters for a "MAVLink inspector" view.
// Single writer (dispatcher thread), lock-free readers: a fixed open-addressing table whose
// keys are write-once and whose counters are relaxed atomics.

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "te/mavlink/frame.hpp"

namespace te {

class MsgStats {
public:
    static constexpr std::size_t kCapacity = 1024;  // power of two

    struct Row {
        std::uint8_t sysid = 0;
        std::uint32_t msgid = 0;
        std::uint64_t count = 0;
        std::uint64_t bytes = 0;
        std::uint64_t last_ns = 0;
    };

    /// Writer thread only.
    void on_frame(const mavlink::Frame& f) noexcept {
        const std::uint64_t key = make_key(f.sysid, f.msgid);
        std::size_t i = hash(key) & (kCapacity - 1);
        for (std::size_t probe = 0; probe < kCapacity; ++probe, i = (i + 1) & (kCapacity - 1)) {
            Entry& e = table_[i];
            const std::uint64_t k = e.key.load(std::memory_order_relaxed);
            if (k == 0) {
                e.count.store(0, std::memory_order_relaxed);
                e.key.store(key, std::memory_order_release);  // claim (we are the only writer)
                used_.store(used_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
            } else if (k != key) {
                continue;
            }
            e.count.store(e.count.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
            e.bytes.store(e.bytes.load(std::memory_order_relaxed) + f.raw_len, std::memory_order_relaxed);
            e.last_ns.store(f.rx_time_ns, std::memory_order_relaxed);
            return;
        }
        // table full: silently stop tracking new message types
    }

    /// Any thread. Copies up to `max` rows into `out`; returns the number written.
    std::size_t snapshot(Row* out, std::size_t max) const noexcept {
        std::size_t n = 0;
        for (std::size_t i = 0; i < kCapacity && n < max; ++i) {
            const Entry& e = table_[i];
            const std::uint64_t k = e.key.load(std::memory_order_acquire);
            if (k == 0) continue;
            out[n].sysid = static_cast<std::uint8_t>((k - 1) >> 32);
            out[n].msgid = static_cast<std::uint32_t>((k - 1) & 0xFFFFFFFFu);
            out[n].count = e.count.load(std::memory_order_relaxed);
            out[n].bytes = e.bytes.load(std::memory_order_relaxed);
            out[n].last_ns = e.last_ns.load(std::memory_order_relaxed);
            ++n;
        }
        return n;
    }

    std::size_t size() const noexcept { return used_.load(std::memory_order_relaxed); }

private:
    struct Entry {
        std::atomic<std::uint64_t> key{0};  // 0 = empty, otherwise make_key()
        std::atomic<std::uint64_t> count{0};
        std::atomic<std::uint64_t> bytes{0};
        std::atomic<std::uint64_t> last_ns{0};
    };

    static std::uint64_t make_key(std::uint8_t sysid, std::uint32_t msgid) noexcept {
        return ((static_cast<std::uint64_t>(sysid) << 32) | msgid) + 1;
    }
    static std::size_t hash(std::uint64_t k) noexcept {
        k ^= k >> 33;
        k *= 0xff51afd7ed558ccdULL;
        k ^= k >> 33;
        return static_cast<std::size_t>(k);
    }

    std::array<Entry, kCapacity> table_{};
    std::atomic<std::size_t> used_{0};
};

}  // namespace te
