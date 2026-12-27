#pragma once
// Signal: a small "event count" used to park an idle consumer thread without losing wake-ups.
//
// Lock-free queues give no way to sleep, and naive "check queue, then wait on a condition
// variable" loses a wake-up when the producer publishes between the check and the wait.
// The protocol below is the classic Dekker / store-buffering pattern:
//
//      consumer                              producer
//      --------                              --------
//      sleepers_ = 1                         publish element
//      full fence                            full fence
//      if (!ready()) wait on condvar         if (sleepers_) lock; notify
//
// The two sequentially-consistent fences guarantee that at least one side observes the other:
// either the consumer sees the published element, or the producer sees the sleeper. Producers
// that run faster than the consumer never touch the mutex.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

#if defined(_MSC_VER) && (defined(_M_X64) || defined(_M_IX86))
#include <immintrin.h>
#endif

namespace te {

/// Hint to the CPU that we are in a spin-wait loop.
inline void cpu_relax() noexcept {
#if defined(_MSC_VER) && (defined(_M_X64) || defined(_M_IX86))
    _mm_pause();
#elif defined(__i386__) || defined(__x86_64__)
    __builtin_ia32_pause();
#elif defined(__aarch64__) || defined(__arm__)
    __asm__ __volatile__("yield");
#else
    std::this_thread::yield();
#endif
}

class Signal {
public:
    /// Producer side. Call after publishing (once per batch is enough).
    void notify() noexcept {
        std::atomic_thread_fence(std::memory_order_seq_cst);
        if (sleepers_.load(std::memory_order_relaxed) != 0) {
            {
                // Taking the mutex orders us after the sleeper's predicate check: it is either
                // already inside wait() (and receives the notify) or has not checked yet.
                std::lock_guard<std::mutex> lock(mutex_);
            }
            cv_.notify_all();
        }
    }

    /// Consumer side. Blocks until notified, `ready()` returns true, or the timeout elapses.
    template <typename Ready>
    void wait_for(std::chrono::microseconds timeout, Ready&& ready) {
        std::unique_lock<std::mutex> lock(mutex_);
        sleepers_.fetch_add(1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_seq_cst);
        if (!ready()) cv_.wait_for(lock, timeout);
        sleepers_.fetch_sub(1, std::memory_order_relaxed);
    }

private:
    std::atomic<int> sleepers_{0};
    std::mutex mutex_;
    std::condition_variable cv_;
};

/// Spin -> yield -> park back-off used by the pipeline threads when their input is empty.
class Backoff {
public:
    Backoff(int spins, int yields) noexcept : spins_(spins), yields_(yields) {}

    void reset() noexcept { idle_ = 0; }

    /// Returns true while the caller should keep polling; false means "park now".
    bool spin_or_yield() noexcept {
        if (idle_ < spins_) {
            cpu_relax();
            ++idle_;
            return true;
        }
        if (idle_ < spins_ + yields_) {
            std::this_thread::yield();
            ++idle_;
            return true;
        }
        return false;
    }

private:
    int spins_;
    int yields_;
    int idle_ = 0;
};

}  // namespace te
