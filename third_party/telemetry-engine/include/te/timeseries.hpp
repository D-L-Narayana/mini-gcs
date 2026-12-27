#pragma once
// Bounded time-series storage and visual down-sampling for telemetry plots.

#include <cstddef>
#include <vector>

namespace te {

struct Sample {
    double t = 0.0;
    double v = 0.0;
};

/// Fixed-capacity circular history: appending is O(1) and overwrites the oldest element once
/// full, so hours of telemetry occupy constant memory. Index 0 is always the oldest element.
template <typename T>
class RingHistory {
public:
    explicit RingHistory(std::size_t capacity) : buf_(capacity ? capacity : 1) {}

    void push(const T& value) {
        buf_[(start_ + size_) % buf_.size()] = value;
        if (size_ < buf_.size()) {
            ++size_;
        } else {
            start_ = (start_ + 1) % buf_.size();
        }
    }

    const T& operator[](std::size_t i) const { return buf_[(start_ + i) % buf_.size()]; }
    const T& back() const { return (*this)[size_ - 1]; }
    std::size_t size() const noexcept { return size_; }
    std::size_t capacity() const noexcept { return buf_.size(); }
    bool empty() const noexcept { return size_ == 0; }
    void clear() noexcept { start_ = size_ = 0; }

    /// Copies the contents (oldest first) into a contiguous vector.
    std::vector<T> to_vector() const {
        std::vector<T> out;
        out.reserve(size_);
        for (std::size_t i = 0; i < size_; ++i) out.push_back((*this)[i]);
        return out;
    }

private:
    std::vector<T> buf_;
    std::size_t start_ = 0;
    std::size_t size_ = 0;
};

/// Largest-Triangle-Three-Buckets down-sampling (Steinarsson, 2013): reduces a series to
/// `threshold` points while preserving its visual shape (peaks and troughs survive, unlike
/// naive every-n-th decimation). O(n). Returns the input unchanged if it is already small.
std::vector<Sample> lttb(const std::vector<Sample>& data, std::size_t threshold);

}  // namespace te
