#include "te/timeseries.hpp"

#include <cmath>

namespace te {

std::vector<Sample> lttb(const std::vector<Sample>& data, std::size_t threshold) {
    const std::size_t n = data.size();
    if (threshold >= n || threshold < 3) return data;

    std::vector<Sample> out;
    out.reserve(threshold);
    const double bucket = static_cast<double>(n - 2) / static_cast<double>(threshold - 2);
    std::size_t a = 0;  // index of the previously selected point
    out.push_back(data[0]);

    for (std::size_t i = 0; i < threshold - 2; ++i) {
        // Average of the *next* bucket: the third vertex of the triangle.
        std::size_t next_start = static_cast<std::size_t>(std::floor(static_cast<double>(i + 1) * bucket)) + 1;
        std::size_t next_end = static_cast<std::size_t>(std::floor(static_cast<double>(i + 2) * bucket)) + 1;
        if (next_end > n) next_end = n;
        if (next_start >= next_end) next_start = next_end - 1;
        double avg_t = 0.0;
        double avg_v = 0.0;
        for (std::size_t j = next_start; j < next_end; ++j) {
            avg_t += data[j].t;
            avg_v += data[j].v;
        }
        const double count = static_cast<double>(next_end - next_start);
        avg_t /= count;
        avg_v /= count;

        // Pick the point in the current bucket forming the largest triangle with a and the average.
        const std::size_t cur_start = static_cast<std::size_t>(std::floor(static_cast<double>(i) * bucket)) + 1;
        const std::size_t cur_end = static_cast<std::size_t>(std::floor(static_cast<double>(i + 1) * bucket)) + 1;
        double best_area = -1.0;
        std::size_t best = cur_start;
        for (std::size_t j = cur_start; j < cur_end && j < n - 1; ++j) {
            const double area = std::fabs((data[a].t - avg_t) * (data[j].v - data[a].v) -
                                          (data[a].t - data[j].t) * (avg_v - data[a].v));
            if (area > best_area) {
                best_area = area;
                best = j;
            }
        }
        out.push_back(data[best]);
        a = best;
    }
    out.push_back(data[n - 1]);
    return out;
}

}  // namespace te
