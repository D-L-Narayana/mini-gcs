#include "te/geo.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace te {
namespace geo {

double wrap360(double deg) noexcept {
    deg = std::fmod(deg, 360.0);
    return deg < 0.0 ? deg + 360.0 : deg;
}

double wrap180(double deg) noexcept {
    deg = std::fmod(deg + 180.0, 360.0);
    if (deg < 0.0) deg += 360.0;
    return deg - 180.0;
}

double distance_m(LatLon a, LatLon b) noexcept {
    const double lat1 = a.lat * kDegToRad;
    const double lat2 = b.lat * kDegToRad;
    const double dlat = lat2 - lat1;
    const double dlon = (b.lon - a.lon) * kDegToRad;
    const double s1 = std::sin(dlat / 2.0);
    const double s2 = std::sin(dlon / 2.0);
    const double h = s1 * s1 + std::cos(lat1) * std::cos(lat2) * s2 * s2;
    return 2.0 * kEarthRadiusM * std::asin(std::min(1.0, std::sqrt(h)));
}

double bearing_deg(LatLon a, LatLon b) noexcept {
    const double lat1 = a.lat * kDegToRad;
    const double lat2 = b.lat * kDegToRad;
    const double dlon = (b.lon - a.lon) * kDegToRad;
    const double y = std::sin(dlon) * std::cos(lat2);
    const double x = std::cos(lat1) * std::sin(lat2) - std::sin(lat1) * std::cos(lat2) * std::cos(dlon);
    return wrap360(std::atan2(y, x) * kRadToDeg);
}

LatLon destination(LatLon origin, double bearing, double dist) noexcept {
    const double lat1 = origin.lat * kDegToRad;
    const double lon1 = origin.lon * kDegToRad;
    const double brg = bearing * kDegToRad;
    const double ang = dist / kEarthRadiusM;
    const double lat2 = std::asin(std::sin(lat1) * std::cos(ang) + std::cos(lat1) * std::sin(ang) * std::cos(brg));
    const double lon2 =
        lon1 + std::atan2(std::sin(brg) * std::sin(ang) * std::cos(lat1), std::cos(ang) - std::sin(lat1) * std::sin(lat2));
    return LatLon{lat2 * kRadToDeg, wrap180(lon2 * kRadToDeg)};
}

Vec2 to_local(LatLon origin, LatLon p) noexcept {
    const double cos_lat = std::cos(origin.lat * kDegToRad);
    return Vec2{(p.lon - origin.lon) * kDegToRad * kEarthRadiusM * cos_lat, (p.lat - origin.lat) * kDegToRad * kEarthRadiusM};
}

LatLon from_local(LatLon origin, Vec2 v) noexcept {
    const double cos_lat = std::cos(origin.lat * kDegToRad);
    return LatLon{origin.lat + (v.y / kEarthRadiusM) * kRadToDeg, origin.lon + (v.x / (kEarthRadiusM * cos_lat)) * kRadToDeg};
}

Vec2 to_tile(LatLon p, double zoom) noexcept {
    const double n = std::pow(2.0, zoom);
    const double lat = std::max(-85.05112878, std::min(85.05112878, p.lat)) * kDegToRad;
    return Vec2{(p.lon + 180.0) / 360.0 * n, (1.0 - std::asinh(std::tan(lat)) / kPi) / 2.0 * n};
}

LatLon from_tile(Vec2 tile, double zoom) noexcept {
    const double n = std::pow(2.0, zoom);
    return LatLon{std::atan(std::sinh(kPi * (1.0 - 2.0 * tile.y / n))) * kRadToDeg, tile.x / n * 360.0 - 180.0};
}

double meters_per_pixel(double lat_deg, double zoom) noexcept {
    return 2.0 * kPi * 6378137.0 * std::cos(lat_deg * kDegToRad) / (256.0 * std::pow(2.0, zoom));
}

double path_length_m(const std::vector<LatLon>& path) noexcept {
    double total = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i) total += distance_m(path[i - 1], path[i]);
    return total;
}

double polygon_area_m2(const std::vector<LatLon>& polygon) noexcept {
    if (polygon.size() < 3) return 0.0;
    double twice_area = 0.0;
    Vec2 prev = to_local(polygon[0], polygon.back());
    for (const LatLon& ll : polygon) {
        const Vec2 cur = to_local(polygon[0], ll);
        twice_area += prev.x * cur.y - cur.x * prev.y;
        prev = cur;
    }
    return std::fabs(twice_area) / 2.0;
}

bool point_in_polygon(const std::vector<Vec2>& poly, Vec2 p) noexcept {
    bool inside = false;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        const bool crosses = (poly[i].y > p.y) != (poly[j].y > p.y);
        if (crosses && p.x < (poly[j].x - poly[i].x) * (p.y - poly[i].y) / (poly[j].y - poly[i].y) + poly[i].x) {
            inside = !inside;
        }
    }
    return inside;
}

namespace {
double perpendicular_distance(Vec2 p, Vec2 a, Vec2 b) noexcept {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    if (len2 <= 0.0) return std::hypot(p.x - a.x, p.y - a.y);
    double t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;  // clamp: distance to the segment, not the line
    t = std::max(0.0, std::min(1.0, t));
    return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}
}  // namespace

std::vector<std::size_t> simplify_rdp(const std::vector<Vec2>& points, double epsilon_m) {
    const std::size_t n = points.size();
    std::vector<std::size_t> kept;
    if (n == 0) return kept;
    if (n < 3) {
        for (std::size_t i = 0; i < n; ++i) kept.push_back(i);
        return kept;
    }
    std::vector<char> keep(n, 0);
    keep[0] = keep[n - 1] = 1;
    std::vector<std::pair<std::size_t, std::size_t>> stack;  // explicit stack instead of recursion
    stack.emplace_back(0, n - 1);
    while (!stack.empty()) {
        const std::pair<std::size_t, std::size_t> range = stack.back();
        stack.pop_back();
        double max_dist = 0.0;
        std::size_t index = range.first;
        for (std::size_t i = range.first + 1; i < range.second; ++i) {
            const double d = perpendicular_distance(points[i], points[range.first], points[range.second]);
            if (d > max_dist) {
                max_dist = d;
                index = i;
            }
        }
        if (max_dist > epsilon_m) {
            keep[index] = 1;
            if (index - range.first > 1) stack.emplace_back(range.first, index);
            if (range.second - index > 1) stack.emplace_back(index, range.second);
        }
    }
    for (std::size_t i = 0; i < n; ++i) {
        if (keep[i]) kept.push_back(i);
    }
    return kept;
}

std::vector<LatLon> survey_grid(const std::vector<LatLon>& polygon, const SurveyParams& params) {
    std::vector<LatLon> path;
    if (polygon.size() < 3 || params.spacing_m <= 0.0) return path;

    // Work in a local frame rotated so that the passes run along the +x axis.
    const LatLon origin = polygon[0];
    const double theta = (90.0 - params.angle_deg) * kDegToRad;  // compass heading -> math angle
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    std::vector<Vec2> poly;
    poly.reserve(polygon.size());
    double ymin = 0.0;
    double ymax = 0.0;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const Vec2 p = to_local(origin, polygon[i]);
        const Vec2 r{p.x * c + p.y * s, -p.x * s + p.y * c};  // rotate by -theta
        poly.push_back(r);
        if (i == 0 || r.y < ymin) ymin = r.y;
        if (i == 0 || r.y > ymax) ymax = r.y;
    }

    bool left_to_right = true;
    std::vector<double> xs;
    for (double y = ymin + params.spacing_m / 2.0; y < ymax; y += params.spacing_m) {
        xs.clear();
        for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
            const Vec2 a = poly[j];
            const Vec2 b = poly[i];
            if ((a.y > y) != (b.y > y)) xs.push_back(a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y));
        }
        std::sort(xs.begin(), xs.end());
        // Crossings pair up into inside-segments; concave polygons yield several per pass.
        std::vector<std::pair<double, double>> segments;
        for (std::size_t k = 0; k + 1 < xs.size(); k += 2) {
            const double x0 = xs[k] + params.margin_m;
            const double x1 = xs[k + 1] - params.margin_m;
            if (x1 > x0) segments.emplace_back(x0, x1);
        }
        if (segments.empty()) continue;
        if (!left_to_right) {
            std::reverse(segments.begin(), segments.end());
            for (auto& seg : segments) std::swap(seg.first, seg.second);
        }
        for (const auto& seg : segments) {
            for (const double x : {seg.first, seg.second}) {
                const Vec2 local{x * c - y * s, x * s + y * c};  // rotate back by +theta
                path.push_back(from_local(origin, local));
            }
        }
        left_to_right = !left_to_right;
    }
    return path;
}

}  // namespace geo
}  // namespace te
