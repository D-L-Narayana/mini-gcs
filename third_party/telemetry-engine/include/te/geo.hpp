#pragma once
// Geodesy and computational-geometry helpers used by mission planning and map rendering.

#include <cstddef>
#include <vector>

namespace te {
namespace geo {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kEarthRadiusM = 6371008.8;  // mean Earth radius
inline constexpr double kDegToRad = kPi / 180.0;
inline constexpr double kRadToDeg = 180.0 / kPi;

struct LatLon {
    double lat = 0.0;  ///< degrees
    double lon = 0.0;  ///< degrees
};

/// Local tangent-plane coordinates in metres (x = east, y = north).
struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

/// Great-circle distance (haversine), metres.
double distance_m(LatLon a, LatLon b) noexcept;
/// Initial great-circle bearing from a to b, degrees in [0, 360).
double bearing_deg(LatLon a, LatLon b) noexcept;
/// Point reached by travelling `distance_m` from `origin` on the given bearing.
LatLon destination(LatLon origin, double bearing_deg, double distance_m) noexcept;

/// Equirectangular projection around `origin` (accurate to centimetres within a few km).
Vec2 to_local(LatLon origin, LatLon p) noexcept;
LatLon from_local(LatLon origin, Vec2 v) noexcept;

/// Fractional Web-Mercator ("slippy map") tile coordinates at a zoom level.
Vec2 to_tile(LatLon p, double zoom) noexcept;
LatLon from_tile(Vec2 tile, double zoom) noexcept;
/// Ground resolution of a 256 px tile map at the given latitude and zoom.
double meters_per_pixel(double lat_deg, double zoom) noexcept;

/// Wraps an angle to [0, 360).
double wrap360(double deg) noexcept;
/// Wraps an angle to [-180, 180).
double wrap180(double deg) noexcept;

/// Total length of a polyline, metres.
double path_length_m(const std::vector<LatLon>& path) noexcept;
/// Area of a simple polygon, square metres (shoelace formula in the local plane).
double polygon_area_m2(const std::vector<LatLon>& polygon) noexcept;
/// Even-odd point-in-polygon test.
bool point_in_polygon(const std::vector<Vec2>& polygon, Vec2 p) noexcept;

/// Ramer-Douglas-Peucker polyline simplification. Returns the indices of the points to keep
/// (always includes the first and last). Iterative, so arbitrarily long tracks cannot overflow
/// the call stack. Worst case O(n^2), typically O(n log n).
std::vector<std::size_t> simplify_rdp(const std::vector<Vec2>& points, double epsilon_m);

struct SurveyParams {
    double spacing_m = 20.0;   ///< distance between adjacent passes (spray swath / camera footprint)
    double angle_deg = 0.0;    ///< heading of the passes, clockwise from north
    double margin_m = 0.0;     ///< inset from the polygon boundary along each pass
};

/// Boustrophedon ("lawn-mower") coverage path over a polygon: parallel passes `spacing_m`
/// apart, alternating direction. Scan-line / edge intersection, O(passes x edges).
std::vector<LatLon> survey_grid(const std::vector<LatLon>& polygon, const SurveyParams& params);

}  // namespace geo
}  // namespace te
