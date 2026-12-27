#include "Vehicle.h"

#include <cmath>

#include "te/geo.hpp"
#include "te/mavlink/generated/enums.hpp"

namespace {

constexpr double kRadToDeg = 57.29577951308232;

// Fleet colours: distinguishable on a dark map, and from the accent / warning colours of the UI.
const char* const kFleetColors[] = {"#38bdf8", "#f59e0b", "#a78bfa", "#34d399", "#f472b6", "#fb7185", "#facc15", "#22d3ee"};
const char* const kCallsigns[] = {"ALPHA", "BRAVO", "CHARLIE", "DELTA", "ECHO", "FOXTROT", "GOLF", "HOTEL"};

struct ModeEntry {
    const char* name;
    std::uint32_t number;
};
// The modes an operator actually switches between; the full tables live in the engine.
const ModeEntry kCopterModes[] = {{"STABILIZE", 0}, {"ALT_HOLD", 2}, {"LOITER", 5}, {"GUIDED", 4},
                                  {"AUTO", 3},      {"RTL", 6},      {"LAND", 9},   {"BRAKE", 17}};
const ModeEntry kPlaneModes[] = {{"MANUAL", 0}, {"FBWA", 5}, {"CRUISE", 7}, {"LOITER", 12},
                                 {"GUIDED", 15}, {"AUTO", 10}, {"RTL", 11}};

bool differs(double a, double b, double eps) { return std::fabs(a - b) > eps; }

}  // namespace

Vehicle::Vehicle(int sysid, int fleetIndex, QObject* parent)
    : QObject(parent),
      sysid_(sysid),
      color_(QColor(QLatin1String(kFleetColors[fleetIndex % 8]))),
      callsign_(QLatin1String(kCallsigns[fleetIndex % 8])) {}

QStringList Vehicle::modes() const {
    QStringList out;
    if (isCopter_) {
        for (const ModeEntry& m : kCopterModes) out << QLatin1String(m.name);
    } else {
        for (const ModeEntry& m : kPlaneModes) out << QLatin1String(m.name);
    }
    return out;
}

std::uint32_t Vehicle::modeNumber(const QString& name) const {
    if (isCopter_) {
        for (const ModeEntry& m : kCopterModes) {
            if (name == QLatin1String(m.name)) return m.number;
        }
    } else {
        for (const ModeEntry& m : kPlaneModes) {
            if (name == QLatin1String(m.name)) return m.number;
        }
    }
    return 0xFFFFFFFFu;
}

QString Vehicle::stateText() const {
    if (!online_) return QStringLiteral("LINK LOST");
    if (!s_.armed) return QStringLiteral("DISARMED");
    return flying_ ? QStringLiteral("FLYING") : QStringLiteral("ARMED");
}

QString Vehicle::gpsFixText() const {
    switch (s_.gps_fix) {
        case 0:
        case 1: return QStringLiteral("NO FIX");
        case 2: return QStringLiteral("2D");
        case 3: return QStringLiteral("3D");
        case 4: return QStringLiteral("DGPS");
        case 5: return QStringLiteral("RTK FLT");
        case 6: return QStringLiteral("RTK FIX");
        default: return QStringLiteral("GPS");
    }
}

void Vehicle::setTarget(double lat, double lon) {
    hasTarget_ = true;
    targetLat_ = lat;
    targetLon_ = lon;
    emit targetChanged();
}

void Vehicle::clearTarget() {
    if (!hasTarget_) return;
    hasTarget_ = false;
    emit targetChanged();
}

void Vehicle::clearTrail() {
    trail_.clear();
    flightDistance_ = 0.0;
    emit trailChanged();
}

void Vehicle::apply(const te::VehicleState& n, std::uint64_t now_ns, double t_s) {
    const te::VehicleState o = s_;
    s_ = n;
    const bool first = first_;
    first_ = false;

    // ---- status ----------------------------------------------------------------------------------
    const bool online = n.last_heartbeat_ns != 0 && now_ns >= n.last_heartbeat_ns && (now_ns - n.last_heartbeat_ns) < 3'500'000'000ull;
    const bool copter = te::is_multirotor(n.mav_type);
    const QString type = copter ? QStringLiteral("Copter")
                                : (n.mav_type == te::mavlink::MAV_TYPE_FIXED_WING ? QStringLiteral("Plane") : QStringLiteral("Vehicle"));
    const QString mode = QString::fromLatin1(te::flight_mode_name(n.autopilot, n.mav_type, n.custom_mode));
    bool flying = false;
    if (n.armed) {
        if (n.landed_state == te::mavlink::MAV_LANDED_STATE_UNDEFINED) {
            flying = n.alt_rel_m > 0.5f || !copter;
        } else {
            flying = n.landed_state != te::mavlink::MAV_LANDED_STATE_ON_GROUND;
        }
    }
    const bool statusChange = first || online != online_ || type != typeName_ || mode != modeName_ || n.armed != o.armed || flying != flying_;
    if (!first) {
        if (online != online_) emit event(online ? 6 : 2, online ? QStringLiteral("Link restored") : QStringLiteral("Link lost: no heartbeat for 3.5 s"));
        if (n.armed != o.armed) emit event(n.armed ? 4 : 6, n.armed ? QStringLiteral("ARMED") : QStringLiteral("Disarmed"));
        if (mode != modeName_) emit event(6, QStringLiteral("Mode %1").arg(mode));
        if (o.battery_remaining >= 20 && n.battery_remaining >= 0 && n.battery_remaining < 20) {
            emit event(3, QStringLiteral("Battery low: %1 %").arg(n.battery_remaining));
        }
    }
    online_ = online;
    isCopter_ = copter;
    typeName_ = type;
    modeName_ = mode;
    flying_ = flying;
    if (statusChange) emit statusChanged();

    // ---- position --------------------------------------------------------------------------------
    const bool posChange = first || (n.valid & te::VehicleState::kPosition) != (o.valid & te::VehicleState::kPosition) ||
                           n.lat_deg != o.lat_deg || n.lon_deg != o.lon_deg || differs(n.alt_rel_m, o.alt_rel_m, 0.02) ||
                           differs(n.heading_deg, o.heading_deg, 0.2);
    const bool homeChange = first || (n.valid & te::VehicleState::kHome) != (o.valid & te::VehicleState::kHome) ||
                            n.home_lat_deg != o.home_lat_deg || n.home_lon_deg != o.home_lon_deg;
    if (posChange || homeChange) {
        distanceHome_ = (hasHome() && hasPosition())
                            ? te::geo::distance_m({n.home_lat_deg, n.home_lon_deg}, {n.lat_deg, n.lon_deg})
                            : 0.0;
    }
    if (posChange) emit positionChanged();
    if (homeChange) emit homeChanged();

    // ---- attitude --------------------------------------------------------------------------------
    const double roll = n.roll * kRadToDeg;
    const double pitch = n.pitch * kRadToDeg;
    if (first || differs(roll, rollDeg_, 0.05) || differs(pitch, pitchDeg_, 0.05)) {
        rollDeg_ = roll;
        pitchDeg_ = pitch;
        emit attitudeChanged();
    }

    // ---- flight data -----------------------------------------------------------------------------
    if (first || differs(n.groundspeed, o.groundspeed, 0.02) || differs(n.airspeed, o.airspeed, 0.02) ||
        differs(n.climb, o.climb, 0.02) || differs(n.throttle, o.throttle, 0.5) || differs(n.wp_dist_m, o.wp_dist_m, 0.5) ||
        n.mission_seq != o.mission_seq || n.mission_total != o.mission_total) {
        emit flightDataChanged();
    }

    // ---- system ----------------------------------------------------------------------------------
    bool systemChange = first || n.battery_remaining != o.battery_remaining || differs(n.battery_voltage, o.battery_voltage, 0.01) ||
                        differs(n.battery_current, o.battery_current, 0.05) || n.satellites != o.satellites ||
                        n.gps_fix != o.gps_fix || differs(n.hdop, o.hdop, 0.01) || n.lost_count != o.lost_count;
    if (t_s - rateTime_ >= 1.0) {
        messageRate_ = rateTime_ > 0.0 ? static_cast<double>(n.msg_count - rateCount_) / (t_s - rateTime_) : 0.0;
        rateCount_ = n.msg_count;
        rateTime_ = t_s;
        systemChange = true;
    }
    if (systemChange) emit systemChanged();

    // ---- target reached? -------------------------------------------------------------------------
    if (hasTarget_ && hasPosition()) {
        const bool guided = mode == QLatin1String("GUIDED");
        const double d = te::geo::distance_m({targetLat_, targetLon_}, {n.lat_deg, n.lon_deg});
        if (!guided || !n.armed || (copter && d < 2.0)) clearTarget();
    }

    appendTrail(t_s);
    sampleHistory(t_s);
}

void Vehicle::appendTrail(double t_s) {
    if (!hasPosition()) return;
    if (trail_.isEmpty()) {
        trail_.append(QPointF(s_.lon_deg, s_.lat_deg));
        lastTrailLat_ = s_.lat_deg;
        lastTrailLon_ = s_.lon_deg;
        trailDirty_ = true;
    } else {
        const double d = te::geo::distance_m({lastTrailLat_, lastTrailLon_}, {s_.lat_deg, s_.lon_deg});
        if (d >= 0.75 && d < 5000.0) {  // ignore jitter on the ground and position jumps
            trail_.append(QPointF(s_.lon_deg, s_.lat_deg));
            flightDistance_ += d;
            lastTrailLat_ = s_.lat_deg;
            lastTrailLon_ = s_.lon_deg;
            trailDirty_ = true;
        } else if (d >= 5000.0) {
            lastTrailLat_ = s_.lat_deg;
            lastTrailLon_ = s_.lon_deg;
        }
    }
    // Keep the trail bounded: when it grows past the budget, simplify it with
    // Ramer-Douglas-Peucker (0.6 m tolerance), which keeps corners and drops collinear points.
    if (trail_.size() > 2500) {
        const te::geo::LatLon origin{trail_.first().y(), trail_.first().x()};
        std::vector<te::geo::Vec2> local;
        local.reserve(static_cast<std::size_t>(trail_.size()));
        for (const QPointF& p : trail_) local.push_back(te::geo::to_local(origin, {p.y(), p.x()}));
        std::vector<std::size_t> keep = te::geo::simplify_rdp(local, 0.6);
        if (keep.size() > 1800) keep = te::geo::simplify_rdp(local, 2.0);
        QList<QPointF> reduced;
        reduced.reserve(static_cast<qsizetype>(keep.size()));
        for (std::size_t i : keep) reduced.append(trail_.at(static_cast<qsizetype>(i)));
        trail_ = reduced;
        trailDirty_ = true;
    }
    if (trailDirty_ && t_s - lastTrailEmit_ >= 0.1) {
        trailDirty_ = false;
        lastTrailEmit_ = t_s;
        emit trailChanged();
    }
}

QList<QPointF> Vehicle::downsample(const te::RingHistory<te::Sample>& h, std::size_t points) {
    // Largest-Triangle-Three-Buckets keeps peaks and dips, so the chart draws a few hundred
    // points yet shows every spike of a 20-minute history.
    const std::vector<te::Sample> reduced = te::lttb(h.to_vector(), points);
    QList<QPointF> out;
    out.reserve(static_cast<qsizetype>(reduced.size()));
    for (const te::Sample& s : reduced) out.append(QPointF(s.t, s.v));
    return out;
}

void Vehicle::sampleHistory(double t_s) {
    if (lastFlightTick_ >= 0.0 && flying_) flightSeconds_ += t_s - lastFlightTick_;
    lastFlightTick_ = t_s;
    if (lastSample_ >= 0.0 && t_s - lastSample_ < 0.2) return;
    lastSample_ = t_s;
    alt_.push({t_s, s_.alt_rel_m});
    speed_.push({t_s, s_.groundspeed});
    battery_.push({t_s, s_.battery_voltage});
    if (t_s - lastHistoryEmit_ >= 0.5) {
        lastHistoryEmit_ = t_s;
        altHistory_ = downsample(alt_, 240);
        speedHistory_ = downsample(speed_, 240);
        batteryHistory_ = downsample(battery_, 240);
        emit historyChanged();
    }
}
