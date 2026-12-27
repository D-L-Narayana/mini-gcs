#include "te/vehicle_state.hpp"

#include <limits>

#include "te/mavlink/generated/enums.hpp"
#include "te/mavlink/generated/messages.hpp"

namespace te {

using namespace mavlink;

bool is_multirotor(std::uint8_t t) noexcept {
    switch (t) {
        case MAV_TYPE_QUADROTOR:
        case MAV_TYPE_COAXIAL:
        case MAV_TYPE_HELICOPTER:
        case MAV_TYPE_HEXAROTOR:
        case MAV_TYPE_OCTOROTOR:
        case MAV_TYPE_TRICOPTER:
        case MAV_TYPE_DODECAROTOR:
        case MAV_TYPE_DECAROTOR:
            return true;
        default:
            return false;
    }
}

namespace {

const char* copter_mode(std::uint32_t m) noexcept {
    switch (m) {
        case 0: return "STABILIZE";
        case 1: return "ACRO";
        case 2: return "ALT_HOLD";
        case 3: return "AUTO";
        case 4: return "GUIDED";
        case 5: return "LOITER";
        case 6: return "RTL";
        case 7: return "CIRCLE";
        case 9: return "LAND";
        case 11: return "DRIFT";
        case 13: return "SPORT";
        case 14: return "FLIP";
        case 15: return "AUTOTUNE";
        case 16: return "POSHOLD";
        case 17: return "BRAKE";
        case 18: return "THROW";
        case 19: return "AVOID_ADSB";
        case 20: return "GUIDED_NOGPS";
        case 21: return "SMART_RTL";
        case 22: return "FLOWHOLD";
        case 23: return "FOLLOW";
        case 24: return "ZIGZAG";
        case 25: return "SYSTEMID";
        case 26: return "AUTOROTATE";
        case 27: return "AUTO_RTL";
        case 28: return "TURTLE";
        default: return "UNKNOWN";
    }
}

const char* plane_mode(std::uint32_t m) noexcept {
    switch (m) {
        case 0: return "MANUAL";
        case 1: return "CIRCLE";
        case 2: return "STABILIZE";
        case 3: return "TRAINING";
        case 4: return "ACRO";
        case 5: return "FBWA";
        case 6: return "FBWB";
        case 7: return "CRUISE";
        case 8: return "AUTOTUNE";
        case 10: return "AUTO";
        case 11: return "RTL";
        case 12: return "LOITER";
        case 13: return "TAKEOFF";
        case 14: return "AVOID_ADSB";
        case 15: return "GUIDED";
        case 17: return "QSTABILIZE";
        case 18: return "QHOVER";
        case 19: return "QLOITER";
        case 20: return "QLAND";
        case 21: return "QRTL";
        case 22: return "QAUTOTUNE";
        case 23: return "QACRO";
        case 24: return "THERMAL";
        case 25: return "LOITER_ALT_QLAND";
        default: return "UNKNOWN";
    }
}

const char* px4_mode(std::uint32_t custom_mode) noexcept {
    const std::uint32_t main_mode = (custom_mode >> 16) & 0xFFu;
    const std::uint32_t sub_mode = (custom_mode >> 24) & 0xFFu;
    switch (main_mode) {
        case 1: return "MANUAL";
        case 2: return "ALTCTL";
        case 3: return "POSCTL";
        case 4:
            switch (sub_mode) {
                case 1: return "AUTO.READY";
                case 2: return "AUTO.TAKEOFF";
                case 3: return "AUTO.LOITER";
                case 4: return "AUTO.MISSION";
                case 5: return "AUTO.RTL";
                case 6: return "AUTO.LAND";
                case 8: return "AUTO.FOLLOW";
                case 9: return "AUTO.PRECLAND";
                default: return "AUTO";
            }
        case 5: return "ACRO";
        case 6: return "OFFBOARD";
        case 7: return "STABILIZED";
        case 8: return "RATTITUDE";
        default: return "UNKNOWN";
    }
}

bool is_vehicle_heartbeat(const Heartbeat& hb) noexcept {
    if (hb.autopilot == MAV_AUTOPILOT_INVALID) return false;  // GCS, gimbals, cameras, ADS-B ...
    switch (hb.type) {
        case MAV_TYPE_GCS:
        case MAV_TYPE_ANTENNA_TRACKER:
        case MAV_TYPE_ONBOARD_CONTROLLER:
        case MAV_TYPE_GIMBAL:
        case MAV_TYPE_ADSB:
        case MAV_TYPE_CAMERA:
            return false;
        default:
            return true;
    }
}

}  // namespace

const char* flight_mode_name(std::uint8_t autopilot, std::uint8_t mav_type, std::uint32_t custom_mode) noexcept {
    if (autopilot == MAV_AUTOPILOT_PX4) return px4_mode(custom_mode);
    if (autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA) {
        return is_multirotor(mav_type) ? copter_mode(custom_mode) : plane_mode(custom_mode);
    }
    return "UNKNOWN";
}

int VehicleRegistry::index_of(std::uint8_t sysid) const noexcept {
    const std::size_t n = count();
    for (std::size_t i = 0; i < n; ++i) {
        if (slots_[i].sysid.load(std::memory_order_acquire) == sysid) return static_cast<int>(i);
    }
    return -1;
}

VehicleRegistry::Slot* VehicleRegistry::find_or_create(std::uint8_t sysid, std::uint8_t compid, bool create) noexcept {
    const std::size_t n = count_.load(std::memory_order_relaxed);
    for (std::size_t i = 0; i < n; ++i) {
        if (slots_[i].working.sysid == sysid) return &slots_[i];
    }
    if (!create || n >= kMaxVehicles) return nullptr;
    Slot& s = slots_[n];
    s.working = VehicleState();
    s.working.sysid = sysid;
    s.working.compid = compid;
    s.published.store(s.working);
    s.sysid.store(sysid, std::memory_order_release);
    count_.store(n + 1, std::memory_order_release);  // publish the slot only after it is initialised
    return &s;
}

void VehicleRegistry::on_frame(const Frame& f) noexcept {
    Slot* slot = nullptr;
    if (f.msgid == Heartbeat::kId) {
        Heartbeat hb;
        decode(f, hb);
        if (!is_vehicle_heartbeat(hb)) return;
        slot = find_or_create(f.sysid, f.compid, true);
        if (slot == nullptr || slot->working.compid != f.compid) return;
        VehicleState& s = slot->working;
        s.mav_type = hb.type;
        s.autopilot = hb.autopilot;
        s.base_mode = hb.base_mode;
        s.custom_mode = hb.custom_mode;
        s.system_status = hb.system_status;
        s.armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
        s.last_heartbeat_ns = f.rx_time_ns;
        s.valid |= VehicleState::kHeartbeat;
    } else {
        slot = find_or_create(f.sysid, f.compid, false);
        if (slot == nullptr || slot->working.compid != f.compid) return;
        VehicleState& s = slot->working;
        switch (f.msgid) {
            case GlobalPositionInt::kId: {
                GlobalPositionInt m;
                decode(f, m);
                // An autopilot without a position estimate yet (ArduPilot before its EKF has an
                // origin) streams this message with latitude and longitude both zero. Treating that
                // as a position would put the vehicle in the Gulf of Guinea and add thousands of
                // kilometres to any track, so the position only becomes valid with a real fix.
                if (m.lat != 0 || m.lon != 0) {
                    s.lat_deg = m.lat * 1e-7;
                    s.lon_deg = m.lon * 1e-7;
                    s.valid |= VehicleState::kPosition;
                }
                s.alt_msl_m = static_cast<float>(m.alt) * 1e-3f;
                s.alt_rel_m = static_cast<float>(m.relative_alt) * 1e-3f;
                s.vel_n = static_cast<float>(m.vx) * 1e-2f;
                s.vel_e = static_cast<float>(m.vy) * 1e-2f;
                s.vel_d = static_cast<float>(m.vz) * 1e-2f;
                if (m.hdg != std::numeric_limits<std::uint16_t>::max()) s.heading_deg = static_cast<float>(m.hdg) * 1e-2f;
                break;
            }
            case Attitude::kId: {
                Attitude m;
                decode(f, m);
                s.roll = m.roll;
                s.pitch = m.pitch;
                s.yaw = m.yaw;
                s.valid |= VehicleState::kAttitude;
                break;
            }
            case VfrHud::kId: {
                VfrHud m;
                decode(f, m);
                s.airspeed = m.airspeed;
                s.groundspeed = m.groundspeed;
                s.climb = m.climb;
                s.throttle = static_cast<float>(m.throttle);
                s.valid |= VehicleState::kVfrHud;
                break;
            }
            case SysStatus::kId: {
                SysStatus m;
                decode(f, m);
                if (m.voltage_battery != std::numeric_limits<std::uint16_t>::max()) {
                    s.battery_voltage = static_cast<float>(m.voltage_battery) * 1e-3f;
                }
                if (m.current_battery >= 0) s.battery_current = static_cast<float>(m.current_battery) * 1e-2f;
                s.battery_remaining = m.battery_remaining;
                s.load_pct = static_cast<float>(m.load) * 0.1f;
                s.valid |= VehicleState::kBattery;
                break;
            }
            case BatteryStatus::kId: {
                BatteryStatus m;
                decode(f, m);
                if (m.id == 0) {
                    if (m.current_consumed >= 0) s.battery_consumed_mah = static_cast<float>(m.current_consumed);
                    if (m.battery_remaining >= 0) s.battery_remaining = m.battery_remaining;
                }
                break;
            }
            case GpsRawInt::kId: {
                GpsRawInt m;
                decode(f, m);
                s.gps_fix = m.fix_type;
                s.satellites = m.satellites_visible == 255 ? 0 : m.satellites_visible;
                s.hdop = m.eph == std::numeric_limits<std::uint16_t>::max() ? 99.99f : static_cast<float>(m.eph) * 1e-2f;
                s.valid |= VehicleState::kGps;
                break;
            }
            case HomePosition::kId: {
                HomePosition m;
                decode(f, m);
                s.home_lat_deg = m.latitude * 1e-7;
                s.home_lon_deg = m.longitude * 1e-7;
                s.home_alt_msl_m = static_cast<float>(m.altitude) * 1e-3f;
                s.valid |= VehicleState::kHome;
                break;
            }
            case NavControllerOutput::kId: {
                NavControllerOutput m;
                decode(f, m);
                s.wp_dist_m = static_cast<float>(m.wp_dist);
                s.nav_bearing_deg = static_cast<float>(m.nav_bearing);
                s.target_bearing_deg = static_cast<float>(m.target_bearing);
                s.valid |= VehicleState::kNav;
                break;
            }
            case MissionCurrent::kId: {
                MissionCurrent m;
                decode(f, m);
                s.mission_seq = m.seq;
                if (m.total != std::numeric_limits<std::uint16_t>::max()) s.mission_total = m.total;
                break;
            }
            case ExtendedSysState::kId: {
                ExtendedSysState m;
                decode(f, m);
                s.landed_state = m.landed_state;
                break;
            }
            case RadioStatus::kId: {
                RadioStatus m;
                decode(f, m);
                s.rssi = m.rssi;
                s.valid |= VehicleState::kRadio;
                break;
            }
            case Wind::kId: {
                Wind m;
                decode(f, m);
                s.wind_dir_deg = m.direction;
                s.wind_speed = m.speed;
                s.valid |= VehicleState::kWind;
                break;
            }
            default:
                break;
        }
    }

    // Sequence numbers are per (system, component) and wrap at 256: gaps reveal lost frames.
    VehicleState& s = slot->working;
    if (slot->have_seq) {
        const std::uint8_t gap = static_cast<std::uint8_t>(f.seq - slot->last_seq - 1);
        s.lost_count += gap;
    }
    slot->have_seq = true;
    slot->last_seq = f.seq;
    ++s.msg_count;
    s.last_msg_ns = f.rx_time_ns;
    slot->published.store(s);
}

}  // namespace te
