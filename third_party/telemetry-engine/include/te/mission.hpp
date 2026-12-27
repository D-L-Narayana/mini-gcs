#pragma once
// MissionItem: one entry of a MAVLink mission (the MISSION_ITEM_INT payload without addressing).

#include <cstdint>

#include "te/mavlink/generated/enums.hpp"

namespace te {

struct MissionItem {
    std::uint16_t seq = 0;
    std::uint8_t frame = mavlink::MAV_FRAME_GLOBAL_RELATIVE_ALT;
    std::uint16_t command = mavlink::MAV_CMD_NAV_WAYPOINT;
    std::uint8_t autocontinue = 1;
    float param1 = 0.0f;
    float param2 = 0.0f;
    float param3 = 0.0f;
    float param4 = 0.0f;
    std::int32_t x = 0;  ///< latitude * 1e7
    std::int32_t y = 0;  ///< longitude * 1e7
    float z = 0.0f;      ///< altitude in metres (relative to home for GLOBAL_RELATIVE_ALT)

    double lat_deg() const noexcept { return x * 1e-7; }
    double lon_deg() const noexcept { return y * 1e-7; }

    static MissionItem waypoint(double lat_deg, double lon_deg, float alt_m, float hold_s = 0.0f) noexcept {
        MissionItem it;
        it.command = mavlink::MAV_CMD_NAV_WAYPOINT;
        it.param1 = hold_s;
        it.x = static_cast<std::int32_t>(lat_deg * 1e7 + (lat_deg >= 0 ? 0.5 : -0.5));
        it.y = static_cast<std::int32_t>(lon_deg * 1e7 + (lon_deg >= 0 ? 0.5 : -0.5));
        it.z = alt_m;
        return it;
    }
    static MissionItem takeoff(float alt_m) noexcept {
        MissionItem it;
        it.command = mavlink::MAV_CMD_NAV_TAKEOFF;
        it.z = alt_m;
        return it;
    }
    static MissionItem return_to_launch() noexcept {
        MissionItem it;
        it.command = mavlink::MAV_CMD_NAV_RETURN_TO_LAUNCH;
        return it;
    }
    static MissionItem land() noexcept {
        MissionItem it;
        it.command = mavlink::MAV_CMD_NAV_LAND;
        return it;
    }
    static MissionItem change_speed(float speed_mps) noexcept {
        MissionItem it;
        it.command = mavlink::MAV_CMD_DO_CHANGE_SPEED;
        it.frame = mavlink::MAV_FRAME_MISSION;
        it.param1 = 1.0f;  // ground speed
        it.param2 = speed_mps;
        it.param3 = -1.0f;
        return it;
    }
};

}  // namespace te
