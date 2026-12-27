#pragma once
// CommandEncoder: builds the ground-station side of the MAVLink conversation (commands, guided
// targets, mission protocol). Every function returns one complete frame ready to be written to
// the link. Kept separate from any transport so it can be unit tested and reused by a GUI.

#include <cmath>
#include <cstdint>
#include <vector>

#include "te/mavlink/generated/enums.hpp"
#include "te/mavlink/generated/messages.hpp"
#include "te/mission.hpp"

namespace te {
namespace gcs {

using Bytes = std::vector<std::uint8_t>;

class CommandEncoder {
public:
    explicit CommandEncoder(std::uint8_t sysid = 255,
                            std::uint8_t compid = static_cast<std::uint8_t>(mavlink::MAV_COMP_ID_MISSIONPLANNER)) noexcept
        : sysid_(sysid), compid_(compid) {}

    std::uint8_t sysid() const noexcept { return sysid_; }
    std::uint8_t compid() const noexcept { return compid_; }

    /// Ground stations announce themselves once per second.
    Bytes heartbeat() {
        mavlink::Heartbeat m;
        m.type = static_cast<std::uint8_t>(mavlink::MAV_TYPE_GCS);
        m.autopilot = static_cast<std::uint8_t>(mavlink::MAV_AUTOPILOT_INVALID);
        m.system_status = static_cast<std::uint8_t>(mavlink::MAV_STATE_ACTIVE);
        return pack(m);
    }

    Bytes command_long(std::uint8_t target, std::uint16_t command, float p1 = 0, float p2 = 0, float p3 = 0, float p4 = 0,
                       float p5 = 0, float p6 = 0, float p7 = 0) {
        mavlink::CommandLong m;
        m.target_system = target;
        m.target_component = static_cast<std::uint8_t>(mavlink::MAV_COMP_ID_AUTOPILOT1);
        m.command = command;
        m.param1 = p1;
        m.param2 = p2;
        m.param3 = p3;
        m.param4 = p4;
        m.param5 = p5;
        m.param6 = p6;
        m.param7 = p7;
        return pack(m);
    }

    Bytes arm(std::uint8_t target, bool arm, bool force = false) {
        return command_long(target, mavlink::MAV_CMD_COMPONENT_ARM_DISARM, arm ? 1.0f : 0.0f, force ? 21196.0f : 0.0f);
    }
    Bytes takeoff(std::uint8_t target, float alt_m) {
        return command_long(target, mavlink::MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m);
    }
    Bytes set_mode(std::uint8_t target, std::uint32_t custom_mode) {
        return command_long(target, mavlink::MAV_CMD_DO_SET_MODE,
                            static_cast<float>(mavlink::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), static_cast<float>(custom_mode));
    }
    Bytes return_to_launch(std::uint8_t target) { return command_long(target, mavlink::MAV_CMD_NAV_RETURN_TO_LAUNCH); }
    Bytes land(std::uint8_t target) { return command_long(target, mavlink::MAV_CMD_NAV_LAND); }
    Bytes mission_start(std::uint8_t target) { return command_long(target, mavlink::MAV_CMD_MISSION_START); }
    Bytes change_speed(std::uint8_t target, float speed_mps) {
        return command_long(target, mavlink::MAV_CMD_DO_CHANGE_SPEED, 1.0f, speed_mps, -1.0f);
    }
    Bytes request_message(std::uint8_t target, std::uint32_t msgid) {
        return command_long(target, mavlink::MAV_CMD_REQUEST_MESSAGE, static_cast<float>(msgid));
    }
    Bytes set_message_interval(std::uint8_t target, std::uint32_t msgid, float interval_us) {
        return command_long(target, mavlink::MAV_CMD_SET_MESSAGE_INTERVAL, static_cast<float>(msgid), interval_us);
    }

    /// Legacy stream request, still the simplest way to make ArduPilot start sending telemetry.
    Bytes request_data_stream(std::uint8_t target, std::uint8_t stream_id, std::uint16_t rate_hz, bool start = true) {
        mavlink::RequestDataStream m;
        m.target_system = target;
        m.target_component = static_cast<std::uint8_t>(mavlink::MAV_COMP_ID_AUTOPILOT1);
        m.req_stream_id = stream_id;
        m.req_message_rate = rate_hz;
        m.start_stop = start ? 1 : 0;
        return pack(m);
    }

    /// "Fly here" in guided mode: position-only SET_POSITION_TARGET_GLOBAL_INT, altitude relative to home.
    Bytes goto_position(std::uint8_t target, double lat_deg, double lon_deg, float alt_rel_m) {
        using namespace mavlink;
        SetPositionTargetGlobalInt m;
        m.target_system = target;
        m.target_component = static_cast<std::uint8_t>(MAV_COMP_ID_AUTOPILOT1);
        m.coordinate_frame = static_cast<std::uint8_t>(MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
        m.type_mask = static_cast<std::uint16_t>(
            POSITION_TARGET_TYPEMASK_VX_IGNORE | POSITION_TARGET_TYPEMASK_VY_IGNORE | POSITION_TARGET_TYPEMASK_VZ_IGNORE |
            POSITION_TARGET_TYPEMASK_AX_IGNORE | POSITION_TARGET_TYPEMASK_AY_IGNORE | POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            POSITION_TARGET_TYPEMASK_YAW_IGNORE | POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE);
        m.lat_int = static_cast<std::int32_t>(std::lround(lat_deg * 1e7));
        m.lon_int = static_cast<std::int32_t>(std::lround(lon_deg * 1e7));
        m.alt = alt_rel_m;
        return pack(m);
    }

    /// MAV_CMD_DO_REPOSITION via COMMAND_INT (works for copters and planes; switches to guided).
    Bytes reposition(std::uint8_t target, double lat_deg, double lon_deg, float alt_rel_m, float speed_mps = -1.0f) {
        using namespace mavlink;
        CommandInt m;
        m.target_system = target;
        m.target_component = static_cast<std::uint8_t>(MAV_COMP_ID_AUTOPILOT1);
        m.frame = static_cast<std::uint8_t>(MAV_FRAME_GLOBAL_RELATIVE_ALT);
        m.command = static_cast<std::uint16_t>(MAV_CMD_DO_REPOSITION);
        m.param1 = speed_mps;
        m.param2 = 1.0f;  // MAV_DO_REPOSITION_FLAGS_CHANGE_MODE
        m.param4 = std::nanf("");
        m.x = static_cast<std::int32_t>(std::lround(lat_deg * 1e7));
        m.y = static_cast<std::int32_t>(std::lround(lon_deg * 1e7));
        m.z = alt_rel_m;
        return pack(m);
    }

    // ---- mission protocol ------------------------------------------------------------------------

    Bytes mission_count(std::uint8_t target, std::uint16_t count) {
        mavlink::MissionCount m;
        m.target_system = target;
        m.target_component = static_cast<std::uint8_t>(mavlink::MAV_COMP_ID_AUTOPILOT1);
        m.count = count;
        return pack(m);
    }
    Bytes mission_item(std::uint8_t target, const MissionItem& it) {
        mavlink::MissionItemInt m;
        m.target_system = target;
        m.target_component = static_cast<std::uint8_t>(mavlink::MAV_COMP_ID_AUTOPILOT1);
        m.seq = it.seq;
        m.frame = it.frame;
        m.command = it.command;
        m.autocontinue = it.autocontinue;
        m.param1 = it.param1;
        m.param2 = it.param2;
        m.param3 = it.param3;
        m.param4 = it.param4;
        m.x = it.x;
        m.y = it.y;
        m.z = it.z;
        return pack(m);
    }
    Bytes mission_request_list(std::uint8_t target) {
        mavlink::MissionRequestList m;
        m.target_system = target;
        m.target_component = static_cast<std::uint8_t>(mavlink::MAV_COMP_ID_AUTOPILOT1);
        return pack(m);
    }
    Bytes mission_request_int(std::uint8_t target, std::uint16_t seq) {
        mavlink::MissionRequestInt m;
        m.target_system = target;
        m.target_component = static_cast<std::uint8_t>(mavlink::MAV_COMP_ID_AUTOPILOT1);
        m.seq = seq;
        return pack(m);
    }
    Bytes mission_ack(std::uint8_t target, std::uint8_t type = static_cast<std::uint8_t>(mavlink::MAV_MISSION_ACCEPTED)) {
        mavlink::MissionAck m;
        m.target_system = target;
        m.target_component = static_cast<std::uint8_t>(mavlink::MAV_COMP_ID_AUTOPILOT1);
        m.type = type;
        return pack(m);
    }
    Bytes mission_clear_all(std::uint8_t target) {
        mavlink::MissionClearAll m;
        m.target_system = target;
        m.target_component = static_cast<std::uint8_t>(mavlink::MAV_COMP_ID_AUTOPILOT1);
        return pack(m);
    }

    template <typename M>
    Bytes pack(const M& msg) {
        std::uint8_t buf[mavlink::kMaxFrameLen];
        const std::size_t n = mavlink::encode(msg, sysid_, compid_, seq_++, buf);
        return Bytes(buf, buf + n);
    }

private:
    std::uint8_t sysid_;
    std::uint8_t compid_;
    std::uint8_t seq_ = 0;
};

}  // namespace gcs
}  // namespace te
