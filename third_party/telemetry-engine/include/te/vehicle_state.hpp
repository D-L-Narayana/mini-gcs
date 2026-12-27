#pragma once
// VehicleState: the latest known state of one vehicle, assembled from many MAVLink messages.
// VehicleRegistry: tracks every vehicle heard on the link (keyed by MAVLink system id) and
// publishes each state through a SeqLock so that readers (UI, loggers) never block telemetry.

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "te/mavlink/frame.hpp"
#include "te/seqlock.hpp"

namespace te {

struct VehicleState {
    enum Valid : std::uint32_t {
        kHeartbeat = 1u << 0,
        kPosition = 1u << 1,
        kAttitude = 1u << 2,
        kVfrHud = 1u << 3,
        kBattery = 1u << 4,
        kGps = 1u << 5,
        kHome = 1u << 6,
        kNav = 1u << 7,
        kRadio = 1u << 8,
        kWind = 1u << 9,
    };

    // identity (HEARTBEAT)
    std::uint8_t sysid = 0;
    std::uint8_t compid = 0;
    std::uint8_t mav_type = 0;       ///< MAV_TYPE
    std::uint8_t autopilot = 0;      ///< MAV_AUTOPILOT
    std::uint8_t base_mode = 0;      ///< MAV_MODE_FLAG bitmask
    std::uint8_t system_status = 0;  ///< MAV_STATE
    std::uint8_t landed_state = 0;   ///< MAV_LANDED_STATE (0 = unknown)
    bool armed = false;
    std::uint32_t custom_mode = 0;   ///< autopilot specific flight mode number
    std::uint32_t valid = 0;         ///< bitmask of Valid: which groups have been received

    // position (GLOBAL_POSITION_INT)
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    float alt_msl_m = 0.0f;
    float alt_rel_m = 0.0f;
    float vel_n = 0.0f;  ///< m/s
    float vel_e = 0.0f;
    float vel_d = 0.0f;
    float heading_deg = 0.0f;

    // attitude (ATTITUDE), radians
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;

    // VFR_HUD
    float groundspeed = 0.0f;  ///< m/s
    float airspeed = 0.0f;     ///< m/s
    float climb = 0.0f;        ///< m/s
    float throttle = 0.0f;     ///< percent

    // SYS_STATUS / BATTERY_STATUS
    float battery_voltage = 0.0f;         ///< volts
    float battery_current = 0.0f;         ///< amps
    float battery_consumed_mah = 0.0f;
    std::int8_t battery_remaining = -1;   ///< percent, -1 unknown
    std::uint8_t gps_fix = 0;             ///< GPS_FIX_TYPE
    std::uint8_t satellites = 0;
    std::uint8_t rssi = 0;                ///< RADIO_STATUS local rssi
    float hdop = 0.0f;
    float load_pct = 0.0f;                ///< autopilot CPU load

    // HOME_POSITION
    double home_lat_deg = 0.0;
    double home_lon_deg = 0.0;
    float home_alt_msl_m = 0.0f;

    // navigation (NAV_CONTROLLER_OUTPUT / MISSION_CURRENT)
    float wp_dist_m = 0.0f;
    float nav_bearing_deg = 0.0f;
    float target_bearing_deg = 0.0f;
    std::uint16_t mission_seq = 0;
    std::uint16_t mission_total = 0;

    // WIND
    float wind_dir_deg = 0.0f;
    float wind_speed = 0.0f;

    // link bookkeeping
    std::uint64_t last_heartbeat_ns = 0;  ///< pipeline clock
    std::uint64_t last_msg_ns = 0;
    std::uint64_t msg_count = 0;          ///< frames received from the autopilot component
    std::uint64_t lost_count = 0;         ///< frames missed according to sequence numbers

    bool has(Valid v) const noexcept { return (valid & v) != 0; }
    /// Packet loss in percent since the vehicle was first heard.
    double loss_pct() const noexcept {
        const double total = static_cast<double>(msg_count + lost_count);
        return total > 0.0 ? 100.0 * static_cast<double>(lost_count) / total : 0.0;
    }
};

/// Human readable flight mode ("GUIDED", "RTL", ...) for ArduPilot copter/plane and PX4.
const char* flight_mode_name(std::uint8_t autopilot, std::uint8_t mav_type, std::uint32_t custom_mode) noexcept;

/// True for MAV_TYPE values that fly like a multirotor (used to pick the ArduCopter mode table).
bool is_multirotor(std::uint8_t mav_type) noexcept;

class VehicleRegistry {
public:
    static constexpr std::size_t kMaxVehicles = 16;

    /// Writer thread only: folds one frame into the matching vehicle state.
    void on_frame(const mavlink::Frame& frame) noexcept;

    /// Any thread.
    std::size_t count() const noexcept { return count_.load(std::memory_order_acquire); }

    /// Any thread, lock-free: consistent copy of vehicle `index` (0 .. count()-1).
    VehicleState snapshot(std::size_t index) const noexcept { return slots_[index].published.load(); }

    /// Any thread: monotonically increasing change counter for vehicle `index`.
    std::uint64_t version(std::size_t index) const noexcept { return slots_[index].published.version(); }

    /// Any thread: index of the vehicle with this system id, or -1.
    int index_of(std::uint8_t sysid) const noexcept;

private:
    struct Slot {
        SeqLock<VehicleState> published;
        VehicleState working;         // writer-private scratch copy
        std::atomic<int> sysid{-1};   // set once when the slot is claimed
        std::uint8_t last_seq = 0;
        bool have_seq = false;
    };

    Slot* find_or_create(std::uint8_t sysid, std::uint8_t compid, bool create) noexcept;

    std::array<Slot, kMaxVehicles> slots_;
    std::atomic<std::size_t> count_{0};
};

}  // namespace te
