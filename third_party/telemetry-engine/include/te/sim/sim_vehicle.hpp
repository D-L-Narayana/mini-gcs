#pragma once
// SimVehicle / SimWorld: a small MAVLink vehicle simulator.
//
// It speaks real MAVLink 2 on both directions and mimics ArduPilot conventions (flight-mode
// numbers, arming rules, COMMAND_ACK results, STATUSTEXT wording, the mission protocol), so the
// exact same ground-station code paths run against it and against ArduPilot SITL or a real
// autopilot. It is a kinematic model (velocity/acceleration limited point mass with a derived
// attitude), not a physics simulation: its job is to produce a realistic, deterministic stream
// for development, demos, tests and benchmarks without any external dependency.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "te/geo.hpp"
#include "te/mavlink/frame.hpp"
#include "te/mavlink/parser.hpp"
#include "te/mission.hpp"

namespace te {
namespace sim {

enum class Airframe { Copter, Plane };

struct SimConfig {
    std::uint8_t sysid = 1;
    Airframe airframe = Airframe::Copter;
    geo::LatLon home{17.5110, 78.2752};
    float home_alt_msl_m = 545.0f;
    float heading_deg = 0.0f;           ///< initial heading
    float cruise_speed = 8.0f;          ///< copter waypoint speed / plane airspeed, m/s
    float climb_speed = 3.0f;           ///< m/s
    float descent_speed = 1.5f;         ///< m/s
    float rtl_alt_m = 15.0f;            ///< copter return altitude
    float battery_capacity_mah = 16000.0f;
    int battery_cells = 6;
    // plane only
    float loiter_radius_m = 90.0f;
    float start_alt_m = 110.0f;         ///< the plane starts airborne, loitering at this height
    float start_north_m = 0.0f;         ///< loiter centre relative to home
    float start_east_m = 0.0f;
    std::uint32_t seed = 1;             ///< noise generator seed (runs are deterministic)
    /// What happens when the final mission item is repeated after the upload completed (the
    /// ground station lost our MISSION_ACK): false answers MAV_MISSION_ERROR like ArduPilot
    /// (verified on SITL 4.7.3), true acknowledges again like PX4.
    bool reack_repeated_final_item = false;
};

using MissionItem = te::MissionItem;

class SimVehicle {
public:
    explicit SimVehicle(const SimConfig& config);

    /// Advances the model by dt seconds and appends the telemetry frames that became due.
    void step(double dt, std::vector<std::uint8_t>& out);

    /// Processes one frame from the ground station; replies are appended to `out`.
    void handle(const mavlink::Frame& frame, std::vector<std::uint8_t>& out);

    // ---- observers (tests, examples) -----------------------------------------------------------
    std::uint8_t sysid() const noexcept { return cfg_.sysid; }
    Airframe airframe() const noexcept { return cfg_.airframe; }
    bool armed() const noexcept { return armed_; }
    bool landed() const noexcept { return landed_; }
    std::uint32_t mode() const noexcept { return mode_; }
    geo::LatLon position() const noexcept;
    double alt_rel_m() const noexcept { return alt_; }
    double ground_speed() const noexcept;
    double battery_pct() const noexcept;
    double time_s() const noexcept { return t_; }
    std::size_t mission_size() const noexcept { return mission_.size(); }
    int mission_index() const noexcept { return mission_idx_; }

private:
    enum class Nav { Hold, Takeoff, Goto, Land };
    struct Stream {
        double period;
        double next;
    };

    template <typename M>
    void send(const M& msg, std::vector<std::uint8_t>& out);
    void statustext(std::uint8_t severity, const std::string& text, std::vector<std::uint8_t>& out);
    void ack(std::uint16_t command, std::uint8_t result, std::uint8_t tgt_sys, std::uint8_t tgt_comp,
             std::vector<std::uint8_t>& out);
    bool targets_me(std::uint8_t target_system) const noexcept { return target_system == 0 || target_system == cfg_.sysid; }

    void step_copter(double dt, std::vector<std::uint8_t>& out);
    void step_plane(double dt, std::vector<std::uint8_t>& out);
    void step_battery(double dt, std::vector<std::uint8_t>& out);
    void emit_telemetry(std::vector<std::uint8_t>& out);
    bool due(Stream& s) noexcept;

    void handle_command(std::uint16_t command, const float p[7], std::int32_t x, std::int32_t y, bool is_int,
                        std::uint8_t from_sys, std::uint8_t from_comp, std::vector<std::uint8_t>& out);
    bool set_mode(std::uint32_t mode, std::vector<std::uint8_t>& out);
    bool do_arm(bool arm, bool force, std::vector<std::uint8_t>& out);
    void hold_here() noexcept;
    void goto_local(double north, double east, double alt) noexcept;
    void start_mission_item(std::vector<std::uint8_t>& out);
    void complete_mission_item(std::vector<std::uint8_t>& out);
    void send_home(std::vector<std::uint8_t>& out);
    void send_mission_request(std::vector<std::uint8_t>& out);
    double noise() noexcept;  ///< uniform in [-1, 1]

    SimConfig cfg_;
    double t_ = 0.0;

    // local frame, origin at home: metres north/east, altitude above home
    double north_ = 0.0, east_ = 0.0, alt_ = 0.0;
    double vn_ = 0.0, ve_ = 0.0, vz_ = 0.0;
    double roll_ = 0.0, pitch_ = 0.0, yaw_ = 0.0;  // radians, yaw clockwise from north
    double rollspeed_ = 0.0, pitchspeed_ = 0.0, yawspeed_ = 0.0;
    double throttle_ = 0.0;

    bool armed_ = false;
    bool landed_ = true;
    std::uint32_t mode_ = 0;
    Nav nav_ = Nav::Hold;
    double tgt_north_ = 0.0, tgt_east_ = 0.0, tgt_alt_ = 0.0;
    double speed_ = 8.0;
    int rtl_phase_ = 0;
    double ground_armed_s_ = 0.0;
    double touchdown_s_ = 0.0;
    double wp_dist_ = 0.0;

    // plane loiter
    double loiter_n_ = 0.0, loiter_e_ = 0.0;

    // mission
    std::vector<MissionItem> mission_;
    int mission_idx_ = 0;
    bool mission_running_ = false;
    bool mission_complete_ = false;
    double hold_until_ = -1.0;
    double wp_hold_s_ = 0.0;
    bool fly_through_ = false;
    bool auto_rtl_ = false;
    bool auto_land_ = false;

    // mission upload in progress
    bool upload_active_ = false;
    std::uint16_t upload_count_ = 0;
    std::uint16_t upload_next_ = 0;
    std::vector<MissionItem> upload_items_;
    std::uint8_t upload_sys_ = 0, upload_comp_ = 0;
    double upload_last_request_s_ = 0.0;
    int upload_retries_ = 0;

    // battery
    double consumed_mah_ = 0.0;
    double current_a_ = 0.0;
    double voltage_ = 0.0;
    bool low_battery_warned_ = false;

    // gps
    double sats_ = 14.0;
    double hdop_ = 0.7;

    Stream hb_{1.0, 0.0}, sys_{0.5, 0.1}, gps_{0.2, 0.05}, att_{0.05, 0.0}, pos_{0.1, 0.02}, hud_{0.2, 0.04},
        batt_{1.0, 0.3}, navc_{0.5, 0.15}, mcur_{1.0, 0.45}, ext_{1.0, 0.6}, time_{2.0, 0.7}, home_{5.0, 1.0};
    std::uint8_t seq_ = 0;
    std::uint32_t rng_;
};

/// A set of simulated vehicles sharing one link.
class SimWorld {
public:
    SimVehicle& add_vehicle(const SimConfig& config);
    std::size_t vehicle_count() const noexcept { return vehicles_.size(); }
    SimVehicle& vehicle(std::size_t i) { return *vehicles_[i]; }
    const SimVehicle& vehicle(std::size_t i) const { return *vehicles_[i]; }

    /// Advances every vehicle; telemetry accumulates until drain().
    void step(double dt);
    /// Bytes sent by the ground station.
    void feed(const std::uint8_t* data, std::size_t n);
    /// Moves the accumulated telemetry bytes into `out` (replacing its contents).
    void drain(std::vector<std::uint8_t>& out);

private:
    std::vector<std::unique_ptr<SimVehicle>> vehicles_;
    mavlink::Parser parser_;
    std::vector<std::uint8_t> out_;
};

}  // namespace sim
}  // namespace te
