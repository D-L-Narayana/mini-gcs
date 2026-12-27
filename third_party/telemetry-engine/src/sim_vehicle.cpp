#include "te/sim/sim_vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "te/mavlink/generated/enums.hpp"
#include "te/mavlink/generated/messages.hpp"

namespace te {
namespace sim {

using namespace mavlink;

namespace {

constexpr double kG = 9.80665;
constexpr double kPi = geo::kPi;
constexpr double kAccelH = 3.0;     // copter horizontal acceleration limit, m/s^2
constexpr double kAccelV = 2.5;     // copter vertical acceleration limit, m/s^2
constexpr double kWpRadius = 2.0;   // copter waypoint acceptance radius, m
constexpr double kPlaneWpRadius = 35.0;
constexpr double kPlaneBank = 40.0 * geo::kDegToRad;

double clampd(double v, double lo, double hi) noexcept { return v < lo ? lo : (v > hi ? hi : v); }

double wrap_pi(double a) noexcept {
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

/// Speed that still allows stopping at `dist` with deceleration `accel`, softened near zero.
double approach_speed(double dist, double accel, double vmax) noexcept {
    return std::min({vmax, std::sqrt(2.0 * accel * 0.7 * dist), dist * 1.5});
}

bool copter_mode_valid(std::uint32_t m) noexcept {
    switch (m) {
        case COPTER_MODE_STABILIZE:
        case COPTER_MODE_ALT_HOLD:
        case COPTER_MODE_AUTO:
        case COPTER_MODE_GUIDED:
        case COPTER_MODE_LOITER:
        case COPTER_MODE_RTL:
        case COPTER_MODE_LAND:
        case COPTER_MODE_POSHOLD:
        case COPTER_MODE_BRAKE:
        case COPTER_MODE_SMART_RTL:
            return true;
        default:
            return false;
    }
}

bool plane_mode_valid(std::uint32_t m) noexcept {
    switch (m) {
        case PLANE_MODE_CIRCLE:
        case PLANE_MODE_FLY_BY_WIRE_A:
        case PLANE_MODE_CRUISE:
        case PLANE_MODE_AUTO:
        case PLANE_MODE_RTL:
        case PLANE_MODE_LOITER:
        case PLANE_MODE_GUIDED:
            return true;
        default:
            return false;
    }
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// construction / helpers
// ---------------------------------------------------------------------------------------------

SimVehicle::SimVehicle(const SimConfig& config)
    : cfg_(config), speed_(config.cruise_speed), rng_(config.seed != 0 ? config.seed : 1u) {
    yaw_ = config.heading_deg * geo::kDegToRad;
    voltage_ = config.battery_cells * 4.2;
    // De-phase the telemetry streams of different vehicles so they do not all burst together.
    const double phase = 0.013 * static_cast<double>(config.sysid);
    for (Stream* s : {&hb_, &sys_, &gps_, &att_, &pos_, &hud_, &batt_, &navc_, &mcur_, &ext_, &time_, &home_}) {
        s->next += phase;
    }
    if (config.airframe == Airframe::Plane) {
        mode_ = PLANE_MODE_LOITER;
        armed_ = true;
        landed_ = false;
        loiter_n_ = config.start_north_m;
        loiter_e_ = config.start_east_m;
        north_ = loiter_n_ + config.loiter_radius_m;  // northmost point of the circle ...
        east_ = loiter_e_;
        yaw_ = kPi / 2.0;                              // ... flying east = clockwise
        alt_ = tgt_alt_ = config.start_alt_m;
        vn_ = speed_ * std::cos(yaw_);
        ve_ = speed_ * std::sin(yaw_);
    } else {
        mode_ = COPTER_MODE_STABILIZE;
    }
}

double SimVehicle::noise() noexcept {
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 17;
    rng_ ^= rng_ << 5;
    return static_cast<double>(rng_) / 2147483648.0 - 1.0;
}

geo::LatLon SimVehicle::position() const noexcept { return geo::from_local(cfg_.home, geo::Vec2{east_, north_}); }

double SimVehicle::ground_speed() const noexcept { return std::hypot(vn_, ve_); }

double SimVehicle::battery_pct() const noexcept {
    return clampd(100.0 * (1.0 - consumed_mah_ / cfg_.battery_capacity_mah), 0.0, 100.0);
}

template <typename M>
void SimVehicle::send(const M& msg, std::vector<std::uint8_t>& out) {
    std::uint8_t buf[kMaxFrameLen];
    const std::size_t n = encode(msg, cfg_.sysid, static_cast<std::uint8_t>(MAV_COMP_ID_AUTOPILOT1), seq_++, buf);
    out.insert(out.end(), buf, buf + n);
}

void SimVehicle::statustext(std::uint8_t severity, const std::string& text, std::vector<std::uint8_t>& out) {
    Statustext m;
    m.severity = severity;
    m.set_text(text);
    send(m, out);
}

void SimVehicle::ack(std::uint16_t command, std::uint8_t result, std::uint8_t tgt_sys, std::uint8_t tgt_comp,
                     std::vector<std::uint8_t>& out) {
    CommandAck m;
    m.command = command;
    m.result = result;
    m.target_system = tgt_sys;
    m.target_component = tgt_comp;
    send(m, out);
}

bool SimVehicle::due(Stream& s) noexcept {
    if (t_ < s.next) return false;
    s.next += s.period;
    if (s.next < t_) s.next = t_ + s.period;  // never try to catch up after a long pause
    return true;
}

void SimVehicle::hold_here() noexcept {
    nav_ = Nav::Hold;
    hold_until_ = -1.0;
    if (cfg_.airframe == Airframe::Plane) {
        loiter_n_ = north_;
        loiter_e_ = east_;
        return;
    }
    // Aim at the point where the vehicle can actually stop, so it brakes instead of springing back.
    const double v = std::hypot(vn_, ve_);
    const double stop = v * v / (2.0 * kAccelH);
    tgt_north_ = north_ + (v > 0.01 ? vn_ / v * stop : 0.0);
    tgt_east_ = east_ + (v > 0.01 ? ve_ / v * stop : 0.0);
    tgt_alt_ = alt_;
}

void SimVehicle::goto_local(double north, double east, double alt) noexcept {
    nav_ = Nav::Goto;
    hold_until_ = -1.0;
    fly_through_ = false;
    tgt_north_ = north;
    tgt_east_ = east;
    tgt_alt_ = alt;
    if (cfg_.airframe == Airframe::Plane) {
        loiter_n_ = north;
        loiter_e_ = east;
    }
}

// ---------------------------------------------------------------------------------------------
// time stepping
// ---------------------------------------------------------------------------------------------

void SimVehicle::step(double dt, std::vector<std::uint8_t>& out) {
    t_ += dt;
    if (cfg_.airframe == Airframe::Copter) {
        step_copter(dt, out);
    } else {
        step_plane(dt, out);
    }
    step_battery(dt, out);

    if (upload_active_ && t_ - upload_last_request_s_ > 1.0) {  // the ground station went quiet
        if (++upload_retries_ > 5) {
            upload_active_ = false;
            MissionAck nack;
            nack.target_system = upload_sys_;
            nack.target_component = upload_comp_;
            nack.type = static_cast<std::uint8_t>(MAV_MISSION_OPERATION_CANCELLED);
            send(nack, out);
        } else {
            send_mission_request(out);
        }
    }
    emit_telemetry(out);
}

void SimVehicle::step_copter(double dt, std::vector<std::uint8_t>& out) {
    const bool in_auto = (mode_ == COPTER_MODE_AUTO);
    const bool rtl = (mode_ == COPTER_MODE_RTL || mode_ == COPTER_MODE_SMART_RTL || (in_auto && auto_rtl_));
    const bool land_mode = (mode_ == COPTER_MODE_LAND || (in_auto && auto_land_));
    bool landing = false;

    // Like ArduCopter, disarm automatically if armed on the ground without taking off.
    if (armed_ && landed_ && nav_ != Nav::Takeoff && !land_mode && !rtl) {
        ground_armed_s_ += dt;
        if (ground_armed_s_ > 15.0) do_arm(false, true, out);
    } else {
        ground_armed_s_ = 0.0;
    }

    // ---- guidance: decide what the position controller should chase ---------------------------
    if (armed_) {
        if (rtl) {
            if (!landed_) {
                if (rtl_phase_ == 0) {  // climb to the return altitude where we are
                    if (alt_ >= tgt_alt_ - 0.5) {
                        rtl_phase_ = 1;
                        tgt_north_ = 0.0;
                        tgt_east_ = 0.0;
                    }
                } else if (rtl_phase_ == 1) {  // fly home
                    if (std::hypot(north_, east_) < 1.0 && ground_speed() < 0.6) rtl_phase_ = 2;
                } else {
                    landing = true;
                }
            }
        } else if (land_mode) {
            landing = !landed_;
        } else if (in_auto && mission_running_) {
            if (nav_ == Nav::Takeoff) {
                if (alt_ >= tgt_alt_ - 0.5) complete_mission_item(out);
            } else if (nav_ == Nav::Goto) {
                const double dist = std::hypot(tgt_north_ - north_, tgt_east_ - east_);
                if (dist < kWpRadius && std::fabs(tgt_alt_ - alt_) < 1.5) {
                    if (wp_hold_s_ > 0.0 && hold_until_ < 0.0) hold_until_ = t_ + wp_hold_s_;
                    if (hold_until_ < 0.0 || t_ >= hold_until_) complete_mission_item(out);
                }
            } else if (nav_ == Nav::Hold && hold_until_ >= 0.0 && t_ >= hold_until_) {
                complete_mission_item(out);
            }
        } else if (mode_ == COPTER_MODE_GUIDED) {
            if (nav_ == Nav::Takeoff && alt_ >= tgt_alt_ - 0.3) nav_ = Nav::Hold;
        }
    }

    // ---- position controller -> desired velocity ------------------------------------------------
    double des_vn = 0.0, des_ve = 0.0, des_vz = 0.0;
    const bool controlling = armed_ && (!landed_ || nav_ == Nav::Takeoff);
    if (controlling) {
        const double dn = tgt_north_ - north_;
        const double de = tgt_east_ - east_;
        const double dist = std::hypot(dn, de);
        wp_dist_ = dist;
        if (dist > 0.02) {
            const double v = fly_through_ ? std::min(speed_, std::max(1.5, dist * 1.5)) : approach_speed(dist, kAccelH, speed_);
            des_vn = v * dn / dist;
            des_ve = v * de / dist;
        }
        if (landing) {
            des_vz = -(alt_ > 10.0 ? cfg_.descent_speed : 0.6);
        } else {
            const double dz = tgt_alt_ - alt_;
            const double vmax = dz > 0.0 ? cfg_.climb_speed : cfg_.descent_speed;
            des_vz = (dz >= 0.0 ? 1.0 : -1.0) * approach_speed(std::fabs(dz), kAccelV, vmax);
        }
    } else {
        wp_dist_ = 0.0;
    }

    // ---- acceleration-limited velocity response -------------------------------------------------
    double dvn = des_vn - vn_;
    double dve = des_ve - ve_;
    const double dv = std::hypot(dvn, dve);
    const double max_dv = kAccelH * dt;
    if (dv > max_dv) {
        dvn *= max_dv / dv;
        dve *= max_dv / dv;
    }
    const double acc_n = dvn / dt;
    const double acc_e = dve / dt;
    vn_ += dvn;
    ve_ += dve;
    vz_ += clampd(des_vz - vz_, -kAccelV * dt, kAccelV * dt);

    if (controlling) {
        north_ += vn_ * dt;
        east_ += ve_ * dt;
        alt_ += vz_ * dt;
        if (landed_ && alt_ > 0.05) landed_ = false;  // lift-off
        if (!landed_ && alt_ <= 0.0 && vz_ <= 0.0) {  // touchdown
            alt_ = 0.0;
            vn_ = ve_ = vz_ = 0.0;
            landed_ = true;
            touchdown_s_ = t_;
            if (landing) statustext(MAV_SEVERITY_INFO, "Land complete", out);
            if (mission_running_ && (auto_rtl_ || auto_land_)) {
                // The mission's final RTL / LAND item is complete; ArduPilot reports it like any other.
                MissionItemReached reached;
                reached.seq = static_cast<std::uint16_t>(mission_idx_);
                send(reached, out);
            }
        }
    } else {
        vn_ = ve_ = vz_ = 0.0;
    }

    // After an automatic landing the motors stop and the vehicle disarms.
    if (armed_ && landed_ && (land_mode || rtl) && nav_ != Nav::Takeoff && t_ - touchdown_s_ > 1.0) {
        do_arm(false, true, out);
    }

    // ---- attitude derived from the motion ------------------------------------------------------
    const double prev_roll = roll_, prev_pitch = pitch_, prev_yaw = yaw_;
    const double speed_h = std::hypot(vn_, ve_);
    if (!landed_) {
        if (speed_h > 0.8 && wp_dist_ > 2.0) {  // face the direction of travel
            const double yaw_err = wrap_pi(std::atan2(ve_, vn_) - yaw_);
            yaw_ = wrap_pi(yaw_ + clampd(yaw_err, -1.6 * dt, 1.6 * dt));
        }
        const double cy = std::cos(yaw_), sy = std::sin(yaw_);
        const double acc_fwd = acc_n * cy + acc_e * sy;
        const double acc_right = -acc_n * sy + acc_e * cy;
        const double vel_fwd = vn_ * cy + ve_ * sy;
        const double vel_right = -vn_ * sy + ve_ * cy;
        const double drag = 0.018;  // ~1 degree of lean per m/s to overcome drag
        const double pitch_target = -(std::atan2(acc_fwd, kG) + drag * vel_fwd) + 0.004 * noise();
        const double roll_target = (std::atan2(acc_right, kG) + drag * vel_right) + 0.004 * noise();
        const double k = std::min(1.0, dt * 7.0);
        pitch_ += (pitch_target - pitch_) * k;
        roll_ += (roll_target - roll_) * k;
        throttle_ = clampd(0.39 + 0.08 * vz_ + 0.0035 * speed_h * speed_h, 0.1, 1.0);
    } else {
        roll_ *= 0.8;
        pitch_ *= 0.8;
        throttle_ = armed_ ? 0.12 : 0.0;
    }
    rollspeed_ = (roll_ - prev_roll) / dt;
    pitchspeed_ = (pitch_ - prev_pitch) / dt;
    yawspeed_ = wrap_pi(yaw_ - prev_yaw) / dt;
}

void SimVehicle::step_plane(double dt, std::vector<std::uint8_t>& out) {
    const double v = speed_;
    const bool in_auto = (mode_ == PLANE_MODE_AUTO) && mission_running_;
    double course;

    if (in_auto && nav_ == Nav::Goto && !auto_rtl_) {
        const double dn = tgt_north_ - north_;
        const double de = tgt_east_ - east_;
        wp_dist_ = std::hypot(dn, de);
        course = std::atan2(de, dn);
        if (wp_dist_ < kPlaneWpRadius) complete_mission_item(out);
    } else {
        if (in_auto && nav_ == Nav::Hold && hold_until_ >= 0.0 && t_ >= hold_until_) complete_mission_item(out);
        // Clockwise loiter: follow the tangent, corrected towards the circle by the radial error.
        const double dn = north_ - loiter_n_;
        const double de = east_ - loiter_e_;
        const double dist = std::hypot(dn, de);
        wp_dist_ = dist;
        const double theta = std::atan2(de, dn);
        const double beta = std::atan((dist - cfg_.loiter_radius_m) / 45.0);
        course = theta + kPi / 2.0 + beta;
    }

    const double max_rate = kG * std::tan(kPlaneBank) / v;  // coordinated-turn limit
    const double rate = clampd(wrap_pi(course - yaw_) * 1.2, -max_rate, max_rate);
    const double prev_roll = roll_, prev_pitch = pitch_;
    yaw_ = wrap_pi(yaw_ + rate * dt);
    yawspeed_ = rate;
    roll_ += (std::atan(v * rate / kG) + 0.006 * noise() - roll_) * std::min(1.0, dt * 3.0);

    const double vz_des = clampd((tgt_alt_ - alt_) * 0.4, -3.0, 3.5);
    vz_ += clampd(vz_des - vz_, -1.5 * dt, 1.5 * dt);
    pitch_ += (std::asin(clampd(vz_ / v, -0.4, 0.4)) + 0.035 + 0.004 * noise() - pitch_) * std::min(1.0, dt * 3.0);
    rollspeed_ = (roll_ - prev_roll) / dt;
    pitchspeed_ = (pitch_ - prev_pitch) / dt;

    vn_ = v * std::cos(yaw_);
    ve_ = v * std::sin(yaw_);
    north_ += vn_ * dt;
    east_ += ve_ * dt;
    alt_ += vz_ * dt;
    throttle_ = clampd(0.45 + 0.08 * vz_, 0.1, 1.0);
}

void SimVehicle::step_battery(double dt, std::vector<std::uint8_t>& out) {
    const double speed_h = std::hypot(vn_, ve_);
    if (cfg_.airframe == Airframe::Plane) {
        current_a_ = 9.0 + 2.5 * std::max(0.0, vz_);
    } else if (armed_ && !landed_) {
        current_a_ = 28.0 + 4.0 * std::max(0.0, vz_) + 0.15 * speed_h * speed_h;
    } else {
        current_a_ = armed_ ? 2.5 : 0.4;
    }
    current_a_ += 0.15 * noise();
    consumed_mah_ += current_a_ * dt / 3.6;  // A*s -> mAh
    const double soc = clampd(1.0 - consumed_mah_ / cfg_.battery_capacity_mah, 0.0, 1.0);
    voltage_ = cfg_.battery_cells * (3.50 + 0.70 * soc) - current_a_ * 0.02;
    if (!low_battery_warned_ && soc < 0.25) {
        low_battery_warned_ = true;
        statustext(MAV_SEVERITY_WARNING, "Battery 1 low", out);
    }
}

// ---------------------------------------------------------------------------------------------
// telemetry
// ---------------------------------------------------------------------------------------------

void SimVehicle::send_home(std::vector<std::uint8_t>& out) {
    HomePosition m;
    m.latitude = static_cast<std::int32_t>(std::lround(cfg_.home.lat * 1e7));
    m.longitude = static_cast<std::int32_t>(std::lround(cfg_.home.lon * 1e7));
    m.altitude = static_cast<std::int32_t>(std::lround(cfg_.home_alt_msl_m * 1000.0));
    m.q = {1.0f, 0.0f, 0.0f, 0.0f};
    send(m, out);
}

void SimVehicle::emit_telemetry(std::vector<std::uint8_t>& out) {
    const bool copter = cfg_.airframe == Airframe::Copter;
    const geo::LatLon pos = position();
    const std::uint32_t boot_ms = static_cast<std::uint32_t>(t_ * 1000.0);
    const double speed_h = std::hypot(vn_, ve_);
    const double heading_deg = geo::wrap360(yaw_ * geo::kRadToDeg);
    const bool flying = armed_ && !landed_;

    if (due(hb_)) {
        Heartbeat m;
        m.type = static_cast<std::uint8_t>(copter ? MAV_TYPE_QUADROTOR : MAV_TYPE_FIXED_WING);
        m.autopilot = static_cast<std::uint8_t>(MAV_AUTOPILOT_ARDUPILOTMEGA);
        std::uint32_t base = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_STABILIZE_ENABLED |
                             MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
        const bool guided_like = copter ? (mode_ == COPTER_MODE_AUTO || mode_ == COPTER_MODE_GUIDED ||
                                           mode_ == COPTER_MODE_RTL || mode_ == COPTER_MODE_LOITER)
                                        : (mode_ != PLANE_MODE_FLY_BY_WIRE_A);
        if (guided_like) base |= MAV_MODE_FLAG_GUIDED_ENABLED;
        if (armed_) base |= MAV_MODE_FLAG_SAFETY_ARMED;
        m.base_mode = static_cast<std::uint8_t>(base);
        m.custom_mode = mode_;
        m.system_status = static_cast<std::uint8_t>(flying ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
        send(m, out);
    }
    if (due(att_)) {
        Attitude m;
        m.time_boot_ms = boot_ms;
        m.roll = static_cast<float>(roll_);
        m.pitch = static_cast<float>(pitch_);
        m.yaw = static_cast<float>(wrap_pi(yaw_));
        m.rollspeed = static_cast<float>(rollspeed_);
        m.pitchspeed = static_cast<float>(pitchspeed_);
        m.yawspeed = static_cast<float>(yawspeed_);
        send(m, out);
    }
    if (due(pos_)) {
        GlobalPositionInt m;
        m.time_boot_ms = boot_ms;
        m.lat = static_cast<std::int32_t>(std::lround(pos.lat * 1e7));
        m.lon = static_cast<std::int32_t>(std::lround(pos.lon * 1e7));
        m.alt = static_cast<std::int32_t>(std::lround((cfg_.home_alt_msl_m + alt_) * 1000.0));
        m.relative_alt = static_cast<std::int32_t>(std::lround(alt_ * 1000.0));
        m.vx = static_cast<std::int16_t>(std::lround(vn_ * 100.0));
        m.vy = static_cast<std::int16_t>(std::lround(ve_ * 100.0));
        m.vz = static_cast<std::int16_t>(std::lround(-vz_ * 100.0));
        m.hdg = static_cast<std::uint16_t>(static_cast<std::uint32_t>(std::lround(heading_deg * 100.0)) % 36000u);
        send(m, out);
    }
    if (due(hud_)) {
        VfrHud m;
        m.airspeed = static_cast<float>(speed_h);
        m.groundspeed = static_cast<float>(speed_h);
        m.heading = static_cast<std::int16_t>(static_cast<int>(heading_deg) % 360);
        m.throttle = static_cast<std::uint16_t>(std::lround(throttle_ * 100.0));
        m.alt = static_cast<float>(cfg_.home_alt_msl_m + alt_);
        m.climb = static_cast<float>(vz_);
        send(m, out);
    }
    if (due(gps_)) {
        sats_ = clampd(sats_ + 0.2 * noise(), 11.0, 18.0);
        hdop_ = clampd(hdop_ + 0.01 * noise(), 0.55, 0.95);
        const geo::LatLon raw = geo::from_local(cfg_.home, geo::Vec2{east_ + 0.25 * noise(), north_ + 0.25 * noise()});
        GpsRawInt m;
        m.time_usec = static_cast<std::uint64_t>(t_ * 1e6);
        m.fix_type = static_cast<std::uint8_t>(GPS_FIX_TYPE_3D_FIX);
        m.lat = static_cast<std::int32_t>(std::lround(raw.lat * 1e7));
        m.lon = static_cast<std::int32_t>(std::lround(raw.lon * 1e7));
        m.alt = static_cast<std::int32_t>(std::lround((cfg_.home_alt_msl_m + alt_ + 0.4 * noise()) * 1000.0));
        m.eph = static_cast<std::uint16_t>(std::lround(hdop_ * 100.0));
        m.epv = static_cast<std::uint16_t>(std::lround(hdop_ * 140.0));
        m.vel = static_cast<std::uint16_t>(std::lround(speed_h * 100.0));
        m.cog = static_cast<std::uint16_t>(
            static_cast<std::uint32_t>(std::lround((speed_h > 0.5 ? geo::wrap360(std::atan2(ve_, vn_) * geo::kRadToDeg) : heading_deg) * 100.0)) %
            36000u);
        m.satellites_visible = static_cast<std::uint8_t>(std::lround(sats_));
        m.h_acc = 600;
        m.v_acc = 900;
        send(m, out);
    }
    if (due(sys_)) {
        SysStatus m;
        m.onboard_control_sensors_present = 0x1231FC2Fu;
        m.onboard_control_sensors_enabled = 0x1231FC2Fu;
        m.onboard_control_sensors_health = 0x1231FC2Fu;
        m.load = static_cast<std::uint16_t>(std::lround(220.0 + 30.0 * noise()));
        m.voltage_battery = static_cast<std::uint16_t>(std::lround(voltage_ * 1000.0));
        m.current_battery = static_cast<std::int16_t>(std::lround(current_a_ * 100.0));
        m.battery_remaining = static_cast<std::int8_t>(std::lround(battery_pct()));
        send(m, out);
    }
    if (due(batt_)) {
        BatteryStatus m;
        m.id = 0;
        m.battery_function = static_cast<std::uint8_t>(MAV_BATTERY_FUNCTION_ALL);
        m.type = static_cast<std::uint8_t>(MAV_BATTERY_TYPE_LIPO);
        m.temperature = std::numeric_limits<std::int16_t>::max();
        m.voltages.fill(std::numeric_limits<std::uint16_t>::max());
        m.voltages[0] = static_cast<std::uint16_t>(std::min(65534.0, std::round(voltage_ * 1000.0)));
        m.current_battery = static_cast<std::int16_t>(std::lround(current_a_ * 100.0));
        m.current_consumed = static_cast<std::int32_t>(std::lround(consumed_mah_));
        m.energy_consumed = -1;
        m.battery_remaining = static_cast<std::int8_t>(std::lround(battery_pct()));
        send(m, out);
    }
    if (due(navc_)) {
        NavControllerOutput m;
        m.nav_roll = static_cast<float>(roll_ * geo::kRadToDeg);
        m.nav_pitch = static_cast<float>(pitch_ * geo::kRadToDeg);
        const double tn = copter ? tgt_north_ : loiter_n_;
        const double te_ = copter ? tgt_east_ : loiter_e_;
        const double brg = geo::wrap360(std::atan2(te_ - east_, tn - north_) * geo::kRadToDeg);
        m.nav_bearing = static_cast<std::int16_t>(std::lround(brg));
        m.target_bearing = m.nav_bearing;
        m.wp_dist = static_cast<std::uint16_t>(std::min(65535.0, std::round(wp_dist_)));
        m.alt_error = static_cast<float>(tgt_alt_ - alt_);
        send(m, out);
    }
    if (due(mcur_)) {
        MissionCurrent m;
        m.seq = static_cast<std::uint16_t>(mission_idx_);
        m.total = static_cast<std::uint16_t>(mission_.size());
        // MISSION_STATE: 1 = no mission, 2 = not started, 3 = active, 4 = paused, 5 = complete
        m.mission_state = mission_.size() < 2 ? 1 : (mission_complete_ ? 5 : (mission_running_ ? 3 : (mission_idx_ > 1 ? 4 : 2)));
        m.mission_mode = mission_running_ ? 1 : 2;
        send(m, out);
    }
    if (due(ext_)) {
        ExtendedSysState m;
        std::uint32_t st = MAV_LANDED_STATE_ON_GROUND;
        if (!landed_) {
            st = MAV_LANDED_STATE_IN_AIR;
            if (nav_ == Nav::Takeoff) st = MAV_LANDED_STATE_TAKEOFF;
            if (copter && (mode_ == COPTER_MODE_LAND || auto_land_ || rtl_phase_ == 2) && vz_ < -0.1) st = MAV_LANDED_STATE_LANDING;
        }
        m.landed_state = static_cast<std::uint8_t>(st);
        send(m, out);
    }
    if (due(time_)) {
        SystemTime m;
        m.time_unix_usec = 1798329600000000ull + static_cast<std::uint64_t>(t_ * 1e6);
        m.time_boot_ms = boot_ms;
        send(m, out);
    }
    if (due(home_)) send_home(out);
}

// ---------------------------------------------------------------------------------------------
// arming / modes / mission execution
// ---------------------------------------------------------------------------------------------

bool SimVehicle::do_arm(bool arm, bool force, std::vector<std::uint8_t>& out) {
    if (arm) {
        if (armed_) return true;
        if (cfg_.airframe == Airframe::Copter) {
            const bool armable = mode_ == COPTER_MODE_STABILIZE || mode_ == COPTER_MODE_ALT_HOLD ||
                                 mode_ == COPTER_MODE_LOITER || mode_ == COPTER_MODE_GUIDED || mode_ == COPTER_MODE_POSHOLD;
            if (!armable && !force) {
                statustext(MAV_SEVERITY_CRITICAL, "Arm: Mode not armable", out);
                return false;
            }
        }
        if (battery_pct() < 5.0 && !force) {
            statustext(MAV_SEVERITY_CRITICAL, "PreArm: Battery failsafe", out);
            return false;
        }
        armed_ = true;
        ground_armed_s_ = 0.0;
        hold_here();
        statustext(MAV_SEVERITY_INFO, "Arming motors", out);
        send_home(out);
        return true;
    }
    if (!armed_) return true;
    if (!landed_ && !force) {
        statustext(MAV_SEVERITY_CRITICAL, "Disarm: Not landed", out);
        return false;
    }
    if (cfg_.airframe == Airframe::Plane) {
        statustext(MAV_SEVERITY_CRITICAL, "Disarm: Not landed", out);
        return false;  // the simulated aircraft never lands
    }
    armed_ = false;
    if (mission_running_ && (auto_rtl_ || auto_land_)) mission_complete_ = true;  // the mission ended with this landing
    mission_running_ = false;
    auto_rtl_ = auto_land_ = false;
    nav_ = Nav::Hold;
    if (!landed_) {  // forced in-flight disarm: the model simply ends the flight on the ground
        alt_ = 0.0;
        landed_ = true;
        statustext(MAV_SEVERITY_EMERGENCY, "Crash: Disarming", out);
    }
    vn_ = ve_ = vz_ = 0.0;
    statustext(MAV_SEVERITY_INFO, "Disarming motors", out);
    return true;
}

bool SimVehicle::set_mode(std::uint32_t mode, std::vector<std::uint8_t>& out) {
    const bool copter = cfg_.airframe == Airframe::Copter;
    if (copter ? !copter_mode_valid(mode) : !plane_mode_valid(mode)) return false;
    const std::uint32_t auto_mode = copter ? static_cast<std::uint32_t>(COPTER_MODE_AUTO) : static_cast<std::uint32_t>(PLANE_MODE_AUTO);
    if (mode == auto_mode && mission_.size() < 2) {
        statustext(MAV_SEVERITY_WARNING, "Mode change to AUTO failed: no mission", out);
        return false;
    }
    mode_ = mode;
    auto_rtl_ = auto_land_ = false;
    mission_running_ = false;

    if (mode == auto_mode) {
        mission_running_ = true;
        if (mission_complete_ || mission_idx_ < 1) mission_idx_ = 1;
        mission_complete_ = false;
        start_mission_item(out);
        return true;
    }
    if (copter) {
        if (mode == COPTER_MODE_RTL || mode == COPTER_MODE_SMART_RTL) {
            rtl_phase_ = 0;
            hold_here();
            nav_ = Nav::Goto;
            tgt_alt_ = std::max(alt_, static_cast<double>(cfg_.rtl_alt_m));
            if (landed_) touchdown_s_ = t_;
        } else if (mode == COPTER_MODE_LAND) {
            hold_here();
            nav_ = Nav::Land;
            if (landed_) touchdown_s_ = t_;
        } else {
            hold_here();
        }
    } else {
        if (mode == PLANE_MODE_RTL) {
            loiter_n_ = 0.0;
            loiter_e_ = 0.0;
            tgt_alt_ = cfg_.start_alt_m;
            nav_ = Nav::Hold;
        } else {
            hold_here();  // loiter about the point where the mode was entered
        }
    }
    return true;
}

void SimVehicle::start_mission_item(std::vector<std::uint8_t>& out) {
    const bool copter = cfg_.airframe == Airframe::Copter;
    hold_until_ = -1.0;
    wp_hold_s_ = 0.0;
    fly_through_ = false;
    char text[50];
    while (mission_idx_ < static_cast<int>(mission_.size())) {
        const MissionItem& it = mission_[static_cast<std::size_t>(mission_idx_)];
        switch (it.command) {
            case MAV_CMD_NAV_TAKEOFF:
                if (!copter) break;  // the simulated plane is already airborne
                std::snprintf(text, sizeof(text), "Mission: %d Takeoff", mission_idx_);
                statustext(MAV_SEVERITY_INFO, text, out);
                nav_ = Nav::Takeoff;
                tgt_north_ = north_;
                tgt_east_ = east_;
                tgt_alt_ = std::max(2.0, static_cast<double>(it.z));
                return;
            case MAV_CMD_NAV_WAYPOINT: {
                std::snprintf(text, sizeof(text), "Mission: %d WP", mission_idx_);
                statustext(MAV_SEVERITY_INFO, text, out);
                const geo::Vec2 local = geo::to_local(cfg_.home, geo::LatLon{it.lat_deg(), it.lon_deg()});
                goto_local(local.y, local.x, it.z);
                wp_hold_s_ = it.param1;
                // Keep the speed up through intermediate waypoints (no stop-and-go).
                const std::size_t next = static_cast<std::size_t>(mission_idx_) + 1;
                fly_through_ = copter && it.param1 <= 0.0f && next < mission_.size() &&
                               mission_[next].command == MAV_CMD_NAV_WAYPOINT;
                return;
            }
            case MAV_CMD_NAV_LOITER_TIME:
            case MAV_CMD_NAV_LOITER_UNLIM: {
                std::snprintf(text, sizeof(text), "Mission: %d Loiter", mission_idx_);
                statustext(MAV_SEVERITY_INFO, text, out);
                if (it.x != 0 || it.y != 0) {
                    const geo::Vec2 local = geo::to_local(cfg_.home, geo::LatLon{it.lat_deg(), it.lon_deg()});
                    goto_local(local.y, local.x, it.z > 0.0f ? it.z : alt_);
                }
                nav_ = Nav::Hold;
                hold_until_ = (it.command == MAV_CMD_NAV_LOITER_TIME) ? t_ + it.param1 : -1.0;
                return;
            }
            case MAV_CMD_NAV_RETURN_TO_LAUNCH:
                std::snprintf(text, sizeof(text), "Mission: %d RTL", mission_idx_);
                statustext(MAV_SEVERITY_INFO, text, out);
                auto_rtl_ = true;
                if (copter) {
                    rtl_phase_ = 0;
                    hold_here();
                    nav_ = Nav::Goto;
                    tgt_alt_ = std::max(alt_, static_cast<double>(cfg_.rtl_alt_m));
                } else {
                    loiter_n_ = 0.0;
                    loiter_e_ = 0.0;
                    tgt_alt_ = cfg_.start_alt_m;
                    nav_ = Nav::Hold;
                }
                return;
            case MAV_CMD_NAV_LAND:
                if (!copter) break;
                std::snprintf(text, sizeof(text), "Mission: %d Land", mission_idx_);
                statustext(MAV_SEVERITY_INFO, text, out);
                auto_land_ = true;
                hold_here();
                nav_ = Nav::Land;
                return;
            case MAV_CMD_DO_CHANGE_SPEED:
                if (it.param2 > 0.0f) speed_ = clampd(it.param2, 1.0, 30.0);
                break;
            default:
                break;  // unsupported items are skipped
        }
        ++mission_idx_;
    }
    mission_running_ = false;
    mission_complete_ = true;
    statustext(MAV_SEVERITY_INFO, "Mission complete", out);
    hold_here();
}

void SimVehicle::complete_mission_item(std::vector<std::uint8_t>& out) {
    MissionItemReached reached;
    reached.seq = static_cast<std::uint16_t>(mission_idx_);
    send(reached, out);
    char text[50];
    std::snprintf(text, sizeof(text), "Reached command #%d", mission_idx_);
    statustext(MAV_SEVERITY_INFO, text, out);
    ++mission_idx_;
    start_mission_item(out);
}

void SimVehicle::send_mission_request(std::vector<std::uint8_t>& out) {
    MissionRequestInt req;
    req.target_system = upload_sys_;
    req.target_component = upload_comp_;
    req.seq = upload_next_;
    req.mission_type = static_cast<std::uint8_t>(MAV_MISSION_TYPE_MISSION);
    send(req, out);
    upload_last_request_s_ = t_;
}

// ---------------------------------------------------------------------------------------------
// inbound frames
// ---------------------------------------------------------------------------------------------

void SimVehicle::handle_command(std::uint16_t command, const float p[7], std::int32_t x, std::int32_t y, bool is_int,
                                std::uint8_t from_sys, std::uint8_t from_comp, std::vector<std::uint8_t>& out) {
    const bool copter = cfg_.airframe == Airframe::Copter;
    std::uint8_t result = static_cast<std::uint8_t>(MAV_RESULT_ACCEPTED);
    const auto fail = [&result]() { result = static_cast<std::uint8_t>(MAV_RESULT_FAILED); };

    switch (command) {
        case MAV_CMD_COMPONENT_ARM_DISARM: {
            const bool force = std::fabs(p[1] - 21196.0f) < 0.5f;
            if (!do_arm(p[0] > 0.5f, force, out)) fail();
            break;
        }
        case MAV_CMD_NAV_TAKEOFF:
            if (copter && armed_ && landed_ && mode_ == COPTER_MODE_GUIDED) {
                nav_ = Nav::Takeoff;
                tgt_north_ = north_;
                tgt_east_ = east_;
                tgt_alt_ = std::max(1.0, static_cast<double>(p[6]));
            } else {
                fail();
            }
            break;
        case MAV_CMD_DO_SET_MODE:
            if (!set_mode(static_cast<std::uint32_t>(p[1]), out)) fail();
            break;
        case MAV_CMD_NAV_RETURN_TO_LAUNCH:
            if (!set_mode(copter ? static_cast<std::uint32_t>(COPTER_MODE_RTL) : static_cast<std::uint32_t>(PLANE_MODE_RTL), out)) fail();
            break;
        case MAV_CMD_NAV_LAND:
            if (!copter) {
                result = static_cast<std::uint8_t>(MAV_RESULT_UNSUPPORTED);
            } else if (!set_mode(COPTER_MODE_LAND, out)) {
                fail();
            }
            break;
        case MAV_CMD_MISSION_START:
            if (!armed_ || !set_mode(copter ? static_cast<std::uint32_t>(COPTER_MODE_AUTO) : static_cast<std::uint32_t>(PLANE_MODE_AUTO), out)) fail();
            break;
        case MAV_CMD_DO_REPOSITION: {
            const std::uint32_t guided = copter ? static_cast<std::uint32_t>(COPTER_MODE_GUIDED) : static_cast<std::uint32_t>(PLANE_MODE_GUIDED);
            const bool change_mode = (static_cast<std::uint32_t>(p[1]) & 1u) != 0;
            if (!armed_ || landed_) {
                fail();
                break;
            }
            if (mode_ != guided) {
                if (!change_mode || !set_mode(guided, out)) {
                    result = static_cast<std::uint8_t>(MAV_RESULT_DENIED);
                    break;
                }
            }
            const double lat = is_int ? x * 1e-7 : static_cast<double>(p[4]);
            const double lon = is_int ? y * 1e-7 : static_cast<double>(p[5]);
            const geo::Vec2 local = geo::to_local(cfg_.home, geo::LatLon{lat, lon});
            if (p[0] > 0.0f) speed_ = clampd(p[0], 1.0, 30.0);
            goto_local(local.y, local.x, p[6] > 0.0f ? static_cast<double>(p[6]) : alt_);
            break;
        }
        case MAV_CMD_DO_CHANGE_SPEED:
            if (p[1] > 0.0f) {
                speed_ = clampd(p[1], 1.0, 30.0);
            } else {
                fail();
            }
            break;
        case MAV_CMD_GET_HOME_POSITION:
            send_home(out);
            break;
        case MAV_CMD_REQUEST_MESSAGE: {
            const std::uint32_t msgid = static_cast<std::uint32_t>(p[0]);
            if (msgid == HomePosition::kId) {
                send_home(out);
            } else if (msgid == AutopilotVersion::kId) {
                AutopilotVersion v;
                v.capabilities = 0xF1EFu;
                v.flight_sw_version = (4u << 24) | (7u << 16) | (0u << 8) | 255u;
                v.vendor_id = 0x1209;
                v.product_id = 0x5741;
                v.uid = 0x53494D0000000000ull | cfg_.sysid;
                send(v, out);
            } else {
                result = static_cast<std::uint8_t>(MAV_RESULT_UNSUPPORTED);
            }
            break;
        }
        case MAV_CMD_SET_MESSAGE_INTERVAL:
            break;  // stream rates are fixed in the simulator; accept so clients do not retry
        default:
            result = static_cast<std::uint8_t>(MAV_RESULT_UNSUPPORTED);
            break;
    }
    ack(command, result, from_sys, from_comp, out);
}

void SimVehicle::handle(const Frame& f, std::vector<std::uint8_t>& out) {
    if (f.sysid == cfg_.sysid) return;  // our own traffic echoed back
    switch (f.msgid) {
        case CommandLong::kId: {
            CommandLong m;
            decode(f, m);
            if (!targets_me(m.target_system)) return;
            const float p[7] = {m.param1, m.param2, m.param3, m.param4, m.param5, m.param6, m.param7};
            handle_command(m.command, p, 0, 0, false, f.sysid, f.compid, out);
            break;
        }
        case CommandInt::kId: {
            CommandInt m;
            decode(f, m);
            if (!targets_me(m.target_system)) return;
            const float p[7] = {m.param1, m.param2, m.param3, m.param4, static_cast<float>(m.x * 1e-7),
                                static_cast<float>(m.y * 1e-7), m.z};
            handle_command(m.command, p, m.x, m.y, true, f.sysid, f.compid, out);
            break;
        }
        case SetMode::kId: {
            SetMode m;
            decode(f, m);
            if (!targets_me(m.target_system)) return;
            const bool ok = set_mode(m.custom_mode, out);
            ack(static_cast<std::uint16_t>(SetMode::kId), static_cast<std::uint8_t>(ok ? MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED),
                f.sysid, f.compid, out);
            break;
        }
        case SetPositionTargetGlobalInt::kId: {
            SetPositionTargetGlobalInt m;
            decode(f, m);
            if (!targets_me(m.target_system)) return;
            const std::uint32_t guided = cfg_.airframe == Airframe::Copter ? static_cast<std::uint32_t>(COPTER_MODE_GUIDED)
                                                                            : static_cast<std::uint32_t>(PLANE_MODE_GUIDED);
            if (mode_ != guided || !armed_ || landed_) return;  // silently ignored, as on a real autopilot
            const geo::Vec2 local = geo::to_local(cfg_.home, geo::LatLon{m.lat_int * 1e-7, m.lon_int * 1e-7});
            const bool ignore_z = (m.type_mask & POSITION_TARGET_TYPEMASK_Z_IGNORE) != 0;
            goto_local(local.y, local.x, ignore_z ? alt_ : static_cast<double>(m.alt));
            break;
        }
        case MissionCount::kId: {
            MissionCount m;
            decode(f, m);
            if (!targets_me(m.target_system) || m.mission_type != MAV_MISSION_TYPE_MISSION) return;
            upload_sys_ = f.sysid;
            upload_comp_ = f.compid;
            if (m.count == 0) {
                mission_.clear();
                mission_idx_ = 0;
                MissionAck a;
                a.target_system = f.sysid;
                a.target_component = f.compid;
                a.type = static_cast<std::uint8_t>(MAV_MISSION_ACCEPTED);
                send(a, out);
                return;
            }
            upload_active_ = true;
            upload_count_ = m.count;
            upload_next_ = 0;
            upload_retries_ = 0;
            upload_items_.clear();
            upload_items_.reserve(m.count);
            send_mission_request(out);
            break;
        }
        case MissionItemInt::kId: {
            MissionItemInt m;
            decode(f, m);
            if (!targets_me(m.target_system)) return;
            if (!upload_active_) {
                // An item outside a transfer. The interesting case is a repeat of the final item just
                // after a completed upload, which means the ground station lost our MISSION_ACK.
                MissionAck a;
                a.target_system = f.sysid;
                a.target_component = f.compid;
                const bool repeat_of_final = f.sysid == upload_sys_ && !mission_.empty() && m.seq + 1u == mission_.size();
                a.type = static_cast<std::uint8_t>(repeat_of_final && cfg_.reack_repeated_final_item ? MAV_MISSION_ACCEPTED
                                                                                                    : MAV_MISSION_ERROR);
                send(a, out);
                return;
            }
            if (m.seq != upload_next_) {  // out of order: ask again for the one we need
                send_mission_request(out);
                return;
            }
            MissionItem it;
            it.seq = m.seq;
            it.frame = m.frame;
            it.command = m.command;
            it.autocontinue = m.autocontinue;
            it.param1 = m.param1;
            it.param2 = m.param2;
            it.param3 = m.param3;
            it.param4 = m.param4;
            it.x = m.x;
            it.y = m.y;
            it.z = m.z;
            upload_items_.push_back(it);
            ++upload_next_;
            upload_retries_ = 0;
            if (upload_next_ >= upload_count_) {
                upload_active_ = false;
                mission_.swap(upload_items_);
                mission_idx_ = 0;
                mission_complete_ = false;
                MissionAck a;
                a.target_system = upload_sys_;
                a.target_component = upload_comp_;
                a.type = static_cast<std::uint8_t>(MAV_MISSION_ACCEPTED);
                send(a, out);
                char text[50];
                std::snprintf(text, sizeof(text), "Flight plan received: %u items", static_cast<unsigned>(mission_.size()));
                statustext(MAV_SEVERITY_INFO, text, out);
            } else {
                send_mission_request(out);
            }
            break;
        }
        case MissionRequestList::kId: {
            MissionRequestList m;
            decode(f, m);
            if (!targets_me(m.target_system)) return;
            MissionCount c;
            c.target_system = f.sysid;
            c.target_component = f.compid;
            c.count = static_cast<std::uint16_t>(mission_.size());
            send(c, out);
            break;
        }
        case MissionRequestInt::kId:
        case MissionRequest::kId: {
            std::uint16_t seq = 0;
            std::uint8_t target = 0;
            if (f.msgid == MissionRequestInt::kId) {
                MissionRequestInt m;
                decode(f, m);
                seq = m.seq;
                target = m.target_system;
            } else {
                MissionRequest m;
                decode(f, m);
                seq = m.seq;
                target = m.target_system;
            }
            if (!targets_me(target)) return;
            if (seq >= mission_.size()) {
                MissionAck a;
                a.target_system = f.sysid;
                a.target_component = f.compid;
                a.type = static_cast<std::uint8_t>(MAV_MISSION_INVALID_SEQUENCE);
                send(a, out);
                return;
            }
            const MissionItem& it = mission_[seq];
            MissionItemInt m;
            m.target_system = f.sysid;
            m.target_component = f.compid;
            m.seq = seq;
            m.frame = it.frame;
            m.command = it.command;
            m.current = (static_cast<int>(seq) == mission_idx_) ? 1 : 0;
            m.autocontinue = it.autocontinue;
            m.param1 = it.param1;
            m.param2 = it.param2;
            m.param3 = it.param3;
            m.param4 = it.param4;
            m.x = it.x;
            m.y = it.y;
            m.z = it.z;
            if (seq == 0) {  // ArduPilot convention: item 0 is the home position
                m.x = static_cast<std::int32_t>(std::lround(cfg_.home.lat * 1e7));
                m.y = static_cast<std::int32_t>(std::lround(cfg_.home.lon * 1e7));
            }
            send(m, out);
            break;
        }
        case MissionClearAll::kId: {
            MissionClearAll m;
            decode(f, m);
            if (!targets_me(m.target_system)) return;
            mission_.clear();
            mission_idx_ = 0;
            mission_complete_ = false;
            if (mission_running_) {
                mission_running_ = false;
                hold_here();
            }
            MissionAck a;
            a.target_system = f.sysid;
            a.target_component = f.compid;
            a.type = static_cast<std::uint8_t>(MAV_MISSION_ACCEPTED);
            send(a, out);
            break;
        }
        default:
            break;
    }
}

// ---------------------------------------------------------------------------------------------
// SimWorld
// ---------------------------------------------------------------------------------------------

SimVehicle& SimWorld::add_vehicle(const SimConfig& config) {
    vehicles_.emplace_back(new SimVehicle(config));
    return *vehicles_.back();
}

void SimWorld::step(double dt) {
    for (auto& v : vehicles_) v->step(dt, out_);
}

void SimWorld::feed(const std::uint8_t* data, std::size_t n) {
    parser_.feed(data, n, [this](const FrameView& view) {
        Frame frame;
        view.copy_to(frame);
        for (auto& v : vehicles_) v->handle(frame, out_);
    });
}

void SimWorld::drain(std::vector<std::uint8_t>& out) {
    out.clear();
    out.swap(out_);
}

}  // namespace sim
}  // namespace te
