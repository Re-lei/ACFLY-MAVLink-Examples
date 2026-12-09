#include "acfly_flight.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

// ==================== ControlAcflyCpp ====================

ControlAcflyCpp::ControlAcflyCpp(AcflyMavlinkController& mav, bool compensate_acfly_yaw_in)
    : mav_(mav), compensate_acfly_yaw_(compensate_acfly_yaw_in) {}

void ControlAcflyCpp::hold_zero_vel_offboard() {
    mav_.send_local_velocity_ned_lock_yaw(0.0, 0.0, 0.0);
}

void ControlAcflyCpp::lock_frame_yaw_ref(double yaw_rad) {
    if (std::isfinite(yaw_rad)) {
        frame_yaw_ref_ = wrap_pi(yaw_rad);
    }
}

void ControlAcflyCpp::reset_frame_yaw_ref() {
    frame_yaw_ref_.reset();
}

std::optional<double> ControlAcflyCpp::effective_frame_yaw_rad() const {
    if (frame_yaw_ref_.has_value() && std::isfinite(*frame_yaw_ref_)) {
        return frame_yaw_ref_;
    }
    if (mav_.yaw_rad.has_value() && std::isfinite(*mav_.yaw_rad)) {
        return mav_.yaw_rad;
    }
    return std::nullopt;
}

std::pair<double, double> ControlAcflyCpp::ned_to_cmd_xy(double x_ned, double y_ned) const {
    if (!compensate_acfly_yaw_) {
        return {x_ned, y_ned};
    }
    const auto ref = effective_frame_yaw_rad();
    if (!ref.has_value()) {
        return {x_ned, y_ned};
    }
    // 乘以逆旋转矩阵 R(-yaw_ref)，抵消飞控内部对 LOCAL_NED 指令施加的 R(+yaw_ref)
    const double c = std::cos(*ref);
    const double s = std::sin(*ref);
    return {c * x_ned + s * y_ned, -s * x_ned + c * y_ned};
}

void ControlAcflyCpp::send_position_ned(double x_ned, double y_ned, double z_ned) {
    const auto [cmd_x, cmd_y] = ned_to_cmd_xy(x_ned, y_ned);
    mav_.send_local_position_ned(cmd_x, cmd_y, z_ned);
}

void ControlAcflyCpp::send_position_ned_yawrate(
    double x_ned,
    double y_ned,
    double z_ned,
    double yaw_rate_radps) {
    const auto [cmd_x, cmd_y] = ned_to_cmd_xy(x_ned, y_ned);
    mav_.send_local_position_ned_yawrate(cmd_x, cmd_y, z_ned, yaw_rate_radps);
}

// ==================== SmoothLineTrajectory ====================

SmoothLineTrajectory::SmoothLineTrajectory(
    double speed_mps_in,
    double accel_mps2_in,
    double decel_mps2_in,
    double leash_m_in)
    : speed_mps(std::max(0.05, speed_mps_in)),
      accel_mps2(std::max(0.10, accel_mps2_in)),
      decel_mps2(std::max(0.10, decel_mps2_in)),
      leash_m(std::max(0.15, leash_m_in)) {}

void SmoothLineTrajectory::reset() {
    active = false;
    done = false;
    s = 0.0;
    sdot = 0.0;
    last_time = 0.0;
}

void SmoothLineTrajectory::start(
    double cur_x,
    double cur_y,
    double cur_z,
    double tx,
    double ty,
    double tz,
    double now) {
    start_x = cur_x;
    start_y = cur_y;
    start_z = cur_z;
    tgt_x = tx;
    tgt_y = ty;
    tgt_z = tz;
    const double dx = tx - cur_x;
    const double dy = ty - cur_y;
    const double dz = tz - cur_z;
    seg_len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (seg_len > 1e-6) {
        ux = dx / seg_len;
        uy = dy / seg_len;
        uz = dz / seg_len;
        done = false;
    } else {
        ux = uy = uz = 0.0;
        done = true;
    }
    s = 0.0;
    sdot = 0.0;
    ref_x = cur_x;
    ref_y = cur_y;
    ref_z = cur_z;
    last_time = now;
    active = true;
}

bool SmoothLineTrajectory::step(
    double cur_x,
    double cur_y,
    double cur_z,
    double now,
    double& out_x,
    double& out_y,
    double& out_z) {
    if (!active || done) {
        ref_x = tgt_x;
        ref_y = tgt_y;
        ref_z = tgt_z;
        out_x = ref_x;
        out_y = ref_y;
        out_z = ref_z;
        return true;
    }

    const double dt = std::clamp(now - last_time, 0.0, 0.1);
    last_time = now;
    if (dt <= 1e-6) {
        out_x = ref_x;
        out_y = ref_y;
        out_z = ref_z;
        return false;
    }

    const double remaining = seg_len - s;
    if (remaining <= 1e-3) {
        s = seg_len;
        sdot = 0.0;
        done = true;
        ref_x = tgt_x;
        ref_y = tgt_y;
        ref_z = tgt_z;
        out_x = ref_x;
        out_y = ref_y;
        out_z = ref_z;
        return true;
    }

    // 离散时间刹车速度上限
    const double adt = decel_mps2 * dt;
    const double v_brake = -adt + std::sqrt(adt * adt + 2.0 * decel_mps2 * remaining);
    double v_des = std::min(speed_mps, v_brake);

    // Leash 滞后保护：机身落后参考点超过 leash_m 时暂缓推进参考点
    const double lag_x = ref_x - cur_x;
    const double lag_y = ref_y - cur_y;
    const double lag_z = ref_z - cur_z;
    const double lag_dist = std::sqrt(lag_x * lag_x + lag_y * lag_y + lag_z * lag_z);
    if (lag_dist > leash_m) {
        v_des = 0.0;
    }

    const double dv_max = accel_mps2 * dt;
    const double dv = std::clamp(v_des - sdot, -dv_max, dv_max);
    sdot = std::max(0.0, sdot + dv);

    const double ds = sdot * dt;
    if (ds >= remaining) {
        s = seg_len;
        sdot = 0.0;
        done = true;
        ref_x = tgt_x;
        ref_y = tgt_y;
        ref_z = tgt_z;
    } else {
        s += ds;
        ref_x = start_x + ux * s;
        ref_y = start_y + uy * s;
        ref_z = start_z + uz * s;
    }

    out_x = ref_x;
    out_y = ref_y;
    out_z = ref_z;
    return done;
}

// ==================== FunctionAcflyCpp ====================

FunctionAcflyCpp::FunctionAcflyCpp(
    AcflyMavlinkController& mav,
    ControlAcflyCpp& control,
    double climb_speed_mps_in,
    bool use_nav_takeoff_in,
    double pos_tol_m_in,
    double alt_tol_m_in,
    double arrive_vel_mps_in,
    double settle_s_in)
    : mav_(mav),
      control_(control),
      climb_speed_mps_(climb_speed_mps_in),
      use_nav_takeoff_(use_nav_takeoff_in),
      pos_tol_m_(pos_tol_m_in),
      alt_tol_m_(alt_tol_m_in),
      arrive_vel_mps_(arrive_vel_mps_in),
      settle_s_(settle_s_in) {}

void FunctionAcflyCpp::reset_waypoint_state() {
    traj_.reset();
    settled_since_.reset();
}

void FunctionAcflyCpp::reset_rotate_state() {
    rotate_started_ = false;
    settled_since_.reset();
}

void FunctionAcflyCpp::reset_mission_state() {
    takeoff_started_ = false;
    takeoff_nav_sent_ = false;
    takeoff_liftoff_ = false;
    home_valid = false;
    mav_.home_locked = false;
    settled_since_.reset();
    rel_frame_valid = false;
    traj_.reset();
    rotate_started_ = false;
    land_confirmed_ = false;
    land_pos_latched_ = false;
    land_request_time_ = 0.0;
    land_start_sec_ = 0.0;
    landing_error.reset();
}

void FunctionAcflyCpp::compute_rel_target_ned(
    double forward,
    double left,
    double up,
    double& out_x,
    double& out_y,
    double& out_z_ned) const {
    const double cos_y = std::cos(rel_frame_yaw_rad);
    const double sin_y = std::sin(rel_frame_yaw_rad);
    out_x = rel_frame_x + forward * cos_y + left * sin_y;
    out_y = rel_frame_y + forward * sin_y - left * cos_y;
    out_z_ned = rel_frame_z_ned - up;
}

void FunctionAcflyCpp::send_hold_position_ned(double x_ned, double y_ned, double z_ned) {
    control_.send_position_ned(x_ned, y_ned, z_ned);
    last_tgt_x = x_ned;
    last_tgt_y = y_ned;
    last_tgt_z_ned = z_ned;
    last_tgt_yaw_rad.reset();
}

bool FunctionAcflyCpp::handle_rotate_yaw(
    double hold_x_ned,
    double hold_y_ned,
    double hold_z_ned,
    double cur_x,
    double cur_y,
    double cur_z_ned,
    double vx,
    double vy,
    double vz_up,
    double cur_yaw_rad,
    double target_yaw_rad,
    double yaw_tol_deg,
    double now,
    const std::string& label,
    double max_yaw_rate_radps) {
    using acfly::degrees;
    using acfly::format_str;
    using acfly::radians;
    (void)label;

    constexpr double kPi = 3.14159265358979323846;
    const double max_rate = std::max(0.10, std::fabs(max_yaw_rate_radps));
    const double tol_deg = std::max(1.0, std::fabs(yaw_tol_deg));

    if (!rotate_started_) {
        rotate_target_yaw_rad_ = wrap_pi(target_yaw_rad);
        rotate_delta_deg_ = degrees(wrap_pi(rotate_target_yaw_rad_ - cur_yaw_rad));
        settled_since_.reset();
        rotate_started_ = true;
    }

    double yaw_err = wrap_pi(rotate_target_yaw_rad_ - cur_yaw_rad);
    // 接近 ±180° 转向起始点时按指令符号固定旋转方向，避免在 ±π 边界反复摇摆
    if (std::fabs(rotate_delta_deg_) >= 175.0 && std::fabs(yaw_err) > kPi * 0.95) {
        yaw_err = std::copysign(std::fabs(yaw_err), rotate_delta_deg_);
    }

    // 0x05F8 闭环角速度控制
    const double deadband_rad = radians(std::min(2.5, tol_deg * 0.5));
    double cmd_yaw_rate = 0.0;
    if (std::fabs(yaw_err) <= deadband_rad) {
        cmd_yaw_rate = 0.0;
    } else {
        double raw_rate = 1.2 * yaw_err;
        const double min_creep = std::min(0.12, max_rate);
        if (std::fabs(raw_rate) < min_creep) {
            raw_rate = std::copysign(min_creep, yaw_err);
        }
        cmd_yaw_rate = std::clamp(raw_rate, -max_rate, max_rate);
    }
    control_.send_position_ned_yawrate(hold_x_ned, hold_y_ned, hold_z_ned, cmd_yaw_rate);

    last_tgt_x = hold_x_ned;
    last_tgt_y = hold_y_ned;
    last_tgt_z_ned = hold_z_ned;
    last_tgt_yaw_rad = rotate_target_yaw_rad_;

    const double dist_xy = std::hypot(cur_x - hold_x_ned, cur_y - hold_y_ned);
    const double err_z = std::fabs(cur_z_ned - hold_z_ned);
    const double speed_3d = std::sqrt(vx * vx + vy * vy + vz_up * vz_up);
    const double tol_rad = radians(tol_deg);

    // 4 项严格收敛 + 迟滞判定
    const bool in_pos =
        (std::fabs(yaw_err) <= tol_rad) &&
        (dist_xy <= pos_tol_m_ + 0.05) &&
        (err_z <= alt_tol_m_ + 0.05) &&
        (speed_3d <= std::max(0.25, arrive_vel_mps_));
    const bool out_pos =
        (std::fabs(yaw_err) > tol_rad + radians(4.0)) ||
        (dist_xy > pos_tol_m_ + 0.15) ||
        (err_z > alt_tol_m_ + 0.15) ||
        (speed_3d > std::max(0.45, 2.0 * arrive_vel_mps_));

    if (settled_since_.has_value()) {
        if (out_pos) {
            settled_since_.reset();
        } else if (now - *settled_since_ >= settle_s_) {
            settled_since_.reset();
            rotate_started_ = false;
            // 切回 0x0DF8 立即锁定新航向，停止下发 yaw_rate
            control_.send_position_ned(hold_x_ned, hold_y_ned, hold_z_ned);
            last_tgt_yaw_rad.reset();
            acfly::log_ok(
                format_str(
                    "阶段完成: ROTATE | 当前=%+.1f° 误差=%+.1f° 偏移=(XY=%.2fm, Z=%.2fm)",
                    degrees(cur_yaw_rad),
                    degrees(yaw_err),
                    dist_xy,
                    err_z));
            return true;
        }
    } else if (in_pos) {
        settled_since_ = now;
    }
    return false;
}

void FunctionAcflyCpp::hold_for_offboard() {
    control_.hold_zero_vel_offboard();
    last_tgt_x.reset();
    last_tgt_y.reset();
    last_tgt_z_ned.reset();
    last_tgt_yaw_rad.reset();
}

void FunctionAcflyCpp::latch_rel_frame(double x, double y, double z_ned, double yaw_rad) {
    rel_frame_x = x;
    rel_frame_y = y;
    rel_frame_z_ned = z_ned;
    rel_frame_yaw_rad = yaw_rad;
    rel_frame_valid = true;
    traj_.reset();
    settled_since_.reset();
    // 相对系原点锁存后由上层航线规划或起飞日志统一展示，避免重复刷屏
}

bool FunctionAcflyCpp::handle_takeoff_rel(
    double cur_x,
    double cur_y,
    double cur_z_ned,
    double vx,
    double vy,
    double vz_up,
    double height_m,
    double now) {
    using acfly::format_str;

    const double abs_alt = std::fabs(height_m);
    const double clear_alt = std::min(abs_alt, 0.40);

    if (!takeoff_started_) {
        home_x = cur_x;
        home_y = cur_y;
        home_z_ned = cur_z_ned;
        home_valid = true;

        // 同步到基类，确保 CSV 日志 relative_alt_m() 计算基准一致
        mav_.home_x = home_x;
        mav_.home_y = home_y;
        mav_.home_z = home_z_ned;
        mav_.home_yaw = mav_.yaw_rad.value_or(0.0);
        mav_.home_locked = true;

        takeoff_cmd_alt_ = clear_alt;
        takeoff_last_time_ = now;
        takeoff_liftoff_ = false;
        settled_since_.reset();
        takeoff_started_ = true;

        if (use_nav_takeoff_ && !takeoff_nav_sent_) {
            mav_.send_nav_takeoff_command(abs_alt, false);
            takeoff_nav_sent_ = true;
        }
    }

    const double dt = std::clamp(now - takeoff_last_time_, 0.0, 0.1);
    takeoff_last_time_ = now;

    const double rel_alt = home_z_ned - cur_z_ned;
    const double dist_xy = std::hypot(cur_x - home_x, cur_y - home_y);
    const double speed_3d = std::sqrt(vx * vx + vy * vy + vz_up * vz_up);

    // 1. 离地判定（相对高度 >= 0.12m），离地后开始按斜坡速度平滑抬高目标高度
    if (!takeoff_liftoff_ && rel_alt >= 0.12) {
        takeoff_liftoff_ = true;
        takeoff_cmd_alt_ = std::max(clear_alt, std::min(abs_alt, rel_alt));
    }

    // 2. 锁 XY 爬升门控：越过地面效应区（0.40m）后若水平偏离超过容差，暂缓继续抬高目标 Z
    if (takeoff_liftoff_ && takeoff_cmd_alt_ < abs_alt) {
        if (!(rel_alt >= (clear_alt - 0.05) && dist_xy > pos_tol_m_)) {
            takeoff_cmd_alt_ = std::min(abs_alt, takeoff_cmd_alt_ + climb_speed_mps_ * dt);
        }
    }

    const double cmd_z_ned = home_z_ned - takeoff_cmd_alt_;
    control_.send_position_ned(home_x, home_y, cmd_z_ned);
    last_tgt_x = home_x;
    last_tgt_y = home_y;
    last_tgt_z_ned = cmd_z_ned;
    last_tgt_yaw_rad.reset();

    // 3. 双收敛迟滞判据（in_pos 进入计时，放宽阈值 out_pos 才重置计时，防边界抖动）
    const double err_alt = std::fabs(abs_alt - rel_alt);
    const bool cmd_done = takeoff_cmd_alt_ >= (abs_alt - 1e-3);
    const bool in_pos = cmd_done &&
                        err_alt <= alt_tol_m_ &&
                        dist_xy <= pos_tol_m_ &&
                        speed_3d <= std::max(0.25, arrive_vel_mps_);
    const bool out_pos = err_alt > (alt_tol_m_ + 0.12) ||
                         dist_xy > (pos_tol_m_ + 0.12) ||
                         speed_3d > std::max(0.45, 2.0 * arrive_vel_mps_);

    if (settled_since_.has_value()) {
        if (out_pos) {
            settled_since_.reset();
        } else if (now - *settled_since_ >= settle_s_) {
            settled_since_.reset();
            acfly::log_ok(format_str("阶段完成: TAKEOFF | 高度=%.2fm 水平偏移=%.2fm", rel_alt, dist_xy));
            return true;
        }
    } else if (in_pos) {
        settled_since_ = now;
    }
    return false;
}

bool FunctionAcflyCpp::handle_waypoint_3d_rel_frame(
    double cur_x,
    double cur_y,
    double cur_z_ned,
    double vx,
    double vy,
    double vz_up,
    double cur_yaw_rad,
    double forward,
    double left,
    double up,
    double speed_mps,
    double now) {
    using acfly::format_str;

    if (!rel_frame_valid) {
        latch_rel_frame(cur_x, cur_y, cur_z_ned, cur_yaw_rad);
    }

    const double cos_y = std::cos(rel_frame_yaw_rad);
    const double sin_y = std::sin(rel_frame_yaw_rad);
    const double tgt_x = rel_frame_x + forward * cos_y + left * sin_y;
    const double tgt_y = rel_frame_y + forward * sin_y - left * cos_y;
    const double tgt_z = rel_frame_z_ned - up;

    if (!traj_.active) {
        traj_.speed_mps = std::max(0.05, speed_mps);
        traj_.start(cur_x, cur_y, cur_z_ned, tgt_x, tgt_y, tgt_z, now);
        wp_start_x = cur_x;
        wp_start_y = cur_y;
        wp_tgt_x = tgt_x;
        wp_tgt_y = tgt_y;
        wp_tgt_z_ned = tgt_z;
        settled_since_.reset();
    }

    double ref_x = 0.0;
    double ref_y = 0.0;
    double ref_z = 0.0;
    const bool ref_done = traj_.step(cur_x, cur_y, cur_z_ned, now, ref_x, ref_y, ref_z);

    control_.send_position_ned(ref_x, ref_y, ref_z);
    last_tgt_x = ref_x;
    last_tgt_y = ref_y;
    last_tgt_z_ned = ref_z;
    last_tgt_yaw_rad.reset();

    const double err_xy = std::hypot(tgt_x - cur_x, tgt_y - cur_y);
    const double err_z = std::fabs(tgt_z - cur_z_ned);
    const double speed_3d = std::sqrt(vx * vx + vy * vy + vz_up * vz_up);

    const bool in_pos = ref_done &&
                        err_xy <= pos_tol_m_ &&
                        err_z <= alt_tol_m_ &&
                        speed_3d <= arrive_vel_mps_;
    const bool out_pos = err_xy > (pos_tol_m_ + 0.12) ||
                         err_z > (alt_tol_m_ + 0.12) ||
                         speed_3d > (2.0 * arrive_vel_mps_);

    if (settled_since_.has_value()) {
        if (out_pos) {
            settled_since_.reset();
        } else if (now - *settled_since_ >= settle_s_) {
            settled_since_.reset();
            acfly::log_ok(
                format_str("阶段完成: WAYPOINT | 误差=(XY=%.2fm, Z=%.2fm) 速度=%.2fm/s", err_xy, err_z, speed_3d));
            return true;
        }
    } else if (in_pos) {
        settled_since_ = now;
    }
    return false;
}

bool FunctionAcflyCpp::handle_landing_pub(
    bool odom_fresh,
    double cur_x,
    double cur_y,
    double cur_z_ned,
    double now,
    bool send_nav_land) {
    if (landing_error.has_value()) {
        return false;
    }
    if (land_start_sec_ == 0.0) {
        land_start_sec_ = now;
    }

    if (mav_.is_auto_land_mode()) {
        land_confirmed_ = true;
        return !mav_.armed;
    }

    // ACFly 触地自动上锁同一帧会把 custom_mode 切回 0x60000 并置 armed=false
    if (land_confirmed_) {
        if (!mav_.armed) {
            return true;
        }
        if (mav_.is_pilot_takeover_mode(land_start_sec_)) {
            landing_error = "降落期间检测到飞手切回人工模式接管";
            return false;
        }
        if (now - land_request_time_ >= 2.0) {
            mav_.set_auto_land_mode(false);
            if (send_nav_land) {
                mav_.send_nav_land_command(false);
            }
            land_request_time_ = now;
        }
        return false;
    }

    if (!mav_.is_offboard_mode() || !mav_.armed) {
        if (!mav_.armed) {
            return true;
        }
        landing_error = "降落请求前飞控已退出 OFFBOARD（飞手已接管）";
        return false;
    }

    if (!odom_fresh) {
        if (now - land_request_time_ >= 1.0) {
            mav_.set_auto_land_mode(false);
            if (send_nav_land) {
                mav_.send_nav_land_command(false);
            }
            land_request_time_ = now;
            acfly::log_warn("定位断流，直接请求 AUTO.LAND 原地降落");
        }
        return false;
    }

    if (!land_pos_latched_) {
        land_x_ = cur_x;
        land_y_ = cur_y;
        land_z_ned_ = cur_z_ned;
        land_pos_latched_ = true;
        land_request_time_ = 0.0;
    }

    control_.send_position_ned(land_x_, land_y_, land_z_ned_);
    last_tgt_x = land_x_;
    last_tgt_y = land_y_;
    last_tgt_z_ned = land_z_ned_;
    last_tgt_yaw_rad.reset();

    if (now - land_request_time_ >= 2.0) {
        mav_.set_auto_land_mode(false);
        if (send_nav_land) {
            mav_.send_nav_land_command(false);
        }
        land_request_time_ = now;
    }
    return false;
}

// ==================== FlightActionRunner 50Hz 原子动作与安全守卫 ====================

FlightActionRunner::FlightActionRunner(AcflyMavlinkController& mav, const FlightControlConfig& cfg)
    : mav_(mav),
      cfg_(cfg),
      control_dt_(1.0 / std::max(10.0, cfg.control_hz)),
      control_(mav, cfg.compensate_acfly_yaw),
      func_(
          mav,
          control_,
          cfg.climb_speed_mps,
          cfg.use_nav_takeoff,
          cfg.pos_tol_m,
          cfg.alt_tol_m,
          cfg.arrive_vel_mps,
          cfg.settle_s) {}

double FlightActionRunner::begin_tick(double& tick_start) {
    // 若上一动作通过 carry_current_tick() 移交了本拍，则直接复用该拍时间基准，实现零间隙衔接
    if (carry_tick_) {
        carry_tick_ = false;
        tick_start = carry_tick_start_;
        return carry_now_;
    }
    tick_start = acfly::now_sec();
    mav_.poll_telemetry(0.005);
    return acfly::now_sec();
}

void FlightActionRunner::end_tick(double tick_start) {
    // 利用剩余周期时间持续轮询遥测，维持稳定的 50Hz（20ms）控制节拍
    const double sleep_s = control_dt_ - (acfly::now_sec() - tick_start);
    if (sleep_s > 0.001) {
        mav_.poll_telemetry(sleep_s);
    }
}

void FlightActionRunner::carry_current_tick(double tick_start, double now) {
    carry_tick_ = true;
    carry_tick_start_ = tick_start;
    carry_now_ = now;
}

void FlightActionRunner::log_current_row(const std::string& phase_name) {
    mav_.log_row(
        phase_name,
        func_.last_tgt_x,
        func_.last_tgt_y,
        func_.last_tgt_z_ned,
        func_.last_tgt_yaw_rad);
}

void FlightActionRunner::print_periodic_state(
    const char* phase_name,
    double tgt_x,
    double tgt_y,
    double tgt_alt_m,
    std::optional<double> tgt_yaw_rad,
    double now,
    double interval_s) {
    if (now - last_state_log_sec_ < interval_s) {
        return;
    }
    last_state_log_sec_ = now;

    const double rel_alt = func_.home_valid ? (func_.home_z_ned - mav_.pos_z) : (-mav_.pos_z);
    const double err_xy = std::hypot(tgt_x - mav_.pos_x, tgt_y - mav_.pos_y);
    const double speed_3d =
        std::sqrt(mav_.vx_mps * mav_.vx_mps + mav_.vy_mps * mav_.vy_mps + mav_.vz_mps * mav_.vz_mps);
    const double yaw_deg = mav_.yaw_rad.has_value() ? acfly::degrees(*mav_.yaw_rad) : 0.0;

    std::string yaw_str = acfly::format_str("%+.1f°", yaw_deg);
    if (tgt_yaw_rad.has_value()) {
        yaw_str = acfly::format_str("%+.1f°->%+.1f°", yaw_deg, acfly::degrees(wrap_pi(*tgt_yaw_rad)));
    }

    acfly::log_state(
        acfly::format_str(
            "phase=%s | pos=(%+.2f,%+.2f) alt=%.2f/%.2fm | err=%.2fm | vel=%.2fm/s | yaw=%s",
            phase_name,
            mav_.pos_x,
            mav_.pos_y,
            rel_alt,
            tgt_alt_m,
            err_xy,
            speed_3d,
            yaw_str.c_str()));
}

void FlightActionRunner::abort_task(const std::string& reason) {
    acfly::log_error("任务中止: " + reason + "，请人工接管");
}

void FlightActionRunner::trigger_safe_land(const std::string& reason) {
    acfly::log_warn("安全触发: " + reason + "，立即切换 AUTO.LAND");
}

bool FlightActionRunner::validate_telemetry_step(bool in_wait, bool allow_jump_abort) {
    if (!(mav_.has_local_pos && mav_.has_attitude && mav_.yaw_rad.has_value())) {
        return true;
    }
    if (mav_.local_pos_count == last_checked_pos_cnt_) {
        return true;
    }
    last_checked_pos_cnt_ = mav_.local_pos_count;

    const double cur_yaw = *mav_.yaw_rad;
    if (in_wait) {
        prev_x_ = mav_.pos_x;
        prev_y_ = mav_.pos_y;
        prev_z_ = mav_.pos_z;
        prev_yaw_ = cur_yaw;
        odom_ok_ = true;
        return true;
    }

    if (odom_ok_) {
        // 单帧定位跳变检测：相邻位置帧突变 > 0.5m 或偏航突变 > 45° 判定为 VIO 异常跳变
        const double dx = mav_.pos_x - prev_x_;
        const double dy = mav_.pos_y - prev_y_;
        const double dz = mav_.pos_z - prev_z_;
        const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double yaw_delta = wrap_pi(cur_yaw - prev_yaw_);
        constexpr double kPi = 3.14159265358979323846;
        if (dist > 0.5 || std::fabs(yaw_delta) > (kPi / 4.0)) {
            odom_ok_ = false;
            if (allow_jump_abort) {
                abort_task(
                    acfly::format_str(
                        "定位跳变（位移=%.2fm, 偏航跳变=%+.1f°）",
                        dist,
                        acfly::degrees(yaw_delta)));
                return false;
            }
            return true;
        }
    }

    prev_x_ = mav_.pos_x;
    prev_y_ = mav_.pos_y;
    prev_z_ = mav_.pos_z;
    prev_yaw_ = cur_yaw;
    odom_ok_ = true;
    return true;
}

bool FlightActionRunner::odom_fresh(double now) const {
    return odom_ok_ &&
           mav_.has_local_pos &&
           mav_.has_attitude &&
           mav_.yaw_rad.has_value() &&
           (now - mav_.last_local_pos_sec) <= 0.5 &&
           (now - mav_.last_attitude_sec) <= 0.5;
}

bool FlightActionRunner::state_fresh(double now) const {
    return mav_.heartbeat_count > 0 && (now - mav_.last_heartbeat_sec) <= 2.0;
}

bool FlightActionRunner::check_geofence_and_drift(
    const char* phase_tag,
    DriftMode drift_mode,
    double ref_x,
    double ref_y,
    double now) {
    using acfly::format_str;

    if (!func_.home_valid) {
        return false;
    }
    // 1. 室内软电子围栏检查（保留 0.35m 裕量，避免紧贴上限飞行时误触）
    const double rel_alt = func_.home_z_ned - mav_.pos_z;
    const double dist_home = std::hypot(mav_.pos_x - func_.home_x, mav_.pos_y - func_.home_y);
    if (rel_alt > cfg_.max_alt_m + 0.35) {
        trigger_safe_land(format_str("高度 %.2fm 超过室内软围栏上限 %.2fm", rel_alt, cfg_.max_alt_m));
        return true;
    }
    if (dist_home > cfg_.max_radius_m + 0.35) {
        trigger_safe_land(format_str("水平半径 %.2fm 超过室内软围栏上限 %.2fm", dist_home, cfg_.max_radius_m));
        return true;
    }

    // 2. 水平漂移/航段偏线检查（持续超限 0.3s 确认，防止单帧传感器毛刺误触发）
    if (cfg_.max_xy_drift_m > 0.0 && drift_mode != DriftMode::NONE) {
        double err_xy = 0.0;
        if (drift_mode == DriftMode::HOME) {
            err_xy = dist_home;
        } else if (drift_mode == DriftMode::POINT) {
            err_xy = std::hypot(mav_.pos_x - ref_x, mav_.pos_y - ref_y);
        } else if (drift_mode == DriftMode::SEGMENT && func_.traj_active()) {
            err_xy = point_to_segment_dist_xy(
                mav_.pos_x,
                mav_.pos_y,
                func_.wp_start_x,
                func_.wp_start_y,
                func_.wp_tgt_x,
                func_.wp_tgt_y);
        }

        if (err_xy > cfg_.max_xy_drift_m) {
            if (!drift_exceeded_since_.has_value()) {
                drift_exceeded_since_ = now;
                acfly::log_warn(
                    format_str(
                        "安全预警: %s 水平偏离 %.2fm > %.2fm，确认 0.3s",
                        phase_tag,
                        err_xy,
                        cfg_.max_xy_drift_m));
            } else if (now - *drift_exceeded_since_ >= 0.3) {
                trigger_safe_land(
                    format_str("%s 水平偏离持续超限 (%.2fm > %.2fm)", phase_tag, err_xy, cfg_.max_xy_drift_m));
                return true;
            }
        } else {
            drift_exceeded_since_.reset();
        }
    }
    return false;
}

ActionStatus FlightActionRunner::check_inflight_guard(
    const char* phase_tag,
    DriftMode drift_mode,
    double ref_x,
    double ref_y,
    double phase_enter_sec,
    double timeout_s,
    const std::string& timeout_msg,
    double tick_start,
    double now) {
    using acfly::format_str;

    if (!validate_telemetry_step(false, true)) {
        return ActionStatus::ABORT;
    }
    if (!state_fresh(now)) {
        abort_task("飞控心跳状态断流超过 2.0s");
        return ActionStatus::ABORT;
    }
    if (!mav_.is_offboard_mode()) {
        abort_task(format_str("飞控已离开 OFFBOARD (mode=0x%X)，飞手已接管", mav_.custom_mode));
        return ActionStatus::ABORT;
    }
    if (!mav_.armed) {
        abort_task("飞行中检测到飞控意外上锁");
        return ActionStatus::ABORT;
    }
    if (!odom_fresh(now)) {
        trigger_safe_land("飞行中定位流中断 (>0.5s)");
        carry_current_tick(tick_start, now);
        return ActionStatus::SAFE_LAND;
    }
    if (check_geofence_and_drift(phase_tag, drift_mode, ref_x, ref_y, now)) {
        carry_current_tick(tick_start, now);
        return ActionStatus::SAFE_LAND;
    }
    if (timeout_s > 0.0 && (now - phase_enter_sec) > timeout_s) {
        trigger_safe_land(timeout_msg);
        carry_current_tick(tick_start, now);
        return ActionStatus::SAFE_LAND;
    }
    return ActionStatus::OK;
}

void FlightActionRunner::run_ground_press_loop(double first_tick_start) {
    // 待命期间意外解锁时持续下发地面下方 0.25m 位置目标，压住飞机直至安全上锁或飞手切出 OFFBOARD
    end_tick(first_tick_start);
    while (ground_press_ && mav_.armed) {
        double tick_start = 0.0;
        const double now = begin_tick(tick_start);
        validate_telemetry_step(false, false);
        if (state_fresh(now) && mav_.armed && mav_.is_offboard_mode() && odom_fresh(now)) {
            control_.send_position_ned(mav_.pos_x, mav_.pos_y, ground_press_z_ned_);
        }
        end_tick(tick_start);
    }
}

ActionStatus FlightActionRunner::wait_offboard_and_arm(const std::string& start_banner) {
    using acfly::format_str;

    bool in_wait = true;
    ground_press_ = false;
    carry_tick_ = false;
    drift_exceeded_since_.reset();
    last_state_log_sec_ = 0.0;

    acfly::log_stage("进入阶段: WAIT | 等待遥控器切入 OFFBOARD");

    while (true) {
        double tick_start = 0.0;
        const double now = begin_tick(tick_start);

        if (!validate_telemetry_step(in_wait, !in_wait)) {
            return ActionStatus::ABORT;
        }

        // 1. 心跳断流检查
        if (!state_fresh(now)) {
            if (!in_wait) {
                acfly::log_warn("解锁中断: 飞控心跳断流，返回 WAIT");
                in_wait = true;
            }
            end_tick(tick_start);
            continue;
        }

        const bool fresh = odom_fresh(now);

        // 2. 解锁阶段 (ARMING)
        if (!in_wait) {
            if (!fresh || !mav_.is_offboard_mode()) {
                if (now - last_wait_log_ >= 2.0) {
                    const std::string reason =
                        !fresh ? "定位不可用" : format_str("离开 OFFBOARD(0x%X)", mav_.custom_mode);
                    acfly::log_warn("解锁中断: " + reason + "，返回 WAIT");
                    last_wait_log_ = now;
                }
                in_wait = true;
                end_tick(tick_start);
                continue;
            }
            if (mav_.armed) {
                acfly::log_ok("阶段完成: ARM | 飞控已解锁");
                // 同拍无缝交接给 takeoff()，避免额外空等一个周期
                carry_current_tick(tick_start, now);
                return ActionStatus::OK;
            }
            func_.hold_for_offboard();
            if (now - last_arm_req_sec_ >= 5.0) {
                mav_.send_arm_command(true, false, false);
                last_arm_req_sec_ = now;
            }
            if (now - last_wait_log_ >= 2.0) {
                const double yaw_deg = mav_.yaw_rad.has_value() ? acfly::degrees(*mav_.yaw_rad) : 0.0;
                acfly::log_state(
                    format_str(
                        "phase=ARM | mode=0x%X armed=0 | pos=(%+.2f,%+.2f) alt=%.2fm | yaw=%+.1f°",
                        mav_.custom_mode,
                        mav_.pos_x,
                        mav_.pos_y,
                        -mav_.pos_z,
                        yaw_deg));
                last_wait_log_ = now;
            }
            end_tick(tick_start);
            continue;
        }

        // 3. 地面待命阶段 (WAIT)：检测意外解锁下压保护 + 预发送零速 setpoint
        if (mav_.armed) {
            if (fresh) {
                ground_press_z_ned_ = mav_.pos_z + 0.25;
                ground_press_ = true;
                control_.send_position_ned(mav_.pos_x, mav_.pos_y, ground_press_z_ned_);
            }
            abort_task("待命期间检测到意外解锁");
            if (ground_press_ && mav_.armed) {
                run_ground_press_loop(tick_start);
            }
            return ActionStatus::ABORT;
        }

        func_.hold_for_offboard();
        if (!mav_.is_offboard_mode() || !fresh) {
            if (now - last_wait_log_ >= 2.0) {
                const double yaw_deg = mav_.yaw_rad.has_value() ? acfly::degrees(*mav_.yaw_rad) : 0.0;
                acfly::log_state(
                    format_str(
                        "phase=WAIT | mode=0x%X armed=0 odom=%s | pos=(%+.2f,%+.2f) alt=%.2fm | yaw=%+.1f°",
                        mav_.custom_mode,
                        fresh ? "OK" : "WAIT",
                        mav_.pos_x,
                        mav_.pos_y,
                        -mav_.pos_z,
                        yaw_deg));
                last_wait_log_ = now;
            }
            end_tick(tick_start);
            continue;
        }

        // 满足 OFFBOARD 且定位有效：锁存固定参考系零点，进入 ARMING
        takeoff_yaw_rad_ = mav_.yaw_rad.value_or(0.0);
        control_.lock_frame_yaw_ref(takeoff_yaw_rad_);
        func_.reset_mission_state();
        last_arm_req_sec_ = 0.0;
        last_wait_log_ = now;
        in_wait = false;
        acfly::log_stage(
            format_str(
                "进入阶段: ARM | 已切入 OFFBOARD (参考航向=%+.1f°)，请求解锁",
                acfly::degrees(takeoff_yaw_rad_)));
        if (!start_banner.empty()) {
            acfly::log_info(start_banner);
        }
        end_tick(tick_start);
    }
}

ActionStatus FlightActionRunner::takeoff(
    double target_alt_m,
    double timeout_s,
    bool latch_rel_frame_after) {
    using acfly::format_str;

    const double abs_alt = std::fabs(target_alt_m);
    const std::string timeout_msg = format_str("起飞超时 (%.0fs 未双收敛)", timeout_s);
    drift_exceeded_since_.reset();
    last_state_log_sec_ = 0.0;

    acfly::log_stage(
        format_str(
            "进入阶段: TAKEOFF | 目标高度=%.2fm，爬升速度=%.2fm/s",
            abs_alt,
            cfg_.climb_speed_mps));

    bool first_tick = true;
    double phase_enter_sec = 0.0;

    while (true) {
        double tick_start = 0.0;
        const double now = begin_tick(tick_start);
        if (first_tick) {
            phase_enter_sec = now;
            first_tick = false;
        }

        const ActionStatus guard = check_inflight_guard(
            "TAKEOFF", DriftMode::HOME, 0.0, 0.0, phase_enter_sec, timeout_s, timeout_msg, tick_start, now);
        if (guard != ActionStatus::OK) {
            return guard;
        }

        const bool done = func_.handle_takeoff_rel(
            mav_.pos_x,
            mav_.pos_y,
            mav_.pos_z,
            mav_.vx_mps,
            mav_.vy_mps,
            mav_.vz_mps,
            abs_alt,
            now);

        if (!done) {
            print_periodic_state("TAKEOFF", func_.home_x, func_.home_y, abs_alt, std::nullopt, now);
        } else if (latch_rel_frame_after) {
            // 以 Home 正上方目标高度作为相对系原点，避免把微小起飞偏差带入航线
            func_.latch_rel_frame(
                func_.home_x,
                func_.home_y,
                func_.home_z_ned - abs_alt,
                takeoff_yaw_rad_);
        }

        log_current_row("TAKEOFF");
        end_tick(tick_start);

        if (done) {
            return ActionStatus::OK;
        }
    }
}

ActionStatus FlightActionRunner::hover_at_ned(
    double x_ned,
    double y_ned,
    double z_ned,
    double duration_s,
    const std::string& label,
    const std::string& csv_phase,
    bool log_vertical_speed) {
    using acfly::format_str;

    (void)log_vertical_speed;
    const double hold_dur = std::max(0.0, duration_s);
    if (hold_dur <= 1e-3) {
        return ActionStatus::OK;
    }

    const double tgt_alt = func_.home_valid ? (func_.home_z_ned - z_ned) : (-z_ned);
    acfly::log_stage(format_str("进入阶段: HOVER | %s %.1fs", label.c_str(), hold_dur));

    drift_exceeded_since_.reset();
    last_state_log_sec_ = 0.0;
    bool first_tick = true;
    double phase_enter_sec = 0.0;

    while (true) {
        double tick_start = 0.0;
        const double now = begin_tick(tick_start);
        if (first_tick) {
            phase_enter_sec = now;
            first_tick = false;
        }

        const ActionStatus guard = check_inflight_guard(
            csv_phase.c_str(), DriftMode::POINT, x_ned, y_ned, phase_enter_sec, 0.0, "", tick_start, now);
        if (guard != ActionStatus::OK) {
            return guard;
        }

        func_.send_hold_position_ned(x_ned, y_ned, z_ned);
        const double elapsed = now - phase_enter_sec;

        print_periodic_state("HOVER", x_ned, y_ned, tgt_alt, std::nullopt, now);

        log_current_row(csv_phase);
        end_tick(tick_start);

        if (elapsed >= hold_dur) {
            acfly::log_ok(format_str("阶段完成: HOVER | %s", label.c_str()));
            return ActionStatus::OK;
        }
    }
}

ActionStatus FlightActionRunner::hover_home(
    double alt_m,
    double duration_s,
    const std::string& label,
    const std::string& csv_phase) {
    const double target_z_ned = func_.home_z_ned - std::fabs(alt_m);
    const bool log_vz = (csv_phase == "HOVER");
    return hover_at_ned(func_.home_x, func_.home_y, target_z_ned, duration_s, label, csv_phase, log_vz);
}

ActionStatus FlightActionRunner::hover_rel(
    double forward_m,
    double left_m,
    double up_m,
    double duration_s,
    const std::string& label,
    const std::string& csv_phase) {
    double wx = 0.0;
    double wy = 0.0;
    double wz = 0.0;
    func_.compute_rel_target_ned(forward_m, left_m, up_m, wx, wy, wz);
    return hover_at_ned(wx, wy, wz, duration_s, label, csv_phase, false);
}

ActionStatus FlightActionRunner::rotate_at_ned(
    double hold_x_ned,
    double hold_y_ned,
    double hold_z_ned,
    double target_yaw_rad,
    double yaw_tol_deg,
    double max_yaw_rate_radps,
    double max_yaw_overshoot_deg,
    double timeout_s,
    const std::string& label) {
    using acfly::degrees;
    using acfly::format_str;

    const double wrapped_target = wrap_pi(target_yaw_rad);
    const double cur_yaw_init = mav_.yaw_rad.value_or(takeoff_yaw_rad_);
    const double delta_yaw = angle_diff(wrapped_target, cur_yaw_init);
    const double rotate_dir_sign = (delta_yaw >= 0.0) ? 1.0 : -1.0;

    func_.reset_rotate_state();
    drift_exceeded_since_.reset();
    last_state_log_sec_ = 0.0;
    std::optional<double> yaw_overshoot_since;

    const double tgt_alt = func_.home_valid ? (func_.home_z_ned - hold_z_ned) : (-hold_z_ned);
    acfly::log_stage(
        format_str(
            "进入阶段: ROTATE | %s -> 目标航向=%+.1f° (0x05F8 闭环角速度, 限速=%.2frad/s≈%.1f°/s)",
            label.c_str(),
            degrees(wrapped_target),
            max_yaw_rate_radps,
            degrees(max_yaw_rate_radps)));

    const std::string timeout_msg = format_str("%s 原地转向超时 (%.0fs 未收敛到目标航向)", label.c_str(), timeout_s);
    bool first_tick = true;
    double phase_enter_sec = 0.0;

    while (true) {
        double tick_start = 0.0;
        const double now = begin_tick(tick_start);
        if (first_tick) {
            phase_enter_sec = now;
            first_tick = false;
        }

        const ActionStatus guard = check_inflight_guard(
            "ROTATE", DriftMode::POINT, hold_x_ned, hold_y_ned, phase_enter_sec, timeout_s, timeout_msg, tick_start, now);
        if (guard != ActionStatus::OK) {
            return guard;
        }

        const double cur_yaw = mav_.yaw_rad.value_or(takeoff_yaw_rad_);

        // 可选转向过超保护（默认 0 关闭；显式传入 >0 时开启 0.3s 防抖保护）
        if (max_yaw_overshoot_deg > 0.0) {
            const double overshoot_deg = rotate_dir_sign * degrees(angle_diff(cur_yaw, wrapped_target));
            if (overshoot_deg > max_yaw_overshoot_deg) {
                if (!yaw_overshoot_since.has_value()) {
                    yaw_overshoot_since = now;
                    acfly::log_warn(
                        format_str(
                            "安全预警: ROTATE 偏航过超 %.1f° > %.1f° (当前=%+.1f° 目标=%+.1f°)，确认 0.3s",
                            overshoot_deg,
                            max_yaw_overshoot_deg,
                            degrees(cur_yaw),
                            degrees(wrapped_target)));
                } else if (now - *yaw_overshoot_since >= 0.3) {
                    trigger_safe_land(
                        format_str(
                            "%s 偏航过超 %.1f° (当前=%+.1f° 目标=%+.1f°)",
                            label.c_str(),
                            overshoot_deg,
                            degrees(cur_yaw),
                            degrees(wrapped_target)));
                    log_current_row("LAND");
                    end_tick(tick_start);
                    return ActionStatus::SAFE_LAND;
                }
            } else {
                yaw_overshoot_since.reset();
            }
        }

        const bool done = func_.handle_rotate_yaw(
            hold_x_ned,
            hold_y_ned,
            hold_z_ned,
            mav_.pos_x,
            mav_.pos_y,
            mav_.pos_z,
            mav_.vx_mps,
            mav_.vy_mps,
            mav_.vz_mps,
            cur_yaw,
            wrapped_target,
            yaw_tol_deg,
            now,
            label,
            max_yaw_rate_radps);

        if (!done) {
            print_periodic_state("ROTATE", hold_x_ned, hold_y_ned, tgt_alt, wrapped_target, now);
        } else {
            func_.reset_waypoint_state();
        }

        log_current_row("ROTATE");
        end_tick(tick_start);

        if (done) {
            return ActionStatus::OK;
        }
    }
}

ActionStatus FlightActionRunner::rotate_at_rel(
    double forward_m,
    double left_m,
    double up_m,
    double yaw_offset_deg,
    double yaw_tol_deg,
    double max_yaw_rate_radps,
    double max_yaw_overshoot_deg,
    double timeout_s,
    const std::string& label) {
    double cx = 0.0;
    double cy = 0.0;
    double cz = 0.0;
    func_.compute_rel_target_ned(forward_m, left_m, up_m, cx, cy, cz);
    const double target_yaw = wrap_pi(takeoff_yaw_rad_ + acfly::radians(yaw_offset_deg));
    return rotate_at_ned(
        cx,
        cy,
        cz,
        target_yaw,
        yaw_tol_deg,
        max_yaw_rate_radps,
        max_yaw_overshoot_deg,
        timeout_s,
        label);
}

ActionStatus FlightActionRunner::fly_to_rel(
    double forward_m,
    double left_m,
    double up_m,
    double speed_mps,
    double timeout_s,
    const std::string& label,
    const std::string& start_msg,
    const std::string& timeout_reason) {
    using acfly::format_str;

    func_.reset_waypoint_state();
    drift_exceeded_since_.reset();
    last_state_log_sec_ = 0.0;

    double tgt_x = 0.0;
    double tgt_y = 0.0;
    double tgt_z = 0.0;
    if (func_.rel_frame_valid) {
        func_.compute_rel_target_ned(forward_m, left_m, up_m, tgt_x, tgt_y, tgt_z);
    }
    const double tgt_alt = func_.home_valid ? (func_.home_z_ned - tgt_z) : (-tgt_z);

    if (!start_msg.empty()) {
        acfly::log_stage("进入阶段: WAYPOINT | " + start_msg);
    } else {
        acfly::log_stage(
            format_str(
                "进入阶段: WAYPOINT | %s -> (%+.2f,%+.2f) 高度=%.2fm 限速=%.2fm/s",
                label.c_str(),
                tgt_x,
                tgt_y,
                tgt_alt,
                speed_mps));
    }

    const std::string timeout_msg =
        timeout_reason.empty()
            ? format_str("%s 航段超时 (%.0fs 未收敛到达)", label.c_str(), timeout_s)
            : timeout_reason;

    bool first_tick = true;
    double phase_enter_sec = 0.0;

    while (true) {
        double tick_start = 0.0;
        const double now = begin_tick(tick_start);
        if (first_tick) {
            phase_enter_sec = now;
            first_tick = false;
        }

        const ActionStatus guard = check_inflight_guard(
            "WAYPOINT", DriftMode::SEGMENT, 0.0, 0.0, phase_enter_sec, timeout_s, timeout_msg, tick_start, now);
        if (guard != ActionStatus::OK) {
            return guard;
        }

        const bool done = func_.handle_waypoint_3d_rel_frame(
            mav_.pos_x,
            mav_.pos_y,
            mav_.pos_z,
            mav_.vx_mps,
            mav_.vy_mps,
            mav_.vz_mps,
            mav_.yaw_rad.value_or(takeoff_yaw_rad_),
            forward_m,
            left_m,
            up_m,
            speed_mps,
            now);

        if (!done) {
            const double cur_tgt_alt = func_.home_valid ? (func_.home_z_ned - func_.wp_tgt_z_ned) : (-func_.wp_tgt_z_ned);
            print_periodic_state("WAYPOINT", func_.wp_tgt_x, func_.wp_tgt_y, cur_tgt_alt, std::nullopt, now);
        }

        log_current_row("WAYPOINT");
        end_tick(tick_start);

        if (done) {
            return ActionStatus::OK;
        }
    }
}

int FlightActionRunner::land(const std::string& enter_msg, const std::string& done_msg) {
    const std::string stage_desc = enter_msg.empty() ? "请求 AUTO.LAND 原地降落" : enter_msg;
    acfly::log_stage("进入阶段: LAND | " + stage_desc);
    drift_exceeded_since_.reset();
    last_state_log_sec_ = 0.0;
    const double land_ref_x = mav_.pos_x;
    const double land_ref_y = mav_.pos_y;

    while (true) {
        double tick_start = 0.0;
        const double now = begin_tick(tick_start);

        validate_telemetry_step(false, false);
        if (!state_fresh(now)) {
            abort_task("飞控心跳状态断流超过 2.0s");
            return 1;
        }

        const bool fresh = odom_fresh(now);
        const bool landed = func_.handle_landing_pub(
            fresh,
            mav_.pos_x,
            mav_.pos_y,
            mav_.pos_z,
            now,
            cfg_.send_nav_land);

        if (landed) {
            acfly::log_ok("阶段完成: LAND | " + done_msg);
            log_current_row("LAND");
            end_tick(tick_start);
            return 0;
        }
        if (func_.landing_error.has_value()) {
            abort_task(*func_.landing_error);
            log_current_row("LAND");
            end_tick(tick_start);
            return 1;
        }

        print_periodic_state("LAND", land_ref_x, land_ref_y, 0.0, std::nullopt, now);
        log_current_row("LAND");
        end_tick(tick_start);
    }
}

int FlightActionRunner::finish_on_status(ActionStatus status) {
    if (status == ActionStatus::SAFE_LAND) {
        return land("安全保护触发，切换 AUTO.LAND 原地降落", "已触地并自动上锁，安全降落完成");
    }
    return (status == ActionStatus::OK) ? 0 : 1;
}

void FlightActionRunner::emergency_land_on_interrupt(const std::string& trigger_reason) {
    acfly::clear_interrupt();
    if (mav_.master == nullptr) {
        return;
    }
    acfly::log_warn("中断处理: " + trigger_reason + "，检查飞控状态");
    try {
        mav_.poll_telemetry(0.05);
    } catch (...) {
    }
    if (!mav_.armed) {
        acfly::log_info("飞控已上锁，安全退出");
        return;
    }
    if (!mav_.is_offboard_mode()) {
        acfly::log_info("飞控已不在 OFFBOARD 模式（飞手已接管），安全退出");
        return;
    }
    acfly::log_warn("请求切入 AUTO.LAND 原地降落");
    mav_.set_auto_land_mode(false);
    if (cfg_.send_nav_land) {
        mav_.send_nav_land_command(false);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
}
