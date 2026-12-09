#include "acfly_missions.hpp"

#include <cstdlib>

#include <cmath>
#include <iostream>
#include <stdexcept>

void validate_takeoff_land_params(const TakeoffLandMissionParams& p) {
    using acfly::format_str;

    if (p.alt_m <= 0.2) {
        throw std::invalid_argument(format_str("目标高度过低: %.2f m（必须 > 0.2m）", p.alt_m));
    }
    if (p.alt_m > p.flight.max_alt_m) {
        throw std::invalid_argument(
            format_str("目标高度 %.2f m 超出室内软电子围栏上限 %.2f m！", p.alt_m, p.flight.max_alt_m));
    }
    if (p.hover_sec < 0.0) {
        throw std::invalid_argument(format_str("悬停时间不能为负数: %.2f s", p.hover_sec));
    }
    if (p.flight.climb_speed_mps < 0.1 || p.flight.climb_speed_mps > 1.0) {
        throw std::invalid_argument(
            format_str("爬升速度 --climb-speed (%.2f m/s) 超出室内安全范围 [0.10, 1.00] m/s！", p.flight.climb_speed_mps));
    }
}

void validate_square_mission_params(const SquareMissionParams& p) {
    using acfly::format_str;

    if (p.alt_m <= 0.2) {
        throw std::invalid_argument(format_str("目标高度过低: %.2f m（必须 > 0.2m）", p.alt_m));
    }
    if (p.alt_m > p.flight.max_alt_m) {
        throw std::invalid_argument(
            format_str("目标高度 %.2f m 超出室内软电子围栏上限 %.2f m！", p.alt_m, p.flight.max_alt_m));
    }
    if (p.side_m <= 0.2) {
        throw std::invalid_argument(format_str("正方形边长过小: %.2f m（必须 > 0.2m）", p.side_m));
    }
    const double max_diag = std::sqrt(2.0) * p.side_m;
    // 正方形最远拐点位于起飞点对角线顶点（P2），距离为 sqrt(2) * side_m，起飞前即拦截越界配置
    if (max_diag > p.flight.max_radius_m + 1e-6) {
        throw std::invalid_argument(
            format_str(
                "边长 %.2fm 的正方形最远拐点距起飞点 %.2fm，超出室内软电子围栏半径 %.2fm！请减小 --side 或调大 --max-radius。",
                p.side_m,
                max_diag,
                p.flight.max_radius_m));
    }
    if (p.speed_mps < 0.05 || p.speed_mps > 1.5) {
        throw std::invalid_argument(
            format_str("巡航速度 --speed (%.2f m/s) 超出室内安全范围 [0.05, 1.50] m/s！", p.speed_mps));
    }
    if (p.flight.climb_speed_mps < 0.1 || p.flight.climb_speed_mps > 1.0) {
        throw std::invalid_argument(
            format_str("爬升速度 --climb-speed (%.2f m/s) 超出室内安全范围 [0.10, 1.00] m/s！", p.flight.climb_speed_mps));
    }
    if (p.square_dir != "right" && p.square_dir != "left") {
        throw std::invalid_argument("--square-dir 仅支持 right 或 left: " + p.square_dir);
    }
    if (p.hover_sec < 0.0 || p.corner_hover_sec < 0.0) {
        throw std::invalid_argument("悬停时间 --hover / --corner-hover 不能为负数！");
    }
    if (p.enable_yaw_align && (p.max_yaw_rate_radps < 0.10 || p.max_yaw_rate_radps > 2.0)) {
        throw std::invalid_argument(
            format_str(
                "转向角速度 --yaw-rate (%.2f rad/s) 超出安全范围 [0.10, 2.00] rad/s（单位为弧度/秒，默认 0.45 rad/s ≈ 25.8°/s）！",
                p.max_yaw_rate_radps));
    }
}

SquareMissionParams make_yaw_square_default_params() {
    SquareMissionParams p;
    p.enable_yaw_align = true;
    return p;
}

std::vector<SquareLegSpec> build_square_legs(double side_m, const std::string& square_dir) {
    using acfly::format_str;

    // 相对起飞系四条边终点 (forward, left)：
    //   向右顺时针 (right): P1(+side, 0) -> P2(+side, -side) -> P3(0, -side) -> P0(0, 0)
    //   向左逆时针 (left) : P1(+side, 0) -> P2(+side, +side) -> P3(0, +side) -> P0(0, 0)
    const bool is_left = (square_dir == "left");
    const double side_left = is_left ? side_m : -side_m;
    const double turn_sign = is_left ? -1.0 : 1.0;  // NED: +90° 顺时针右转，-90° 逆时针左转
    const char* leg2_dir = is_left ? "向左" : "向右";
    const char* leg4_dir = is_left ? "向右" : "向左";

    return {
        {format_str("[1/4] 向前 %.2fm (P1)", side_m), side_m, 0.0, 0.0, 0.0, 90.0 * turn_sign},
        {format_str("[2/4] %s %.2fm (P2)", leg2_dir, side_m), side_m, side_left, 0.0, 90.0 * turn_sign, 180.0 * turn_sign},
        {format_str("[3/4] 向后 %.2fm (P3)", side_m), 0.0, side_left, 0.0, 180.0 * turn_sign, 270.0 * turn_sign},
        {format_str("[4/4] %s %.2fm (回原点 P0)", leg4_dir, side_m), 0.0, 0.0, 0.0, 270.0 * turn_sign, 0.0},
    };
}

void print_planned_square(
    const FlightActionRunner& flight,
    const std::vector<SquareLegSpec>& legs,
    double side_m,
    bool enable_yaw_align) {
    using acfly::degrees;
    using acfly::format_str;

    const auto& func = flight.func();
    const double takeoff_yaw = flight.takeoff_yaw_rad();

    acfly::log_info(
        format_str(
            "航线规划 | 边长=%.2fm 基准航向=%+.1f°",
            side_m,
            degrees(takeoff_yaw)));
    for (const auto& leg : legs) {
        double wx = 0.0;
        double wy = 0.0;
        double wz = 0.0;
        func.compute_rel_target_ned(leg.forward_m, leg.left_m, leg.up_m, wx, wy, wz);
        const double tgt_alt = func.home_valid ? (func.home_z_ned - wz) : (-wz);
        if (enable_yaw_align) {
            const double yaw_deg = degrees(wrap_pi(takeoff_yaw + acfly::radians(leg.yaw_offset_deg)));
            acfly::log_info(
                format_str(
                    "  %s -> (%+.2f,%+.2f) 高度=%.2fm 航向=%+.1f°",
                    leg.name.c_str(),
                    wx,
                    wy,
                    tgt_alt,
                    yaw_deg));
        } else {
            acfly::log_info(
                format_str(
                    "  %s -> (%+.2f,%+.2f) 高度=%.2fm",
                    leg.name.c_str(),
                    wx,
                    wy,
                    tgt_alt));
        }
    }
}

int run_telemetry_check(AcflyMavlinkController& ctrl, const TelemetryCheckParams& params) {
    using acfly::degrees;
    using acfly::format_str;
    using acfly::now_sec;

    acfly::log_stage("进入阶段: TELEM | 拆桨遥测诊断 (只读监看，按 Ctrl+C 退出)");
    acfly::log_info("检查项: 1) OFFBOARD 拨杆 2) 前推X增/右移Y增/上抬Z减 3) 顺转Yaw增 4) 静置5s无漂移且>=10Hz");

    const double t0 = now_sec();
    double last_print = t0;
    uint64_t prev_pos_cnt = ctrl.local_pos_count;
    uint64_t prev_att_cnt = ctrl.attitude_count;

    while (params.duration_s <= 0.0 || (now_sec() - t0 < params.duration_s)) {
        ctrl.poll_telemetry(0.1);
        const double now = now_sec();
        const double dt = now - last_print;
        if (dt >= 0.5) {
            const double pos_hz = static_cast<double>(ctrl.local_pos_count - prev_pos_cnt) / dt;
            const double att_hz = static_cast<double>(ctrl.attitude_count - prev_att_cnt) / dt;
            prev_pos_cnt = ctrl.local_pos_count;
            prev_att_cnt = ctrl.attitude_count;
            last_print = now;

            const std::string pos_str = ctrl.has_local_pos
                                            ? format_str("(%+.3f,%+.3f,%+.3f)", ctrl.pos_x, ctrl.pos_y, ctrl.pos_z)
                                            : "无数据";
            const std::string att_str =
                ctrl.has_attitude && ctrl.yaw_rad.has_value()
                    ? format_str(
                          "R%+.1f° P%+.1f° Y%+.1f°",
                          degrees(ctrl.roll_rad),
                          degrees(ctrl.pitch_rad),
                          degrees(*ctrl.yaw_rad))
                    : "无数据";
            const std::string bat_str =
                ctrl.battery_voltage_v.has_value() ? format_str("%.2fV", *ctrl.battery_voltage_v) : "--";

            acfly::log_state(
                format_str(
                    "phase=TELEM | mode=0x%05X offboard=%s armed=%s | ned=%s(%.0fHz) | att=[%s](%.0fHz) | bat=%s",
                    ctrl.custom_mode,
                    ctrl.is_offboard_mode() ? "YES" : "NO",
                    ctrl.armed ? "1" : "0",
                    pos_str.c_str(),
                    pos_hz,
                    att_str.c_str(),
                    att_hz,
                    bat_str.c_str()));
        }
    }
    return 0;
}

int run_takeoff_land_mission(FlightActionRunner& flight, const TakeoffLandMissionParams& params) {
    const double alt_m = std::fabs(params.alt_m);

    // 1. 等待切入 OFFBOARD 并解锁
    if (const ActionStatus st = flight.wait_offboard_and_arm(); st != ActionStatus::OK) {
        return flight.finish_on_status(st);
    }

    // 2. 锁 XY 平滑垂直起飞
    if (const ActionStatus st = flight.takeoff(alt_m, params.takeoff_timeout_s, false); st != ActionStatus::OK) {
        return flight.finish_on_status(st);
    }

    // 3. 高空定点悬停（若 hover_sec > 0）
    if (params.hover_sec > 1e-3) {
        if (const ActionStatus st = flight.hover_home(alt_m, params.hover_sec, "高空悬停", "HOVER");
            st != ActionStatus::OK) {
            return flight.finish_on_status(st);
        }
    }

    // 4. AUTO.LAND 自动降落并等待上锁
    return flight.land("请求 AUTO.LAND 原地降落", "已触地并自动上锁，自动起降任务完成");
}

int run_forward_1m_mission(FlightActionRunner& flight, const ForwardMissionParams& params) {
    using acfly::format_str;

    const double alt_m = std::fabs(params.alt_m);

    // 1. 等待切入 OFFBOARD 并解锁
    if (const ActionStatus st = flight.wait_offboard_and_arm(); st != ActionStatus::OK) {
        return flight.finish_on_status(st);
    }

    // 2. 锁 XY 平滑起飞并锁存相对系原点
    if (const ActionStatus st = flight.takeoff(alt_m, params.takeoff_timeout_s, true); st != ActionStatus::OK) {
        return flight.finish_on_status(st);
    }

    // 3. 沿相对起飞系平滑前飞至目标航点
    double tgt_x = 0.0;
    double tgt_y = 0.0;
    double tgt_z = 0.0;
    flight.func().compute_rel_target_ned(params.forward_m, params.left_m, params.up_m, tgt_x, tgt_y, tgt_z);
    const double tgt_alt = flight.func().home_valid ? (flight.func().home_z_ned - tgt_z) : (-tgt_z);
    const std::string wp_start_msg = format_str(
        "沿机头前飞 %.2fm -> (%+.2f,%+.2f) 高度=%.2fm 限速=%.2fm/s",
        params.forward_m,
        tgt_x,
        tgt_y,
        tgt_alt,
        params.speed_mps);
    const std::string wp_timeout_msg = format_str("航点超时 (%.0fs 未收敛到达)", params.waypoint_timeout_s);
    if (const ActionStatus st = flight.fly_to_rel(
            params.forward_m,
            params.left_m,
            params.up_m,
            params.speed_mps,
            params.waypoint_timeout_s,
            "前飞航点",
            wp_start_msg,
            wp_timeout_msg);
        st != ActionStatus::OK) {
        return flight.finish_on_status(st);
    }

    // 4. AUTO.LAND 自动降落并等待上锁
    return flight.land("请求 AUTO.LAND 原地降落", "已触地并自动上锁，前飞任务完成");
}

int run_square_mission(FlightActionRunner& flight, const SquareMissionParams& params) {
    using acfly::format_str;

    const double alt_m = std::fabs(params.alt_m);
    const auto legs = build_square_legs(params.side_m, params.square_dir);
    const char* turn_dir_text = (params.square_dir == "left") ? "左转" : "右转";

    // 1. 等待切入 OFFBOARD 并解锁
    if (const ActionStatus st = flight.wait_offboard_and_arm(); st != ActionStatus::OK) {
        return flight.finish_on_status(st);
    }

    // 2. 锁 XY 平滑起飞并锁存相对系原点
    if (const ActionStatus st = flight.takeoff(alt_m, params.takeoff_timeout_s, true); st != ActionStatus::OK) {
        return flight.finish_on_status(st);
    }

    // 3. 打印规划航点；若配置了起飞后额外悬停（默认 0.0s）则执行
    print_planned_square(flight, legs, params.side_m, params.enable_yaw_align);
    if (params.hover_sec > 1e-3) {
        if (const ActionStatus st = flight.hover_rel(0.0, 0.0, 0.0, params.hover_sec, "起飞稳机", "HOLD");
            st != ActionStatus::OK) {
            return flight.finish_on_status(st);
        }
    }

    // 4. 依次飞完正方形 4 条边：
    //    TAKEOFF -> WP1(0x0DF8) -> TURN1(0x05F8+0x0DF8锁航向) -> WP2(0x0DF8) -> TURN2 ->
    //               WP3(0x0DF8) -> TURN3 -> WP4(0x0DF8回原点P0) -> [可选 TURN4 回正] -> LAND
    for (size_t i = 0; i < legs.size(); ++i) {
        const auto& leg = legs[i];
        const bool is_last_leg = (i + 1 == legs.size());

        // 全部 4 条直飞边均采用 0x0DF8 飞控原生锁航向
        double wx = 0.0;
        double wy = 0.0;
        double wz = 0.0;
        flight.func().compute_rel_target_ned(leg.forward_m, leg.left_m, leg.up_m, wx, wy, wz);
        const double tgt_alt = flight.func().home_valid ? (flight.func().home_z_ned - wz) : (-wz);
        const std::string leg_start_msg =
            params.enable_yaw_align
                ? format_str(
                      "%s -> (%+.2f,%+.2f) 高度=%.2fm (0x0DF8 沿当前机头直飞)",
                      leg.name.c_str(),
                      wx,
                      wy,
                      tgt_alt)
                : format_str("%s -> (%+.2f,%+.2f) 高度=%.2fm", leg.name.c_str(), wx, wy, tgt_alt);

        if (const ActionStatus st = flight.fly_to_rel(
                leg.forward_m,
                leg.left_m,
                leg.up_m,
                params.speed_mps,
                params.leg_timeout_s,
                leg.name,
                leg_start_msg);
            st != ActionStatus::OK) {
            return flight.finish_on_status(st);
        }

        // 转向模式：到达当前顶点后，立即原地 0x05F8 闭环角速度转向 90°（第 4 边回原点后根据 final_turn 决定是否回正）
        if (params.enable_yaw_align && (!is_last_leg || params.final_turn)) {
            const std::string turn_label =
                is_last_leg
                    ? format_str("[转向4/4] 回原点P0%s90°回正初始航向", turn_dir_text)
                    : format_str("[转向%zu/4] 顶点P%zu原地%s90°", i + 1, i + 1, turn_dir_text);
            if (const ActionStatus st = flight.rotate_at_rel(
                    leg.forward_m,
                    leg.left_m,
                    leg.up_m,
                    leg.turn_after_deg,
                    params.yaw_tol_deg,
                    params.max_yaw_rate_radps,
                    params.max_yaw_overshoot_deg,
                    params.rotate_timeout_s,
                    turn_label);
                st != ActionStatus::OK) {
                return flight.finish_on_status(st);
            }
        }

        // 可选额外稳机悬停（默认 0.0s 跳过；若用户传参 >0 则以 0x0DF8 原生锁航向稳机）
        const double hold_dur = is_last_leg ? params.hover_sec : params.corner_hover_sec;
        if (hold_dur > 1e-3) {
            const std::string hold_label = is_last_leg ? "降落前稳机" : "拐点稳机";
            if (const ActionStatus st = flight.hover_rel(
                    leg.forward_m, leg.left_m, leg.up_m, hold_dur, hold_label, "HOLD");
                st != ActionStatus::OK) {
                return flight.finish_on_status(st);
            }
        }
    }

    // 5. AUTO.LAND 自动降落并等待上锁
    return flight.land("请求 AUTO.LAND 原地降落", "已触地并自动上锁，正方形任务完成");
}

int execute_flight_session(
    const std::string& connect_str,
    int baud,
    const RealFlightConfig& vehicle_cfg,
    const FlightControlConfig& flight_cfg,
    const std::string& log_tag,
    const std::string& banner_line1,
    const std::string& banner_line2,
    const std::function<int(FlightActionRunner&)>& mission_fn) {
    AcflyMavlinkController mav(connect_str, baud, vehicle_cfg);
    FlightActionRunner flight(mav, flight_cfg);
    int exit_code = 0;

    try {
        mav.connect(15.0);
        if (!log_tag.empty()) {
            mav.start_csv_log(log_tag);
        }

        if (!banner_line1.empty()) {
            acfly::log_info(banner_line1);
        }
        if (!banner_line2.empty()) {
            acfly::log_info(banner_line2);
        }

        exit_code = mission_fn(flight);
    } catch (const acfly::KeyboardInterrupt&) {
        // 用户按下 Ctrl+C 或进程收到 SIGTERM：按飞控当前状态决定是否触发受控 AUTO.LAND
        flight.emergency_land_on_interrupt();
    } catch (const std::exception& exc) {
        acfly::log_error(exc.what());
        flight.emergency_land_on_interrupt("捕获运行异常");
        exit_code = 1;
    }

    // 无论任务正常结束、异常退出还是被中断，始终停止心跳线程并关闭通信端口与日志文件
    mav.close();
    return exit_code;
}

// ==================== 公共命令行参数解析与各任务 CLI 入口 ====================

bool match_value_option(
    int& i,
    int argc,
    char* argv[],
    const std::string& opt_name,
    std::string& out_value) {
    const std::string arg = argv[i];
    if (arg == opt_name) {
        if (i + 1 >= argc) {
            throw std::invalid_argument("参数缺少取值: " + opt_name);
        }
        out_value = argv[++i];
        return true;
    }
    const std::string prefix = opt_name + "=";
    if (arg.rfind(prefix, 0) == 0) {
        out_value = arg.substr(prefix.size());
        return true;
    }
    return false;
}

bool parse_common_link_option(
    int& i,
    int argc,
    char* argv[],
    CommonLinkCli& out,
    bool allow_log_options) {
    const std::string arg = argv[i];
    std::string val;

    if (match_value_option(i, argc, argv, "--connect", val)) {
        out.connect = val;
        return true;
    }
    if (match_value_option(i, argc, argv, "--baud", val)) {
        out.baud = std::stoi(val);
        return true;
    }
    if (match_value_option(i, argc, argv, "--offboard-mode", val)) {
        const uint32_t m = static_cast<uint32_t>(std::stoul(val, nullptr, 0));
        if (m <= 255u) {
            out.vehicle_cfg.offboard_main_mode = static_cast<int>(m);
            out.vehicle_cfg.offboard_custom_mode_exact = 0;
        } else {
            out.vehicle_cfg.offboard_custom_mode_exact = m;
        }
        return true;
    }
    if (allow_log_options) {
        if (match_value_option(i, argc, argv, "--log-dir", val)) {
            out.vehicle_cfg.log_dir = val;
            return true;
        }
        if (arg == "--no-log") {
            out.vehicle_cfg.enable_log = false;
            return true;
        }
    }
    return false;
}

bool parse_common_flight_option(
    int& i,
    int argc,
    char* argv[],
    CommonLinkCli& link,
    FlightControlConfig& flight) {
    const std::string arg = argv[i];
    std::string val;

    if (parse_common_link_option(i, argc, argv, link, true)) {
        return true;
    }
    if (match_value_option(i, argc, argv, "--climb-speed", val)) {
        flight.climb_speed_mps = std::stod(val);
        return true;
    }
    if (match_value_option(i, argc, argv, "--pos-tol", val)) {
        flight.pos_tol_m = std::stod(val);
        return true;
    }
    if (match_value_option(i, argc, argv, "--alt-tol", val)) {
        flight.alt_tol_m = std::stod(val);
        return true;
    }
    if (match_value_option(i, argc, argv, "--arrive-vel", val)) {
        flight.arrive_vel_mps = std::stod(val);
        return true;
    }
    if (match_value_option(i, argc, argv, "--settle-sec", val)) {
        flight.settle_s = std::stod(val);
        return true;
    }
    if (match_value_option(i, argc, argv, "--max-alt", val)) {
        flight.max_alt_m = std::stod(val);
        return true;
    }
    if (match_value_option(i, argc, argv, "--max-radius", val)) {
        flight.max_radius_m = std::stod(val);
        return true;
    }
    if (match_value_option(i, argc, argv, "--max-xy-drift", val)) {
        flight.max_xy_drift_m = std::stod(val);
        return true;
    }
    if (match_value_option(i, argc, argv, "--cmd-frame", val)) {
        if (val != "acfly-yaw-comp" && val != "direct-ned") {
            throw std::invalid_argument("--cmd-frame 仅支持 acfly-yaw-comp 或 direct-ned: " + val);
        }
        link.cmd_frame = val;
        flight.compensate_acfly_yaw = (val == "acfly-yaw-comp");
        return true;
    }
    if (arg == "--no-nav-takeoff") {
        flight.use_nav_takeoff = false;
        return true;
    }
    if (arg == "--send-nav-land") {
        flight.send_nav_land = true;
        return true;
    }
    return false;
}

namespace {

void print_common_flight_tail_help() {
    std::cout
        << "  --pos-tol <米>          水平到达收敛容差（默认 0.20 m）\n"
        << "  --alt-tol <米>          高度到达收敛容差（默认 0.20 m）\n"
        << "  --arrive-vel <m/s>      到达判定最大融合速度（默认 0.20 m/s）\n"
        << "  --settle-sec <秒>       到位稳态确认时长（默认 0.50 s）\n"
        << "  --max-alt <米>          室内高度软围栏上限（默认 " << kDefaultIndoorMaxAltM << " m）\n"
        << "  --max-radius <米>       室内水平半径软围栏上限（默认 " << kDefaultIndoorMaxRadiusM << " m）\n"
        << "  --max-xy-drift <米>     水平偏线/漂移自动降落阈值（默认 " << kDefaultIndoorMaxXyDriftM << " m，<=0 关闭）\n"
        << "  --cmd-frame <模式>      位置指令坐标系映射：acfly-yaw-comp（默认，固定 R(-frame_yaw) 逆补偿）| direct-ned\n"
        << "  --no-nav-takeoff        起飞时不发送 MAV_CMD_NAV_TAKEOFF（仅靠 0x0DF8 位置点起飞）\n"
        << "  --offboard-mode <值>    OFFBOARD 模式匹配值（<=255 为 main_mode，默认 6；>255 为精确 custom_mode 如 0x60000）\n"
        << "  --send-nav-land         请求 AUTO.LAND 时同时补发 MAV_CMD_NAV_LAND\n"
        << "  --log-dir <目录>        CSV 日志保存目录（默认 logs）\n"
        << "  --no-log                关闭 CSV 日志记录\n"
        << "  -h, --help              显示本帮助信息\n";
}

void print_telemetry_help(const char* prog) {
    std::cout
        << "用法: " << prog << " [选项]\n\n"
        << "ACFly 实机拆桨遥测诊断工具（只读监看，不解锁、不发送任何飞行控制指令）\n"
        << "用于起飞前检查 RK3566 UART0 (921600) 通信、MicoVio 坐标方向与遥控器 OFFBOARD 拨杆状态。\n\n"
        << "选项:\n"
        << "  --connect <地址>        串口或网络地址（默认 " << acfly::kDefaultRealConnect << "）\n"
        << "  --baud <波特率>         串口波特率（默认 " << acfly::kDefaultRealBaud << "）\n"
        << "  --duration <秒>         持续监测时长（默认 0，表示持续运行直到按 Ctrl+C）\n"
        << "  --offboard-mode <值>    OFFBOARD 判定模式（<=255 为 main_mode，默认 6；>255 为精确 custom_mode 如 0x60000）\n"
        << "  -h, --help              显示本帮助信息\n";
}

void print_takeoff_land_help(const char* prog) {
    std::cout
        << "用法: " << prog << " [选项]\n\n"
        << "ACFly 室内实机自动起降程序（0x0DF8 纯位置 + 固定 R(-frame_yaw) 逆补偿 + 飞控原生锁航向）\n"
        << "流程：等待切入 OFFBOARD -> 自动解锁 -> 锁 XY 平滑起飞 -> 悬停 -> AUTO.LAND 降落\n\n"
        << "选项:\n"
        << "  --connect <地址>        MAVLink 连接地址（默认 " << acfly::kDefaultRealConnect << "）\n"
        << "  --baud <波特率>         串口波特率（默认 " << acfly::kDefaultRealBaud << "）\n"
        << "  --alt <米>              目标相对起飞高度（默认 " << kDefaultIndoorAltM << " m）\n"
        << "  --hover <秒>            到达高度后的悬停时间（默认 3.0 s）\n"
        << "  --climb-speed <m/s>     锁 XY 平滑爬升速度（默认 0.35 m/s）\n";
    print_common_flight_tail_help();
}

void print_forward_1m_help(const char* prog) {
    std::cout
        << "用法: " << prog << " [选项]\n\n"
        << "ACFly C++17 室内实机前飞程序（0x0DF8 纯位置平滑控制 + 固定 R(-frame_yaw) 逆补偿 + 飞控原生锁航向）\n"
        << "流程：等待切入 OFFBOARD -> 自动解锁 -> 锁 XY 平滑起飞 1.0m -> 沿机头前飞 1.0m -> AUTO.LAND 降落\n\n"
        << "选项:\n"
        << "  --connect <地址>        MAVLink 连接地址（默认 " << acfly::kDefaultRealConnect << "）\n"
        << "  --baud <波特率>         串口波特率（默认 " << acfly::kDefaultRealBaud << "）\n"
        << "  --alt <米>              相对地面起飞高度（默认 1.0 m）\n"
        << "  --forward <米>          起飞后沿机头前飞距离（默认 1.0 m）\n"
        << "  --left <米>             相对锁存航向左移距离（默认 0.0 m）\n"
        << "  --up <米>               相对起飞悬停高度附加爬升（默认 0.0 m）\n"
        << "  --speed <m/s>           平滑位置航点最大巡航速度（默认 0.30 m/s）\n"
        << "  --climb-speed <m/s>     锁 XY 起飞爬升速度（默认 0.35 m/s）\n";
    print_common_flight_tail_help();
}

void print_square_help(const char* prog, bool yaw_mode) {
    if (!yaw_mode) {
        std::cout
            << "用法: " << prog << " [选项]\n\n"
            << "ACFly 室内实机任务 1：0x0DF8 锁XY起飞 -> 沿起飞相对系正方形平移（机头不转向）-> AUTO.LAND 降落\n"
            << "核心机制：50Hz 状态机 + 固定 R(-frame_yaw) 逆补偿 + 梯形平滑轨迹/Leash + 严格多收敛 + AUTO.LAND 自动降落\n\n"
            << "选项:\n"
            << "  --connect <地址>        MAVLink 连接地址（默认 " << acfly::kDefaultRealConnect << "）\n"
            << "  --baud <波特率>         串口波特率（默认 " << acfly::kDefaultRealBaud << "）\n"
            << "  --alt <米>              起飞与巡航相对高度（默认 1.0 m）\n"
            << "  --side <米>             正方形边长（默认 1.0 m）\n"
            << "  --square-dir <方向>     方框绕行方向：right（默认顺时针）| left（逆时针）\n"
            << "  --speed <m/s>           平滑位置航点最大巡航速度（默认 0.30 m/s）\n"
            << "  --climb-speed <m/s>     锁 XY 起飞爬升速度（默认 0.35 m/s）\n"
            << "  --hover <秒>            起飞到位后及降落前额外稳机时间（默认 0.0 s）\n"
            << "  --corner-hover <秒>     正方形中间拐点额外稳机时间（默认 0.0 s）\n"
            << "  --leg-timeout <秒>      单条边最大允许飞行时间（默认 25.0 s）\n";
    } else {
        std::cout
            << "用法: " << prog << " [选项]\n\n"
            << "ACFly 室内实机任务 2：0x0DF8 锁XY起飞 -> 4 段 0x0DF8 直飞 + 顶点 0x05F8 闭环原地转向 -> AUTO.LAND 降落\n"
            << "核心机制：50Hz 状态机 + 固定 R(-frame_yaw) 逆补偿 + 0x05F8 闭环角速度转向 + 转向后 0x0DF8 锁航向直飞\n\n"
            << "选项:\n"
            << "  --connect <地址>        MAVLink 连接地址（默认 " << acfly::kDefaultRealConnect << "）\n"
            << "  --baud <波特率>         串口波特率（默认 " << acfly::kDefaultRealBaud << "）\n"
            << "  --alt <米>              起飞与巡航相对高度（默认 1.0 m）\n"
            << "  --side <米>             正方形边长（默认 1.0 m）\n"
            << "  --square-dir <方向>     方框绕行方向：right（默认向右顺时针）| left（向左逆时针）\n"
            << "  --yaw-rate <rad/s>      0x05F8 闭环原地转向最大偏航角速度，单位 rad/s（默认 0.45 ≈ 25.8 °/s）\n"
            << "  --yaw-tol <度>          拐点原地转向的机头对准角度容差（默认 5.0 °）\n"
            << "  --no-final-turn         回到原点 P0 后不执行第 4 次回正转向，直接降落\n"
            << "  --max-yaw-overshoot <度> 可选拐点转向过超保护阈值（默认 0.0 关闭）\n"
            << "  --rotate-timeout <秒>   单个拐点原地转向超时（默认 15.0 s，支持别名 --turn-timeout）\n"
            << "  --speed <m/s>           平滑位置航点最大巡航速度（默认 0.30 m/s）\n"
            << "  --climb-speed <m/s>     锁 XY 起飞爬升速度（默认 0.35 m/s）\n"
            << "  --hover <秒>            起飞到位后及降落前额外稳机时间（默认 0.0 s）\n"
            << "  --corner-hover <秒>     正方形中间拐点额外稳机时间（默认 0.0 s）\n"
            << "  --leg-timeout <秒>      单条边最大允许飞行时间（默认 25.0 s）\n";
    }
    print_common_flight_tail_help();
}

int run_square_cli_impl(int argc, char* argv[], bool yaw_mode) {
    using acfly::format_str;

    acfly::init_console_utf8();
    acfly::install_ctrl_c_handler();

    CommonLinkCli link;
    SquareMissionParams mission = yaw_mode ? make_yaw_square_default_params() : SquareMissionParams{};
    mission.enable_yaw_align = yaw_mode;

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            std::string val;
            if (arg == "-h" || arg == "--help") {
                print_square_help(argv[0], yaw_mode);
                return 0;
            } else if (parse_common_flight_option(i, argc, argv, link, mission.flight)) {
                continue;
            } else if (match_value_option(i, argc, argv, "--alt", val)) {
                mission.alt_m = std::stod(val);
            } else if (match_value_option(i, argc, argv, "--side", val)) {
                mission.side_m = std::stod(val);
            } else if (match_value_option(i, argc, argv, "--square-dir", val)) {
                mission.square_dir = val;
            } else if (match_value_option(i, argc, argv, "--speed", val)) {
                mission.speed_mps = std::stod(val);
            } else if (match_value_option(i, argc, argv, "--hover", val)) {
                mission.hover_sec = std::stod(val);
            } else if (match_value_option(i, argc, argv, "--corner-hover", val)) {
                mission.corner_hover_sec = std::stod(val);
            } else if (match_value_option(i, argc, argv, "--leg-timeout", val)) {
                mission.leg_timeout_s = std::stod(val);
            } else if (yaw_mode && match_value_option(i, argc, argv, "--yaw-tol", val)) {
                mission.yaw_tol_deg = std::stod(val);
            } else if (yaw_mode && match_value_option(i, argc, argv, "--yaw-rate", val)) {
                mission.max_yaw_rate_radps = std::stod(val);
            } else if (yaw_mode && arg == "--no-final-turn") {
                mission.final_turn = false;
            } else if (yaw_mode && match_value_option(i, argc, argv, "--max-yaw-overshoot", val)) {
                mission.max_yaw_overshoot_deg = std::stod(val);
            } else if (yaw_mode && (match_value_option(i, argc, argv, "--rotate-timeout", val) ||
                                    match_value_option(i, argc, argv, "--turn-timeout", val))) {
                mission.rotate_timeout_s = std::stod(val);
            } else {
                throw std::invalid_argument("未知命令行参数: " + arg);
            }
        }
        validate_square_mission_params(mission);
    } catch (const std::exception& exc) {
        acfly::log_error(std::string("参数错误: ") + exc.what());
        print_square_help(argv[0], yaw_mode);
        return 2;
    }

    const char* dir_text = (mission.square_dir == "left") ? "向左逆时针" : "向右顺时针";
    const std::string line1 =
        yaw_mode
            ? format_str(
                  "任务: 正方形机头转向(%s) | 高度 %.2fm | 边长 %.2fm | 限速 %.2fm/s | 0x05F8 转向(%.2frad/s, 容差%.1f°)",
                  dir_text,
                  mission.alt_m,
                  mission.side_m,
                  mission.speed_mps,
                  mission.max_yaw_rate_radps,
                  mission.yaw_tol_deg)
            : format_str(
                  "任务: 正方形平移(%s) | 高度 %.2fm | 边长 %.2fm | 限速 %.2fm/s",
                  dir_text,
                  mission.alt_m,
                  mission.side_m,
                  mission.speed_mps);
    const std::string line2 = format_str(
        "安全: 容差 XY<=%.2fm Z<=%.2fm | 偏线<=%.2fm | 坐标=%s",
        mission.flight.pos_tol_m,
        mission.flight.alt_tol_m,
        mission.flight.max_xy_drift_m,
        link.cmd_frame.c_str());

    return execute_flight_session(
        link.connect,
        link.baud,
        link.vehicle_cfg,
        mission.flight,
        yaw_mode ? "square_flight_yaw" : "square_flight",
        line1,
        line2,
        [&](FlightActionRunner& flight) { return run_square_mission(flight, mission); });
}

}  // namespace

int run_telemetry_check_cli(int argc, char* argv[]) {
    acfly::init_console_utf8();
    acfly::install_ctrl_c_handler();

    CommonLinkCli link;
    link.vehicle_cfg.enable_log = false;
    TelemetryCheckParams params;

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            std::string val;
            if (arg == "-h" || arg == "--help") {
                print_telemetry_help(argv[0]);
                return 0;
            } else if (parse_common_link_option(i, argc, argv, link, false)) {
                continue;
            } else if (match_value_option(i, argc, argv, "--duration", val)) {
                params.duration_s = std::stod(val);
            } else {
                throw std::invalid_argument("未知命令行参数: " + arg);
            }
        }
    } catch (const std::exception& exc) {
        acfly::log_error(std::string("参数错误: ") + exc.what());
        print_telemetry_help(argv[0]);
        return 2;
    }

    AcflyMavlinkController ctrl(link.connect, link.baud, link.vehicle_cfg);
    int exit_code = 0;
    try {
        ctrl.connect(15.0);
        exit_code = run_telemetry_check(ctrl, params);
    } catch (const acfly::KeyboardInterrupt&) {
        acfly::log_info("已结束遥测诊断");
    } catch (const std::exception& exc) {
        acfly::log_error(exc.what());
        exit_code = 1;
    }

    ctrl.close();
    return exit_code;
}

int run_takeoff_land_cli(int argc, char* argv[]) {
    using acfly::format_str;

    acfly::init_console_utf8();
    acfly::install_ctrl_c_handler();

    CommonLinkCli link;
    TakeoffLandMissionParams mission;

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            std::string val;
            if (arg == "-h" || arg == "--help") {
                print_takeoff_land_help(argv[0]);
                return 0;
            } else if (parse_common_flight_option(i, argc, argv, link, mission.flight)) {
                continue;
            } else if (match_value_option(i, argc, argv, "--alt", val)) {
                mission.alt_m = std::stod(val);
            } else if (match_value_option(i, argc, argv, "--hover", val)) {
                mission.hover_sec = std::stod(val);
            } else {
                throw std::invalid_argument("未知命令行参数: " + arg);
            }
        }
        validate_takeoff_land_params(mission);
    } catch (const std::exception& exc) {
        acfly::log_error(std::string("参数错误: ") + exc.what());
        print_takeoff_land_help(argv[0]);
        return 2;
    }

    const std::string line1 = format_str(
        "任务: 自动起降 | 高度 %.2fm | 悬停 %.1fs",
        mission.alt_m,
        mission.hover_sec);
    const std::string line2 = format_str(
        "安全: 容差 XY<=%.2fm Z<=%.2fm | 漂移<=%.2fm | 坐标=%s",
        mission.flight.pos_tol_m,
        mission.flight.alt_tol_m,
        mission.flight.max_xy_drift_m,
        link.cmd_frame.c_str());

    return execute_flight_session(
        link.connect,
        link.baud,
        link.vehicle_cfg,
        mission.flight,
        "takeoff_land",
        line1,
        line2,
        [&](FlightActionRunner& flight) { return run_takeoff_land_mission(flight, mission); });
}

int run_forward_1m_cli(int argc, char* argv[]) {
    using acfly::format_str;

    acfly::init_console_utf8();
    acfly::install_ctrl_c_handler();

    CommonLinkCli link;
    ForwardMissionParams mission;

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            std::string val;
            if (arg == "-h" || arg == "--help") {
                print_forward_1m_help(argv[0]);
                return 0;
            } else if (parse_common_flight_option(i, argc, argv, link, mission.flight)) {
                continue;
            } else if (match_value_option(i, argc, argv, "--alt", val)) {
                mission.alt_m = std::stod(val);
            } else if (match_value_option(i, argc, argv, "--forward", val)) {
                mission.forward_m = std::stod(val);
            } else if (match_value_option(i, argc, argv, "--left", val)) {
                mission.left_m = std::stod(val);
            } else if (match_value_option(i, argc, argv, "--up", val)) {
                mission.up_m = std::stod(val);
            } else if (match_value_option(i, argc, argv, "--speed", val)) {
                mission.speed_mps = std::stod(val);
            } else {
                throw std::invalid_argument("未知命令行参数: " + arg);
            }
        }
    } catch (const std::exception& exc) {
        acfly::log_error(std::string("参数错误: ") + exc.what());
        print_forward_1m_help(argv[0]);
        return 2;
    }

    const std::string line1 = format_str(
        "任务: 沿机头前飞 | 高度 %.2fm | 前飞 %.2fm | 限速 %.2fm/s",
        mission.alt_m,
        mission.forward_m,
        mission.speed_mps);
    const std::string line2 = format_str(
        "安全: 容差 XY<=%.2fm Z<=%.2fm | 偏线<=%.2fm | 坐标=%s",
        mission.flight.pos_tol_m,
        mission.flight.alt_tol_m,
        mission.flight.max_xy_drift_m,
        link.cmd_frame.c_str());

    return execute_flight_session(
        link.connect,
        link.baud,
        link.vehicle_cfg,
        mission.flight,
        "acfly_forward_1m",
        line1,
        line2,
        [&](FlightActionRunner& flight) { return run_forward_1m_mission(flight, mission); });
}

int run_square_flight_cli(int argc, char* argv[]) {
    return run_square_cli_impl(argc, argv, false);
}

int run_square_flight_yaw_cli(int argc, char* argv[]) {
    return run_square_cli_impl(argc, argv, true);
}
