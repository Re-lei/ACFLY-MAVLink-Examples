#pragma once
/**
 * ACFly MAVLink 正方形航线控制程序（任务 1：机头保持初始朝向平移）（C++17 Header-Only）
 * =================================================================================
 * 基于 AcflyMavlinkController 扩展，实现“前 -> 右 -> 后 -> 左”正方形平移航线控制。
 */

#include "acfly_takeoff_land.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

/**
 * 在基础控制器 AcflyMavlinkController 上扩展而来的航线控制器。
 * 与 Python 版本 SquareFlightController 的属性、方法签名及默认值完全对齐。
 */
class SquareFlightController : public AcflyMavlinkController {
public:
    explicit SquareFlightController(
        const std::string& connect_str_in,
        int baud_in = 115200,
        int sysid = 255,
        int compid = 190)
        : AcflyMavlinkController(connect_str_in, baud_in, sysid, compid) {}

    // 新增状态缓存：无人机当前偏航角 / 机头朝向（单位：弧度，NED 定义：0=正北，+pi/2=正东）
    std::optional<double> yaw_rad;

    // 重写父类的遥测轮询函数：额外监听 ATTITUDE (30) 姿态消息
    void poll_telemetry(double duration = 0.05) override {
        using acfly::check_interrupt;
        using acfly::decode_statustext;
        using acfly::now_sec;

        if (master == nullptr) {
            return;
        }
        const double deadline = now_sec() + duration;
        while (now_sec() < deadline) {
            check_interrupt();
            auto msg = master->recv_match(
                {
                    MAVLINK_MSG_ID_HEARTBEAT,
                    MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                    MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
                    MAVLINK_MSG_ID_VFR_HUD,
                    MAVLINK_MSG_ID_ATTITUDE,
                    MAVLINK_MSG_ID_STATUSTEXT,
                },
                true,
                std::max(0.005, deadline - now_sec()));
            if (!msg.has_value()) {
                break;
            }

            if (msg->msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                if (static_cast<int>(msg->sysid) == target_system) {
                    _update_from_heartbeat(*msg);
                }
            } else if (msg->msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
                mavlink_local_position_ned_t p{};
                mavlink_msg_local_position_ned_decode(&(*msg), &p);
                std::lock_guard<std::mutex> lk(_lock);
                pos_x = static_cast<double>(p.x);
                pos_y = static_cast<double>(p.y);
                alt_m = -static_cast<double>(p.z);
                vz_mps = -static_cast<double>(p.vz);
                alt_source = "LOCAL_POSITION_NED";
            } else if (msg->msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
                mavlink_global_position_int_t g{};
                mavlink_msg_global_position_int_decode(&(*msg), &g);
                std::lock_guard<std::mutex> lk(_lock);
                if (alt_source != "LOCAL_POSITION_NED") {
                    alt_m = static_cast<double>(g.relative_alt) / 1000.0;
                    vz_mps = -static_cast<double>(g.vz) / 100.0;
                    alt_source = "GLOBAL_POSITION_INT";
                }
            } else if (msg->msgid == MAVLINK_MSG_ID_VFR_HUD) {
                mavlink_vfr_hud_t v{};
                mavlink_msg_vfr_hud_decode(&(*msg), &v);
                std::lock_guard<std::mutex> lk(_lock);
                if (alt_source.empty()) {
                    alt_m = static_cast<double>(v.alt);
                    vz_mps = static_cast<double>(v.climb);
                    alt_source = "VFR_HUD";
                }
            } else if (msg->msgid == MAVLINK_MSG_ID_ATTITUDE) {
                mavlink_attitude_t att{};
                mavlink_msg_attitude_decode(&(*msg), &att);
                std::lock_guard<std::mutex> lk(_lock);
                yaw_rad = static_cast<double>(att.yaw);
            } else if (msg->msgid == MAVLINK_MSG_ID_STATUSTEXT) {
                std::cout << "  [飞控消息] " << decode_statustext(*msg) << std::endl;
            }
        }
    }

    // 在指定局部 NED 坐标 (x, y, z_ned) 处以 10 Hz 持续发送纯位置指令并悬停指定秒数
    void hold_position(
        double x,
        double y,
        double z_ned,
        double duration,
        const std::string& label = "悬停") {
        using acfly::degrees;
        using acfly::format_str;
        using acfly::now_sec;

        if (duration <= 0.0) {
            return;
        }
        std::cout << format_str(
                         "[%s] 保持位置 NED=(%.2f, %.2f, %.2f)，悬停 %.1f 秒...",
                         label.c_str(),
                         x,
                         y,
                         z_ned,
                         duration)
                  << std::endl;
        const double end_time = now_sec() + duration;
        double last_print = 0.0;

        while (now_sec() < end_time) {
            send_local_position_ned(x, y, z_ned);
            poll_telemetry(0.1);

            const double now = now_sec();
            if (!armed) {
                throw std::runtime_error(label + "阶段飞控意外上锁，任务中止！");
            }

            if (now - last_print >= 1.0) {
                const std::string alt_str = alt_m.has_value() ? format_str("%.2f m", *alt_m) : "未知";
                const double yaw_deg = yaw_rad.has_value() ? degrees(*yaw_rad) : 0.0;
                std::cout << format_str(
                                 "  [%s] 当前NED=(%+.2f, %+.2f) | 高度: %s | 机头: %+.1f° | 剩余: %.1fs",
                                 label.c_str(),
                                 pos_x,
                                 pos_y,
                                 alt_str.c_str(),
                                 yaw_deg,
                                 std::max(0.0, end_time - now))
                          << std::endl;
                last_print = now;
            }
        }
    }

    // 控制无人机飞向单个目标航点 (target_x, target_y, target_z_ned)，保持机头初始朝向平移
    bool fly_to_waypoint(
        double target_x,
        double target_y,
        double target_z_ned,
        const std::string& leg_name,
        double pos_tol = 0.35,
        double alt_tol = 0.35,
        double settle_sec = 0.8,
        double timeout = 25.0) {
        using acfly::degrees;
        using acfly::format_str;
        using acfly::now_sec;

        const double target_alt = -target_z_ned;
        std::cout << format_str(
                         "[航段] 开始执行【%s】 -> 目标 NED=(%+.2f, %+.2f, %+.2f)",
                         leg_name.c_str(),
                         target_x,
                         target_y,
                         target_z_ned)
                  << std::endl;
        const double t0 = now_sec();
        double last_print = 0.0;
        std::optional<double> arrived_since;
        double dist_xy = std::hypot(target_x - pos_x, target_y - pos_y);

        while (now_sec() - t0 < timeout) {
            send_local_position_ned(target_x, target_y, target_z_ned);
            poll_telemetry(0.1);

            const double now = now_sec();
            if (!armed) {
                throw std::runtime_error("执行【" + leg_name + "】时飞控意外上锁，请检查定位及飞控状态！");
            }

            dist_xy = std::hypot(target_x - pos_x, target_y - pos_y);
            const auto alt = alt_m;
            const double err_alt = alt.has_value() ? std::fabs(target_alt - *alt) : 999.0;

            if (now - last_print >= 1.0) {
                const std::string alt_str = alt.has_value() ? format_str("%.2f m", *alt) : "未知";
                const double yaw_deg = yaw_rad.has_value() ? degrees(*yaw_rad) : 0.0;
                std::cout << format_str(
                                 "  [%s] t=%4.1fs | 距目标: %.2fm | 当前NED=(%+.2f, %+.2f) | 高度: %s | 机头: %+.1f°",
                                 leg_name.c_str(),
                                 now - t0,
                                 dist_xy,
                                 pos_x,
                                 pos_y,
                                 alt_str.c_str(),
                                 yaw_deg)
                          << std::endl;
                last_print = now;
            }

            if (dist_xy <= pos_tol && err_alt <= alt_tol) {
                if (!arrived_since.has_value()) {
                    arrived_since = now;
                } else if (now - *arrived_since >= settle_sec) {
                    std::cout << format_str(
                                     "[航段] 【%s】已到达 ✓（剩余水平误差 %.2fm，高度 %.2fm）",
                                     leg_name.c_str(),
                                     dist_xy,
                                     alt.value_or(0.0))
                              << std::endl;
                    return true;
                }
            } else {
                arrived_since.reset();
            }
        }

        std::cout << format_str(
                         "[警告] 【%s】等待到达超时（当前距目标 %.2fm），将继续下一阶段。",
                         leg_name.c_str(),
                         dist_xy)
                  << std::endl;
        return false;
    }
};

// 根据起飞点 (home_x, home_y) 和起飞时的机头朝向 home_yaw，
// 计算“前 -> 右 -> 后 -> 左”四个正方形顶点的 NED 水平坐标
inline std::vector<std::tuple<std::string, double, double>> build_square_waypoints(
    double home_x,
    double home_y,
    double home_yaw,
    double side_m) {
    using acfly::format_str;

    // 前方（机头方向）和右方（机头右侧 90°）的单位向量
    const double fwd_x = std::cos(home_yaw);
    const double fwd_y = std::sin(home_yaw);
    const double right_x = -std::sin(home_yaw);
    const double right_y = std::cos(home_yaw);

    // 依次累加位移，算出 4 个航点的目标坐标
    const double p1_x = home_x + side_m * fwd_x;
    const double p1_y = home_y + side_m * fwd_y;

    const double p2_x = p1_x + side_m * right_x;
    const double p2_y = p1_y + side_m * right_y;

    const double p3_x = p2_x - side_m * fwd_x;
    const double p3_y = p2_y - side_m * fwd_y;

    const double p4_x = home_x;
    const double p4_y = home_y;

    return {
        {format_str("第1段：向前飞 %.1fm", side_m), p1_x, p1_y},
        {format_str("第2段：向右飞 %.1fm", side_m), p2_x, p2_y},
        {format_str("第3段：向后飞 %.1fm", side_m), p3_x, p3_y},
        {format_str("第4段：向左飞 %.1fm（返回起点）", side_m), p4_x, p4_y},
    };
}

// 执行任务 1 完整流程（与 Python run_square_mission 完全对齐）
inline void run_square_mission(
    SquareFlightController& ctrl,
    double target_alt,
    double side_m,
    double hover_sec,
    bool skip_mode) {
    using acfly::degrees;
    using acfly::format_str;
    using acfly::interruptible_sleep;
    using acfly::now_sec;

    // 如果连接阶段尚未收到 ATTITUDE 姿态消息，多轮询 0.5 秒尽量拿到真实初始机头朝向
    if (!ctrl.yaw_rad.has_value()) {
        ctrl.poll_telemetry(0.5);
    }

    const double home_x = ctrl.pos_x;
    const double home_y = ctrl.pos_y;
    double home_yaw = 0.0;
    if (ctrl.yaw_rad.has_value()) {
        home_yaw = *ctrl.yaw_rad;
        std::cout << format_str(
                         "[初始化] 起飞点 NED=(%.2f, %.2f)，初始机头朝向 = %+.1f°",
                         home_x,
                         home_y,
                         degrees(home_yaw))
                  << std::endl;
    } else {
        home_yaw = 0.0;
        std::cout << format_str(
                         "[初始化] 未收到 ATTITUDE 消息，默认以正北 (0.0°) 作为“前方”；起飞点 NED=(%.2f, %.2f)",
                         home_x,
                         home_y)
                  << std::endl;
    }

    // NED 坐标系 Z 轴向下为正：飞到 5.0 米高空对应 z = -5.0
    const double target_z_ned = -std::fabs(target_alt);

    // 预先生成 4 个正方形航点并打印出来，方便起飞前核对航线
    const auto waypoints = build_square_waypoints(home_x, home_y, home_yaw, side_m);
    std::cout << "[航线规划] 正方形航线航点列表（机头保持初始朝向平移）：" << std::endl;
    for (const auto& [name, wx, wy] : waypoints) {
        std::cout << format_str("  - %s -> NED=(%+.2f, %+.2f, %+.2f)", name.c_str(), wx, wy, target_z_ned)
                  << std::endl;
    }

    // ==================== 第 1~3 步：切 OFFBOARD -> 解锁 -> 起飞 ====================
    if (!skip_mode) {
        ctrl.set_mode(ACFLY_MAIN_MODE_OFFBOARD);
        interruptible_sleep(0.2);
    }

    ctrl.arm();
    interruptible_sleep(0.2);

    ctrl.takeoff_command(target_alt);

    // ==================== 第 4 步：电机预热并爬升至目标高度 ====================
    std::cout << format_str("[爬升] 电机预热并起飞至 %.2f m（约 5 秒预热后开始上升）...", target_alt) << std::endl;
    const double t0 = now_sec();
    double last_print = 0.0;
    bool reached = false;

    while (now_sec() - t0 < 40.0) {
        ctrl.send_local_position_ned(home_x, home_y, target_z_ned);
        ctrl.poll_telemetry(0.1);
        const double now = now_sec();
        const auto alt = ctrl.alt_m;

        if (now - last_print >= 1.0) {
            const std::string alt_str = alt.has_value() ? format_str("%.2f m", *alt) : "未知";
            std::cout << format_str(
                             "  [爬升] t=%4.1fs | 高度: %s | 垂直速度: %+.2f m/s | armed=%s | mode=0x%X",
                             now - t0,
                             alt_str.c_str(),
                             ctrl.vz_mps,
                             ctrl.armed ? "True" : "False",
                             ctrl.custom_mode)
                      << std::endl;
            last_print = now;
        }

        if (alt.has_value() && *alt >= target_alt - 0.30) {
            std::cout << format_str("[爬升] 已到达目标高度 %.2f m ✓", *alt) << std::endl;
            reached = true;
            break;
        }

        if ((now - t0 > 6.0) && (!ctrl.armed)) {
            throw std::runtime_error("起飞过程中飞控意外上锁，请检查定位（是否已勾选 GPS）及飞控状态。");
        }
    }

    if (!reached) {
        const std::string alt_str = ctrl.alt_m.has_value() ? format_str("%.2f", *ctrl.alt_m) : "None";
        std::cout << format_str("[警告] 爬升等待超时（当前高度: %s m），将直接降落以策安全。", alt_str.c_str())
                  << std::endl;
        ctrl.land_command();
        ctrl.wait_landed(45.0);
        return;
    }

    // 起飞到位后短暂悬停稳定，避免带着上升余速直接侧移
    ctrl.hold_position(home_x, home_y, target_z_ned, hover_sec, "起飞稳机");

    // ==================== 第 5 步：依次飞完“前 -> 右 -> 后 -> 左”4 段正方形航线 ====================
    for (const auto& [leg_name, wx, wy] : waypoints) {
        ctrl.fly_to_waypoint(wx, wy, target_z_ned, leg_name);
        ctrl.hold_position(wx, wy, target_z_ned, 1.0, "拐点稳机");
    }

    // 回到起飞点上方再稳定悬停片刻，确保水平速度归零后再降落
    ctrl.hold_position(home_x, home_y, target_z_ned, hover_sec, "降落前稳机");

    // ==================== 第 6 步：停止推流并发送自动降落指令 ====================
    ctrl.land_command();
    ctrl.wait_landed(45.0);
}
