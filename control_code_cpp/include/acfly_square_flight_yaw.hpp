#pragma once
/**
 * ACFly MAVLink 正方形航线控制程序（任务 2：飞行时机头始终朝向航线方向）（C++17 Header-Only）
 * =======================================================================================
 * 基于 SquareFlightController 扩展，实现每段先原地转向对准航线、再机头朝前直飞的控制。
 */

#include "acfly_square_flight.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

// ==================== 角度归一化工具函数 ====================
// 将任意弧度角归一化到 (-pi, +pi] 区间（即 -180° ~ +180°）
inline double wrap_pi(double angle_rad) {
    return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

// 计算从 current_rad 转到 target_rad 的“最短有符号角度差”（单位：弧度，范围 -pi ~ +pi）
inline double angle_diff(double target_rad, double current_rad) {
    return wrap_pi(target_rad - current_rad);
}

// ==================== 带偏航控制的 type_mask 常量 ====================
// 启用 x, y, z 位置 + yaw 偏航角，忽略速度、加速度和偏航角速率（0x09F8 = 2552）
constexpr uint16_t TYPE_MASK_POS_YAW =
    POSITION_TARGET_TYPEMASK_VX_IGNORE |
    POSITION_TARGET_TYPEMASK_VY_IGNORE |
    POSITION_TARGET_TYPEMASK_VZ_IGNORE |
    POSITION_TARGET_TYPEMASK_AX_IGNORE |
    POSITION_TARGET_TYPEMASK_AY_IGNORE |
    POSITION_TARGET_TYPEMASK_AZ_IGNORE |
    POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;

/**
 * 在 SquareFlightController 基础上增加“机头朝向（Yaw）控制”的航线控制器。
 * 与 Python 版本 HeadingSquareFlightController 的方法签名及默认参数完全对齐。
 */
class HeadingSquareFlightController : public SquareFlightController {
public:
    explicit HeadingSquareFlightController(
        const std::string& connect_str_in,
        int baud_in = 115200,
        int sysid = 255,
        int compid = 190)
        : SquareFlightController(connect_str_in, baud_in, sysid, compid) {}

    // 发送带机头偏航角控制的 SET_POSITION_TARGET_LOCAL_NED (消息号 84)
    void send_local_position_ned_yaw(double x, double y, double z, double yaw_rad_target) {
        assert(master != nullptr);
        master->set_position_target_local_ned_send(
            0,
            static_cast<uint8_t>(target_system),
            static_cast<uint8_t>(target_component),
            MAV_FRAME_LOCAL_NED,
            TYPE_MASK_POS_YAW,
            static_cast<float>(x),
            static_cast<float>(y),
            static_cast<float>(z),
            0.0f,
            0.0f,
            0.0f,
            0.0f,
            0.0f,
            0.0f,
            static_cast<float>(wrap_pi(yaw_rad_target)),
            0.0f);
    }

    // 在指定位置 (x, y, z_ned) 和机头朝向 yaw_rad 处以 10 Hz 持续推流悬停
    void hold_position_with_yaw(
        double x,
        double y,
        double z_ned,
        double yaw_rad_target,
        double duration,
        const std::string& label = "悬停") {
        using acfly::degrees;
        using acfly::format_str;
        using acfly::now_sec;

        if (duration <= 0.0) {
            return;
        }
        std::cout << format_str(
                         "[%s] 保持位置 NED=(%+.2f, %+.2f, %+.2f)，机头朝向 %+.1f°，悬停 %.1f 秒...",
                         label.c_str(),
                         x,
                         y,
                         z_ned,
                         degrees(wrap_pi(yaw_rad_target)),
                         duration)
                  << std::endl;
        const double end_time = now_sec() + duration;
        double last_print = 0.0;

        while (now_sec() < end_time) {
            send_local_position_ned_yaw(x, y, z_ned, yaw_rad_target);
            poll_telemetry(0.1);

            const double now = now_sec();
            if (!armed) {
                throw std::runtime_error(label + "阶段飞控意外上锁，任务中止！");
            }

            if (now - last_print >= 1.0) {
                const std::string alt_str = alt_m.has_value() ? format_str("%.2f m", *alt_m) : "未知";
                const std::string yaw_str = yaw_rad.has_value() ? format_str("%+.1f°", degrees(*yaw_rad)) : "未知";
                std::cout << format_str(
                                 "  [%s] 当前NED=(%+.2f, %+.2f) | 高度: %s | 当前机头: %s | 剩余: %.1fs",
                                 label.c_str(),
                                 pos_x,
                                 pos_y,
                                 alt_str.c_str(),
                                 yaw_str.c_str(),
                                 std::max(0.0, end_time - now))
                          << std::endl;
                last_print = now;
            }
        }
    }

    // 原地转向：悬停在当前位置 (x, y, z_ned) 不动，先把机头旋转对准目标航向 target_yaw_rad
    bool rotate_to_yaw(
        double x,
        double y,
        double z_ned,
        double target_yaw_rad,
        const std::string& leg_name,
        double yaw_tol_deg = 8.0,
        double settle_sec = 0.5,
        double timeout = 8.0) {
        using acfly::degrees;
        using acfly::format_str;
        using acfly::now_sec;
        using acfly::radians;

        const double target_deg = degrees(wrap_pi(target_yaw_rad));
        const double yaw_tol_rad = radians(yaw_tol_deg);
        std::cout << format_str(
                         "[转向] 【%s】先在原地将机头转向目标航向 %+.1f° ...",
                         leg_name.c_str(),
                         target_deg)
                  << std::endl;

        const double t0 = now_sec();
        double last_print = 0.0;
        std::optional<double> aligned_since;

        while (now_sec() - t0 < timeout) {
            send_local_position_ned_yaw(x, y, z_ned, target_yaw_rad);
            poll_telemetry(0.1);

            const double now = now_sec();
            if (!armed) {
                throw std::runtime_error("【" + leg_name + "】转向阶段飞控意外上锁，任务中止！");
            }

            // 兜底：若飞控未上报 ATTITUDE 消息，无法读取实时机头角，则原地等待 2.5 秒让飞控完成转向
            if (!yaw_rad.has_value()) {
                if (now - t0 >= 2.5) {
                    std::cout << "[转向] 未收到 ATTITUDE 实时角度，已发送转向指令 2.5s，继续飞行。" << std::endl;
                    return true;
                }
                continue;
            }

            const double err_rad = std::fabs(angle_diff(target_yaw_rad, *yaw_rad));
            const double err_deg = degrees(err_rad);

            if (now - last_print >= 1.0) {
                std::cout << format_str(
                                 "  [转向] t=%4.1fs | 当前机头: %+.1f° | 目标: %+.1f° | 误差: %.1f°",
                                 now - t0,
                                 degrees(*yaw_rad),
                                 target_deg,
                                 err_deg)
                          << std::endl;
                last_print = now;
            }

            if (err_rad <= yaw_tol_rad) {
                if (!aligned_since.has_value()) {
                    aligned_since = now;
                } else if (now - *aligned_since >= settle_sec) {
                    std::cout << format_str(
                                     "[转向] 机头已对准航线 %+.1f° ✓（当前 %+.1f°，误差 %.1f°）",
                                     target_deg,
                                     degrees(*yaw_rad),
                                     err_deg)
                              << std::endl;
                    return true;
                }
            } else {
                aligned_since.reset();
            }
        }

        const std::string cur_str = yaw_rad.has_value() ? format_str("%+.1f°", degrees(*yaw_rad)) : "未知";
        std::cout << format_str(
                         "[警告] 转向等待超时（当前机头 %s，目标 %+.1f°），继续沿航线飞行。",
                         cur_str.c_str(),
                         target_deg)
                  << std::endl;
        return false;
    }

    // 在保持机头朝向 target_yaw_rad 的前提下，飞向目标航点 (target_x, target_y, target_z_ned)
    bool fly_to_waypoint_with_yaw(
        double target_x,
        double target_y,
        double target_z_ned,
        double target_yaw_rad,
        const std::string& leg_name,
        double pos_tol = 0.35,
        double alt_tol = 0.35,
        double settle_sec = 0.8,
        double timeout = 25.0) {
        using acfly::degrees;
        using acfly::format_str;
        using acfly::now_sec;

        const double target_alt = -target_z_ned;
        const double target_deg = degrees(wrap_pi(target_yaw_rad));
        std::cout << format_str(
                         "[航段] 开始执行【%s】 -> 目标 NED=(%+.2f, %+.2f, %+.2f), 锁定机头=%+.1f°",
                         leg_name.c_str(),
                         target_x,
                         target_y,
                         target_z_ned,
                         target_deg)
                  << std::endl;
        const double t0 = now_sec();
        double last_print = 0.0;
        std::optional<double> arrived_since;
        double dist_xy = std::hypot(target_x - pos_x, target_y - pos_y);

        while (now_sec() - t0 < timeout) {
            send_local_position_ned_yaw(target_x, target_y, target_z_ned, target_yaw_rad);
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
                std::string yaw_str;
                if (yaw_rad.has_value()) {
                    yaw_str = format_str(
                        "%+.1f°(差%.1f°)",
                        degrees(*yaw_rad),
                        degrees(std::fabs(angle_diff(target_yaw_rad, *yaw_rad))));
                } else {
                    yaw_str = "未知";
                }
                std::cout << format_str(
                                 "  [%s] t=%4.1fs | 距目标: %.2fm | 当前NED=(%+.2f, %+.2f) | 高度: %s | 机头: %s",
                                 leg_name.c_str(),
                                 now - t0,
                                 dist_xy,
                                 pos_x,
                                 pos_y,
                                 alt_str.c_str(),
                                 yaw_str.c_str())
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

// 执行任务 2 完整流程（与 Python run_heading_square_mission 完全对齐）
inline void run_heading_square_mission(
    HeadingSquareFlightController& ctrl,
    double target_alt,
    double side_m,
    double hover_sec,
    double yaw_tol_deg,
    bool skip_mode) {
    using acfly::degrees;
    using acfly::format_str;
    using acfly::interruptible_sleep;
    using acfly::now_sec;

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

    // NED 坐标系 Z 轴向下为正：5 米高空对应 z = -5.0
    const double target_z_ned = -std::fabs(target_alt);

    // 复用任务 1 的正方形航点计算函数，保证两条任务的几何航线完全一致
    const auto waypoints = build_square_waypoints(home_x, home_y, home_yaw, side_m);

    std::cout << "[航线规划] 正方形航线航点与各段机头目标朝向：" << std::endl;
    double prev_x = home_x;
    double prev_y = home_y;
    std::vector<std::tuple<std::string, double, double, double, double, double>> planned_legs;
    planned_legs.reserve(waypoints.size());
    for (const auto& [leg_name, wx, wy] : waypoints) {
        const double leg_yaw = std::atan2(wy - prev_y, wx - prev_x);
        planned_legs.emplace_back(leg_name, prev_x, prev_y, wx, wy, leg_yaw);
        std::cout << format_str(
                         "  - %s -> 目标 NED=(%+.2f, %+.2f, %+.2f) | 航线机头朝向 = %+.1f°",
                         leg_name.c_str(),
                         wx,
                         wy,
                         target_z_ned,
                         degrees(leg_yaw))
                  << std::endl;
        prev_x = wx;
        prev_y = wy;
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

    // 起飞到位后短暂悬停稳机
    ctrl.hold_position_with_yaw(home_x, home_y, target_z_ned, home_yaw, hover_sec, "起飞稳机");

    // ==================== 第 5 步：依次飞完 4 条边（每段先对准机头再沿航线直飞） ====================
    double last_yaw = home_yaw;
    for (const auto& [leg_name, sx, sy, wx, wy, leg_yaw] : planned_legs) {
        // 步骤 5.1：先在当前拐点 (sx, sy) 原地把机头转到本段航线方向 leg_yaw
        ctrl.rotate_to_yaw(sx, sy, target_z_ned, leg_yaw, leg_name, yaw_tol_deg);
        // 步骤 5.2：保持机头锁定为 leg_yaw，沿航线直飞至下一拐点 (wx, wy)
        ctrl.fly_to_waypoint_with_yaw(wx, wy, target_z_ned, leg_yaw, leg_name);
        last_yaw = leg_yaw;
    }

    // 回到起飞点上方稳机片刻，消除水平惯性后再降落
    ctrl.hold_position_with_yaw(home_x, home_y, target_z_ned, last_yaw, hover_sec, "降落前稳机");

    // ==================== 第 6 步：停止推流并发送自动降落指令 ====================
    ctrl.land_command();
    ctrl.wait_landed(45.0);
}
