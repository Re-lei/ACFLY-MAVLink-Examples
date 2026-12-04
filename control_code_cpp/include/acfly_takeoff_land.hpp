#pragma once
/**
 * ACFly MAVLink 自动起飞至 5 米高空并降落控制程序（C++17 Header-Only）
 * =================================================================
 * 支持通过 TCP（FlightSim 仿真转发）、UDP 或串口连接 ACFly 飞控。
 *
 * 【支持连接方式】
 *   - 默认（配合 FlightSim 仿真软件 TCP 转发）：tcp:127.0.0.1:9010
 *   - 直连飞控串口：--connect COM6 --baud 115200
 *   - UDP 连接：--connect udpin:0.0.0.0:14550
 */

#include "mavlink_link.hpp"

#include <algorithm>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>

// ==================== ACFly / PX4 兼容模式常量 ====================
// ACFly 的自定义飞行模式编号兼容 PX4 的主/子模式编码（custom_mode 高位存放 main_mode）
constexpr int ACFLY_MAIN_MODE_POSCTL = 3;    // 手动定点模式 (custom_mode = 0x30000)
constexpr int ACFLY_MAIN_MODE_OFFBOARD = 6;  // OFFBOARD 外部控制模式 (custom_mode = 0x60000)

// 飞控返回 COMMAND_ACK（指令回执）时的结果码对照表
inline const std::unordered_map<int, std::string> MAV_RESULT_TEXT = {
    {0, "ACCEPTED (已接受)"},
    {1, "TEMPORARILY_REJECTED (暂时拒绝)"},
    {2, "DENIED (拒绝)"},
    {3, "UNSUPPORTED (不支持)"},
    {4, "FAILED (执行失败)"},
    {5, "IN_PROGRESS (执行中)"},
    {6, "CANCELLED (已取消)"},
};

/**
 * 基于 MAVLink 2.0 的 ACFly 飞控控制器类。
 * 与 Python 版本 AcflyMavlinkController 的方法、属性与默认参数完全对齐。
 */
class AcflyMavlinkController {
public:
    explicit AcflyMavlinkController(
        const std::string& connect_str_in,
        int baud_in = 115200,
        int sysid = 255,
        int compid = 190)
        : connect_str(connect_str_in),
          baud(baud_in),
          source_system(sysid),
          source_component(compid) {}

    virtual ~AcflyMavlinkController() {
        close();
    }

    AcflyMavlinkController(const AcflyMavlinkController&) = delete;
    AcflyMavlinkController& operator=(const AcflyMavlinkController&) = delete;

    // ---------- 连接与身份配置（与 Python 实例属性完全一致） ----------
    std::string connect_str;
    int baud;
    int source_system;
    int source_component;

    std::unique_ptr<acfly::MavlinkConnection> master;
    int target_system = 1;
    int target_component = 1;

    // ---------- 飞行状态缓存（由遥测消息持续刷新） ----------
    bool armed = false;
    int base_mode = 0;
    uint32_t custom_mode = 0;
    double pos_x = 0.0;
    double pos_y = 0.0;
    std::optional<double> alt_m;
    double vz_mps = 0.0;
    std::string alt_source;

    // ---------- 核心控制方法（与 Python 方法签名及默认值完全一致） ----------
    void connect(double timeout = 15.0) {
        using acfly::MavlinkConnection;
        using acfly::TimeoutError;
        using acfly::format_str;

        std::cout << format_str("[连接] 正在连接飞控: %s (baud=%d) ...", connect_str.c_str(), baud) << std::endl;

        master = std::make_unique<MavlinkConnection>(
            connect_str,
            baud,
            source_system,
            source_component,
            true);

        // 启动 1 Hz 机载计算机心跳线程（与 acfly_config.yaml 保持一致）
        {
            std::lock_guard<std::mutex> lk(_stop_mutex);
            _stop_event.store(false);
        }
        _hb_thread = std::thread(&AcflyMavlinkController::_heartbeat_loop, this);

        // 阻塞等待飞控发来的第一个 HEARTBEAT 心跳包，确认双方通信已打通
        std::cout << format_str("[连接] 等待飞控 HEARTBEAT 心跳包（超时 %.0fs）...", timeout) << std::endl;
        auto msg = master->wait_heartbeat(timeout);
        if (!msg.has_value()) {
            throw TimeoutError(
                format_str("在 %.0f 秒内未收到飞控心跳包！\n", timeout) +
                "请检查：\n"
                "  1) 若使用 FlightSim 仿真软件，请先点击【开始仿真】进入 3D 场景；\n"
                "  2) 若直连串口，请检查 COM 口号是否正确且未被占用。");
        }

        target_system = master->target_system ? master->target_system : 1;
        target_component = master->target_component ? master->target_component : 1;
        _update_from_heartbeat(*msg);

        // 先读取 0.5 秒遥测数据，以便提前拿到无人机当前的初始坐标 (pos_x, pos_y) 作为起飞点
        poll_telemetry(0.5);
        std::cout << format_str(
                         "[连接] 已连接飞控！SYSID=%d, COMPID=%d, armed=%s, custom_mode=0x%X, 起点NED=(%.2f, %.2f)",
                         target_system,
                         target_component,
                         armed ? "True" : "False",
                         custom_mode,
                         pos_x,
                         pos_y)
                  << std::endl;
    }

    void close() {
        // 1. 发出停止信号，让 _heartbeat_loop 退出 while 循环
        {
            std::lock_guard<std::mutex> lk(_stop_mutex);
            _stop_event.store(true);
        }
        _stop_cv.notify_all();

        // 2. 等待后台心跳线程结束
        if (_hb_thread.joinable()) {
            _hb_thread.join();
        }

        // 3. 关闭底层串口或 TCP/UDP 套接字，释放系统资源
        if (master != nullptr) {
            try {
                master->close();
            } catch (...) {
            }
            master.reset();
        }
    }

    virtual void poll_telemetry(double duration = 0.05) {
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
            } else if (msg->msgid == MAVLINK_MSG_ID_STATUSTEXT) {
                std::cout << "  [飞控消息] " << decode_statustext(*msg) << std::endl;
            }
        }
    }

    std::optional<int> send_command_long(
        int command,
        double p1 = 0.0,
        double p2 = 0.0,
        double p3 = 0.0,
        double p4 = 0.0,
        double p5 = 0.0,
        double p6 = 0.0,
        double p7 = 0.0,
        bool wait_ack = true,
        double ack_timeout = 3.0,
        const std::string& label = "") {
        using acfly::check_interrupt;
        using acfly::decode_statustext;
        using acfly::format_str;
        using acfly::now_sec;

        assert(master != nullptr);
        const std::string tag = label.empty() ? format_str("CMD(%d)", command) : label;

        master->command_long_send(
            static_cast<uint8_t>(target_system),
            static_cast<uint8_t>(target_component),
            static_cast<uint16_t>(command),
            0,
            static_cast<float>(p1),
            static_cast<float>(p2),
            static_cast<float>(p3),
            static_cast<float>(p4),
            static_cast<float>(p5),
            static_cast<float>(p6),
            static_cast<float>(p7));

        if (!wait_ack) {
            return std::nullopt;
        }

        const double deadline = now_sec() + ack_timeout;
        while (now_sec() < deadline) {
            check_interrupt();
            auto msg = master->recv_match(
                {
                    MAVLINK_MSG_ID_COMMAND_ACK,
                    MAVLINK_MSG_ID_HEARTBEAT,
                    MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                    MAVLINK_MSG_ID_STATUSTEXT,
                },
                true,
                std::max(0.05, deadline - now_sec()));
            if (!msg.has_value()) {
                continue;
            }
            if (msg->msgid == MAVLINK_MSG_ID_COMMAND_ACK) {
                mavlink_command_ack_t ack{};
                mavlink_msg_command_ack_decode(&(*msg), &ack);
                if (static_cast<int>(ack.command) == command) {
                    const int result_code = static_cast<int>(ack.result);
                    auto it = MAV_RESULT_TEXT.find(result_code);
                    const std::string res_str =
                        (it != MAV_RESULT_TEXT.end()) ? it->second : format_str("CODE=%d", result_code);
                    std::cout << format_str("[指令回执] %s -> %s", tag.c_str(), res_str.c_str()) << std::endl;
                    return result_code;
                }
            } else if (msg->msgid == MAVLINK_MSG_ID_HEARTBEAT && static_cast<int>(msg->sysid) == target_system) {
                _update_from_heartbeat(*msg);
            } else if (msg->msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
                mavlink_local_position_ned_t p{};
                mavlink_msg_local_position_ned_decode(&(*msg), &p);
                std::lock_guard<std::mutex> lk(_lock);
                pos_x = static_cast<double>(p.x);
                pos_y = static_cast<double>(p.y);
                alt_m = -static_cast<double>(p.z);
                vz_mps = -static_cast<double>(p.vz);
                alt_source = "LOCAL_POSITION_NED";
            } else if (msg->msgid == MAVLINK_MSG_ID_STATUSTEXT) {
                std::cout << "  [飞控消息] " << decode_statustext(*msg) << std::endl;
            }
        }

        std::cout << format_str("[警告] %s 等待 COMMAND_ACK 超时（%.1fs）", tag.c_str(), ack_timeout) << std::endl;
        return std::nullopt;
    }

    std::optional<int> set_mode(int main_mode, int sub_mode = 0) {
        using acfly::format_str;

        std::cout << format_str("[切模式] 请求切换飞行模式: main_mode=%d, sub_mode=%d", main_mode, sub_mode)
                  << std::endl;
        return send_command_long(
            MAV_CMD_DO_SET_MODE,
            static_cast<double>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
            static_cast<double>(main_mode),
            static_cast<double>(sub_mode),
            0.0,
            0.0,
            0.0,
            0.0,
            true,
            3.0,
            format_str("DO_SET_MODE(main=%d, sub=%d)", main_mode, sub_mode));
    }

    std::optional<int> arm(bool force = false) {
        std::cout << "[解锁] 发送解锁指令 (ARM) ..." << std::endl;
        return send_command_long(
            MAV_CMD_COMPONENT_ARM_DISARM,
            1.0,
            force ? 21196.0 : 0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            true,
            3.0,
            "ARM");
    }

    std::optional<int> takeoff_command(double altitude_m) {
        using acfly::format_str;

        std::cout << format_str("[起飞] 发送 MAV_CMD_NAV_TAKEOFF，目标高度 = %.2f m ...", altitude_m) << std::endl;
        return send_command_long(
            MAV_CMD_NAV_TAKEOFF,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            altitude_m,
            true,
            3.0,
            format_str("NAV_TAKEOFF(%.1fm)", altitude_m));
    }

    std::optional<int> land_command() {
        std::cout << "[降落] 发送 MAV_CMD_NAV_LAND，开始自动降落 ..." << std::endl;
        return send_command_long(
            MAV_CMD_NAV_LAND,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            true,
            3.0,
            "NAV_LAND");
    }

    void send_local_position_ned(double x, double y, double z) {
        assert(master != nullptr);

        // 仅启用 x, y, z 位置控制，忽略速度、加速度、偏航角与偏航角速度（0x0DF8）
        constexpr uint16_t type_mask = 0x0DF8;

        master->set_position_target_local_ned_send(
            0,
            static_cast<uint8_t>(target_system),
            static_cast<uint8_t>(target_component),
            MAV_FRAME_LOCAL_NED,
            type_mask,
            static_cast<float>(x),
            static_cast<float>(y),
            static_cast<float>(z),
            0.0f,
            0.0f,
            0.0f,
            0.0f,
            0.0f,
            0.0f,
            0.0f,
            0.0f);
    }

    bool wait_landed(double timeout = 45.0) {
        using acfly::format_str;
        using acfly::now_sec;

        std::cout << format_str("[降落] 监测下降过程，等待着陆并自动上锁（超时 %.0fs）...", timeout) << std::endl;
        const double start = now_sec();
        double last_print = 0.0;
        std::optional<double> low_alt_since;

        while (now_sec() - start < timeout) {
            poll_telemetry(0.1);
            const double now = now_sec();
            const auto alt = alt_m;

            if (now - last_print >= 1.0) {
                const std::string alt_str = alt.has_value() ? format_str("%.2f m", *alt) : "未知";
                std::cout << format_str(
                                 "  [降落] t=%4.1fs | 高度: %s | 垂直速度: %+.2f m/s | armed=%s | mode=0x%X",
                                 now - start,
                                 alt_str.c_str(),
                                 vz_mps,
                                 armed ? "True" : "False",
                                 custom_mode)
                          << std::endl;
                last_print = now;
            }

            // 判定 1：开始降落已满 3 秒 + 飞控已自动上锁 + 高度贴近地面（< 0.5m）
            if ((now - start >= 3.0) && (!armed) && (alt.has_value() && *alt < 0.5)) {
                std::cout << format_str("[降落] 飞控已自动上锁，安全着陆（高度 %.2f m）✓", *alt) << std::endl;
                return true;
            }

            // 判定 2：持续 6 秒贴地（< 0.18m）且基本静止（|vz| < 0.12 m/s）并已上锁（兜底保险）
            if (alt.has_value() && *alt < 0.18 && std::fabs(vz_mps) < 0.12) {
                if (!low_alt_since.has_value()) {
                    low_alt_since = now;
                } else if (now - *low_alt_since >= 6.0 && !armed) {
                    std::cout << format_str("[降落] 高度稳定在 %.2f m，判定已着陆 ✓", *alt) << std::endl;
                    return true;
                }
            } else {
                low_alt_since.reset();
            }
        }

        std::cout << "[警告] 降落等待超时，请在仿真界面确认飞机状态。" << std::endl;
        return false;
    }

protected:
    // ---------- 多线程控制工具（与 Python 保护成员命名一致） ----------
    std::atomic<bool> _stop_event{false};
    std::mutex _stop_mutex;
    std::condition_variable _stop_cv;
    std::thread _hb_thread;
    mutable std::mutex _lock;

    void _heartbeat_loop() {
        while (!_stop_event.load()) {
            if (master != nullptr) {
                try {
                    master->heartbeat_send(
                        MAV_TYPE_ONBOARD_CONTROLLER,
                        MAV_AUTOPILOT_INVALID,
                        0,
                        0,
                        MAV_STATE_ACTIVE);
                } catch (...) {
                    // 链路短暂波动时忽略单次发送异常，下一秒继续尝试
                }
            }
            // 等待 1.0 秒；当 close() 通知 _stop_cv 时能立刻被唤醒退出
            std::unique_lock<std::mutex> lk(_stop_mutex);
            _stop_cv.wait_for(lk, std::chrono::milliseconds(1000), [this]() {
                return _stop_event.load();
            });
        }
    }

    void _update_from_heartbeat(const mavlink_message_t& msg) {
        mavlink_heartbeat_t hb{};
        mavlink_msg_heartbeat_decode(&msg, &hb);
        std::lock_guard<std::mutex> lk(_lock);
        base_mode = static_cast<int>(hb.base_mode);
        custom_mode = hb.custom_mode;
        armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
    }
};

// 执行完整的自动起降飞行任务流程（与 Python run_takeoff_and_land 完全对齐）
inline void run_takeoff_and_land(
    AcflyMavlinkController& ctrl,
    double target_alt,
    double hover_sec,
    bool skip_mode) {
    using acfly::format_str;
    using acfly::interruptible_sleep;
    using acfly::now_sec;

    // 记录起飞前的水平坐标 (home_x, home_y)，保证飞机在原地正上方垂直爬升和悬停
    const double home_x = ctrl.pos_x;
    const double home_y = ctrl.pos_y;
    // 转换为 NED 坐标系的 Z 值（向上飞 5 米 -> NED 中 Z = -5.0）
    const double target_z_ned = -std::fabs(target_alt);

    // ---------- 第 1 步：切换至 OFFBOARD 外部控制模式 (0x60000) ----------
    if (!skip_mode) {
        ctrl.set_mode(ACFLY_MAIN_MODE_OFFBOARD);
        interruptible_sleep(0.2);
    }

    // ---------- 第 2 步：解锁电机 (ARM) ----------
    ctrl.arm();
    interruptible_sleep(0.2);

    // ---------- 第 3 步：发送起飞指令 MAV_CMD_NAV_TAKEOFF ----------
    ctrl.takeoff_command(target_alt);

    // ---------- 第 4 步：电机预热与爬升监测（10 Hz 持续喂狗） ----------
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
        std::cout << format_str("[警告] 爬升等待超时（当前高度: %s m），将执行降落。", alt_str.c_str()) << std::endl;
    }

    // ---------- 第 5 步：高空定点悬停（继续以 10 Hz 发送目标位置） ----------
    std::cout << format_str("[悬停] 在 %.1f m 高空悬停 %.1f 秒...", target_alt, hover_sec) << std::endl;
    const double hover_end = now_sec() + hover_sec;
    last_print = 0.0;
    while (now_sec() < hover_end) {
        ctrl.send_local_position_ned(home_x, home_y, target_z_ned);
        ctrl.poll_telemetry(0.1);
        const double now = now_sec();
        if (now - last_print >= 1.0) {
            const std::string alt_str = ctrl.alt_m.has_value() ? format_str("%.2f m", *ctrl.alt_m) : "未知";
            std::cout << format_str(
                             "  [悬停] 高度: %s | 垂直速度: %+.2f m/s | 剩余: %.1fs",
                             alt_str.c_str(),
                             ctrl.vz_mps,
                             std::max(0.0, hover_end - now))
                      << std::endl;
            last_print = now;
        }
    }

    // ---------- 第 6 步：停止位置推流并发送自动降落指令 MAV_CMD_NAV_LAND ----------
    ctrl.land_command();
    ctrl.wait_landed(45.0);
}
