#pragma once

#include <acfly/mavlink.h>

#include <atomic>
#include <cstdint>
#include <deque>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

namespace acfly {

// 与 Python KeyboardInterrupt 对应的异常类型，用于 Ctrl+C 触发紧急降落流程
class KeyboardInterrupt : public std::runtime_error {
public:
    KeyboardInterrupt() : std::runtime_error("KeyboardInterrupt") {}
};

// 与 Python TimeoutError 对应的异常类型
class TimeoutError : public std::runtime_error {
public:
    explicit TimeoutError(const std::string& msg) : std::runtime_error(msg) {}
};

// 注册 Windows Ctrl+C 控制台处理器，使 Ctrl+C 能够转换为 KeyboardInterrupt 异常
void install_ctrl_c_handler();

// 检查是否收到 Ctrl+C；若已触发则清除标志并抛出 KeyboardInterrupt
void check_interrupt();

// 清除中断标志（用于紧急降落阶段避免再次立即抛出异常）
void clear_interrupt();

// 可被 Ctrl+C 中断的秒级延时（对应 Python time.sleep）
void interruptible_sleep(double seconds);

// 初始化 Windows 控制台 UTF-8 输出，确保中文与符号（✓、°）正常显示
void init_console_utf8();

// 单调递增秒级时间戳（与 Python time.time() 在超时/间隔计时场景语义一致）
double now_sec();

// 角度/弧度换算工具（与 Python math.degrees / math.radians 一致）
double degrees(double rad);
double radians(double deg);

// 格式化浮点数/字符串辅助工具
std::string format_str(const char* fmt, ...);

// 去除首尾空白并解析 STATUSTEXT 文本（供各控制器头文件内联复用）
inline std::string decode_statustext(const mavlink_message_t& msg) {
    mavlink_statustext_t st{};
    mavlink_msg_statustext_decode(&msg, &st);
    const char* begin = st.text;
    const char* end = begin;
    while (end < begin + sizeof(st.text) && *end != '\0') {
        ++end;
    }
    std::string s(begin, end);
    const auto first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return "";
    }
    const auto last = s.find_last_not_of(" \t\r\n");
    return s.substr(first, last - first + 1);
}

// 底层 MAVLink 2.0 通信链路封装（对应 pymavlink 的 mavutil.mavfile / mavutil.mavlink_connection）
// 支持：
//   - TCP 客户端：tcp:127.0.0.1:9010（支持断线自动重连）
//   - UDP 监听/发送：udpin:0.0.0.0:14550、udpout:127.0.0.1:14550、udp:127.0.0.1:14550
//   - Windows 串口：COM6 或 \\.\COM6（使用指定 baud 波特率）
class MavlinkConnection {
public:
    MavlinkConnection(
        const std::string& connect_str,
        int baud = 115200,
        int source_system = 255,
        int source_component = 190,
        bool autoreconnect = true);

    ~MavlinkConnection();

    MavlinkConnection(const MavlinkConnection&) = delete;
    MavlinkConnection& operator=(const MavlinkConnection&) = delete;

    // 关闭底层套接字或串口句柄
    void close();

    // 阻塞等待飞控发来的第一个 HEARTBEAT 心跳包，并自动更新 target_system / target_component
    std::optional<mavlink_message_t> wait_heartbeat(double timeout = 15.0);

    // 在指定 timeout（秒）内接收第一条匹配 msgids 的 MAVLink 消息
    // 若 msgids 为空，则匹配任意有效消息；超时返回 std::nullopt
    std::optional<mavlink_message_t> recv_match(
        std::initializer_list<uint32_t> msgids,
        bool blocking = true,
        double timeout = 0.05);

    // 发送 MAVLink 2.0 HEARTBEAT（线程安全，供后台心跳线程调用）
    void heartbeat_send(
        uint8_t type,
        uint8_t autopilot,
        uint8_t base_mode,
        uint32_t custom_mode,
        uint8_t system_status);

    // 发送 MAVLink 2.0 COMMAND_LONG（消息号 76）
    void command_long_send(
        uint8_t target_system,
        uint8_t target_component,
        uint16_t command,
        uint8_t confirmation,
        float param1,
        float param2,
        float param3,
        float param4,
        float param5,
        float param6,
        float param7);

    // 发送 MAVLink 2.0 SET_POSITION_TARGET_LOCAL_NED（消息号 84）
    void set_position_target_local_ned_send(
        uint32_t time_boot_ms,
        uint8_t target_system,
        uint8_t target_component,
        uint8_t coordinate_frame,
        uint16_t type_mask,
        float x,
        float y,
        float z,
        float vx,
        float vy,
        float vz,
        float afx,
        float afy,
        float afz,
        float yaw,
        float yaw_rate);

    // 与 pymavlink mavfile.target_system / target_component 命名对齐
    int target_system = 0;
    int target_component = 0;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    void send_message(const mavlink_message_t& msg);
};

}  // namespace acfly
