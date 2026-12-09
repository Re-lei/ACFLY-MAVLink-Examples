#pragma once

#include <acfly/mavlink.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>

namespace acfly {

// 实机默认连接配置（RK3566 Linux UART0 -> ACFly 飞控，921600 bps）
inline constexpr const char* kDefaultRealConnect = "/dev/ttyS0";
inline constexpr int kDefaultRealBaud = 921600;

// 检测到 Ctrl+C 或 SIGTERM 中断信号时抛出的异常（触发受控紧急降落）
class KeyboardInterrupt : public std::runtime_error {
public:
    KeyboardInterrupt() : std::runtime_error("KeyboardInterrupt") {}
};

// 通信或等待超时异常
class TimeoutError : public std::runtime_error {
public:
    explicit TimeoutError(const std::string& msg) : std::runtime_error(msg) {}
};

// 检测到飞手通过遥控器切出 OFFBOARD 接管飞机时抛出的异常
// 注意：捕获此异常后程序必须立即停止下发任何控制/降落指令，绝不与飞手抢控！
class PilotTakeover : public std::runtime_error {
public:
    explicit PilotTakeover(const std::string& msg) : std::runtime_error(msg) {}
};

// 触发实机安全保护（软电子围栏、心跳断链、MicoVio 定位超时或异常）时抛出的异常
class SafetyAbort : public std::runtime_error {
public:
    explicit SafetyAbort(const std::string& msg) : std::runtime_error(msg) {}
};

// 注册中断信号处理器（Linux: SIGINT/SIGTERM；Windows: ConsoleCtrlHandler）
void install_ctrl_c_handler();

// 检查是否收到中断信号；若已触发则清除标志并抛出 KeyboardInterrupt
void check_interrupt();

// 清除中断标志（用于紧急降落阶段避免再次立即抛出异常）
void clear_interrupt();

// 可被中断信号打断的秒级延时
void interruptible_sleep(double seconds);

// 初始化控制台 UTF-8 输出（Linux 默认 UTF-8 为空操作，Windows 设置 CP_UTF8）
void init_console_utf8();

// 单调递增秒级时间戳（用于超时、控制周期与看门狗计时）
double now_sec();

// 返回本地时间字符串（YYYYMMDD_HHMMSS），用于命名飞行日志文件
std::string current_timestamp_compact();

// 角度/弧度换算工具
double degrees(double rad);
double radians(double deg);

// 格式化字符串辅助工具
std::string format_str(const char* fmt, ...);

// ==================== 统一终端日志输出工具 ====================
// 统一风格（线程安全；交互终端自动启用 ANSI 配色，重定向到文件自动去除颜色码）：
//   [HH:MM:SS.mmm] [INFO]  普通信息
//   [HH:MM:SS.mmm] [STAGE] 阶段切换提示（每进入一个阶段单独打一条）
//   [HH:MM:SS.mmm] [STATE] 常态化必需状态日志（飞行全程统一固定字段模板）
//   [HH:MM:SS.mmm] [OK]    阶段完成确认
//   [HH:MM:SS.mmm] [WARN]  安全警告 / 触发自动降落 / 中断提示
//   [HH:MM:SS.mmm] [ERROR] 中止 / 异常 / 参数错误
enum class LogLevel { Info, Stage, State, Ok, Warn, Error };

void log_msg(LogLevel level, const std::string& message);

inline void log_info(const std::string& msg) { log_msg(LogLevel::Info, msg); }
inline void log_stage(const std::string& msg) { log_msg(LogLevel::Stage, msg); }
inline void log_state(const std::string& msg) { log_msg(LogLevel::State, msg); }
inline void log_ok(const std::string& msg) { log_msg(LogLevel::Ok, msg); }
inline void log_warn(const std::string& msg) { log_msg(LogLevel::Warn, msg); }
inline void log_error(const std::string& msg) { log_msg(LogLevel::Error, msg); }

// 去除首尾空白并解析 STATUSTEXT 文本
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

// 底层 MAVLink 2.0 通信链路封装（面向 RK3566 Linux 实机，同时兼容 Windows）
// 支持：
//   - Linux 串口：/dev/ttyS0、/dev/ttyUSB0、/dev/ttyACM0（支持 921600 等高波特率）
//   - Windows 串口：COM6 或 \\.\COM6
//   - TCP 客户端：tcp:127.0.0.1:9010（支持断线重连）
//   - UDP 监听/发送：udpin:0.0.0.0:14550、udpout:127.0.0.1:14550、udp:127.0.0.1:14550
class MavlinkConnection {
public:
    MavlinkConnection(
        const std::string& connect_str,
        int baud = kDefaultRealBaud,
        int source_system = 255,
        int source_component = 190,
        bool autoreconnect = true);

    ~MavlinkConnection();

    MavlinkConnection(const MavlinkConnection&) = delete;
    MavlinkConnection& operator=(const MavlinkConnection&) = delete;

    // 关闭底层串口或套接字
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

    int target_system = 0;
    int target_component = 0;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    void send_message(const mavlink_message_t& msg);
};

}  // namespace acfly

// ==================== ACFly / PX4 兼容模式常量 ====================
constexpr int ACFLY_MAIN_MODE_MANUAL = 1;
constexpr int ACFLY_MAIN_MODE_ALTCTL = 2;
constexpr int ACFLY_MAIN_MODE_POSCTL = 3;    // 定点模式 (custom_mode = 0x30000)
constexpr int ACFLY_MAIN_MODE_AUTO = 4;      // 自动模式 (custom_mode = 0x40000)
constexpr int ACFLY_MAIN_MODE_OFFBOARD = 6;  // OFFBOARD 外部控制模式 (custom_mode = 0x60000)
constexpr int ACFLY_SUB_MODE_AUTO_LAND = 6;  // AUTO.LAND 子模式 (custom_mode = 0x06040000)

// ==================== 室内实机默认参数常量 ====================
inline constexpr double kDefaultIndoorAltM = 1.0;          // 默认室内起飞与巡航相对高度（米）
inline constexpr double kDefaultIndoorSideM = 1.0;         // 默认正方形航线边长（米）
inline constexpr double kDefaultIndoorMaxAltM = 2.5;       // 室内软电子围栏：最大允许相对高度（米）
inline constexpr double kDefaultIndoorMaxRadiusM = 3.0;    // 室内软电子围栏：最大允许水平半径（米）
inline constexpr double kDefaultIndoorMaxXyDriftM = 0.8;   // 水平偏线/漂移自动降落触发阈值（米）
inline constexpr double kDefaultIndoorClimbSpeedMps = 0.35;// 锁 XY 斜坡起飞默认爬升速度（米/秒）

// ==================== 数学与几何工具函数 ====================
// 将任意弧度角归一化到 (-pi, +pi] 区间（即 -180° ~ +180°）
inline double wrap_pi(double angle_rad) {
    return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

// 计算从 current_rad 转到 target_rad 的最短有符号角度差（弧度，范围 -pi ~ +pi）
inline double angle_diff(double target_rad, double current_rad) {
    return wrap_pi(target_rad - current_rad);
}

// 计算点 (px, py) 到线段 (ax, ay) -> (bx, by) 的最短水平距离（用于航段横偏与过冲保护）
inline double point_to_segment_dist_xy(
    double px,
    double py,
    double ax,
    double ay,
    double bx,
    double by) {
    const double abx = bx - ax;
    const double aby = by - ay;
    const double len_sq = abx * abx + aby * aby;
    if (len_sq <= 1e-9) {
        return std::hypot(px - bx, py - by);
    }
    const double u = std::clamp(((px - ax) * abx + (py - ay) * aby) / len_sq, 0.0, 1.0);
    const double cx = ax + u * abx;
    const double cy = ay + u * aby;
    return std::hypot(px - cx, py - cy);
}

// 从 PX4/ACFly 兼容的 32 位 custom_mode 中提取主模式号（第 16~23 位）
inline int extract_main_mode(uint32_t custom_mode) {
    return static_cast<int>((custom_mode >> 16) & 0xFFu);
}

// 从 PX4/ACFly 兼容的 32 位 custom_mode 中提取子模式号（第 24~31 位）
inline int extract_sub_mode(uint32_t custom_mode) {
    return static_cast<int>((custom_mode >> 24) & 0xFFu);
}

// ==================== SET_POSITION_TARGET_LOCAL_NED 位掩码常量 ====================
// 0x0DF8：纯位置控制（忽略速度/加速度/偏航/偏航角速率，由飞控原生锁航向）
constexpr uint16_t TYPE_MASK_POS_ONLY =
    POSITION_TARGET_TYPEMASK_VX_IGNORE |
    POSITION_TARGET_TYPEMASK_VY_IGNORE |
    POSITION_TARGET_TYPEMASK_VZ_IGNORE |
    POSITION_TARGET_TYPEMASK_AX_IGNORE |
    POSITION_TARGET_TYPEMASK_AY_IGNORE |
    POSITION_TARGET_TYPEMASK_AZ_IGNORE |
    POSITION_TARGET_TYPEMASK_YAW_IGNORE |
    POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;

// 0x05F8：位置 + 偏航角速度控制（忽略速度/加速度/绝对偏航角；用于锁点原地平滑转向）
constexpr uint16_t TYPE_MASK_POS_YAWRATE =
    POSITION_TARGET_TYPEMASK_VX_IGNORE |
    POSITION_TARGET_TYPEMASK_VY_IGNORE |
    POSITION_TARGET_TYPEMASK_VZ_IGNORE |
    POSITION_TARGET_TYPEMASK_AX_IGNORE |
    POSITION_TARGET_TYPEMASK_AY_IGNORE |
    POSITION_TARGET_TYPEMASK_AZ_IGNORE |
    POSITION_TARGET_TYPEMASK_YAW_IGNORE;

// 0x0DC3：水平速度 + 高度位置 + 垂直速度前馈（飞控原生锁航向）
constexpr uint16_t TYPE_MASK_VELXY_POSZ =
    POSITION_TARGET_TYPEMASK_X_IGNORE |
    POSITION_TARGET_TYPEMASK_Y_IGNORE |
    POSITION_TARGET_TYPEMASK_AX_IGNORE |
    POSITION_TARGET_TYPEMASK_AY_IGNORE |
    POSITION_TARGET_TYPEMASK_AZ_IGNORE |
    POSITION_TARGET_TYPEMASK_YAW_IGNORE |
    POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;

// 0x0DC7：纯速度控制 + 飞控原生锁航向（用于地面待命与解锁等待期间预热 OFFBOARD）
constexpr uint16_t TYPE_MASK_VEL_ONLY =
    POSITION_TARGET_TYPEMASK_X_IGNORE |
    POSITION_TARGET_TYPEMASK_Y_IGNORE |
    POSITION_TARGET_TYPEMASK_Z_IGNORE |
    POSITION_TARGET_TYPEMASK_AX_IGNORE |
    POSITION_TARGET_TYPEMASK_AY_IGNORE |
    POSITION_TARGET_TYPEMASK_AZ_IGNORE |
    POSITION_TARGET_TYPEMASK_YAW_IGNORE |
    POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;

inline const std::unordered_map<int, std::string> MAV_RESULT_TEXT = {
    {0, "ACCEPTED (已接受)"},
    {1, "TEMPORARILY_REJECTED (暂时拒绝)"},
    {2, "DENIED (拒绝)"},
    {3, "UNSUPPORTED (不支持)"},
    {4, "FAILED (执行失败)"},
    {5, "IN_PROGRESS (执行中)"},
    {6, "CANCELLED (已取消)"},
};

// ==================== 实机连接与日志配置 ====================
struct RealFlightConfig {
    // OFFBOARD 模式判定：默认按 main_mode == 6 匹配；
    // 若 offboard_custom_mode_exact != 0，则按完整的 32 位 custom_mode 精确匹配（如 0x60000）
    int offboard_main_mode = ACFLY_MAIN_MODE_OFFBOARD;
    uint32_t offboard_custom_mode_exact = 0;

    // 本地 CSV 飞行遥测日志开关与保存目录
    bool enable_log = true;
    std::string log_dir = "logs";
};

/**
 * 面向 RK3566 室内实机的 ACFly MAVLink 2.0 飞行器通信与遥测封装类。
 */
class AcflyMavlinkController {
public:
    explicit AcflyMavlinkController(
        const std::string& connect_str_in = acfly::kDefaultRealConnect,
        int baud_in = acfly::kDefaultRealBaud,
        RealFlightConfig cfg = {},
        int sysid = 255,
        int compid = 190);

    virtual ~AcflyMavlinkController();

    AcflyMavlinkController(const AcflyMavlinkController&) = delete;
    AcflyMavlinkController& operator=(const AcflyMavlinkController&) = delete;

    // ---------- 连接与配置 ----------
    std::string connect_str;
    int baud;
    RealFlightConfig config;
    int source_system;
    int source_component;

    std::unique_ptr<acfly::MavlinkConnection> master;
    int target_system = 1;
    int target_component = 1;

    // ---------- 实时遥测状态 ----------
    bool armed = false;
    int base_mode = 0;
    uint32_t custom_mode = 0;
    double last_heartbeat_sec = 0.0;
    uint64_t heartbeat_count = 0;

    bool has_local_pos = false;
    double pos_x = 0.0;
    double pos_y = 0.0;
    double pos_z = 0.0;  // NED 坐标，向上为负
    double vx_mps = 0.0;
    double vy_mps = 0.0;
    double vz_mps = 0.0;  // 向上速度为正（取 -p.vz）
    double last_local_pos_sec = 0.0;
    uint64_t local_pos_count = 0;

    bool has_attitude = false;
    double roll_rad = 0.0;
    double pitch_rad = 0.0;
    std::optional<double> yaw_rad;
    double last_attitude_sec = 0.0;
    uint64_t attitude_count = 0;

    std::optional<double> battery_voltage_v;
    std::optional<int> battery_remaining_pct;

    bool has_acfly_sys_status = false;
    uint16_t acfly_mode_code = 0;
    uint16_t acfly_mode_code_reason = 0;
    uint32_t acfly_pos_aflags = 0;
    uint32_t acfly_pos_cflags = 0;
    double last_acfly_sys_status_sec = 0.0;

    std::string last_statustext;

    // ---------- 起飞基准点（由起飞阶段锁存同步） ----------
    bool home_locked = false;
    double home_x = 0.0;
    double home_y = 0.0;
    double home_z = 0.0;
    double home_yaw = 0.0;

    // ---------- 状态查询 ----------
    // 判断飞控当前是否处于 OFFBOARD 外部控制模式
    bool is_offboard_mode() const;
    // 判断飞控当前是否处于 AUTO.LAND / FORCE_LAND 自动降落模式
    bool is_auto_land_mode() const;
    // 判断飞控是否已切回人工控制（手动/定高/定点，或 ACFly 扩展状态上报 RC_TAKEOVER）
    bool is_pilot_takeover_mode(double since_sec = 0.0) const;
    // 获取相对起飞点高度（向上为正，单位：米；未锁定 Home 时退化为 -pos_z）
    std::optional<double> relative_alt_m() const;
    // 获取当前位置距起飞点 Home 的水平欧氏距离（单位：米）
    double horizontal_dist_from_home() const;

    // ---------- CSV 飞行日志 ----------
    // 创建并打开带时间戳的 CSV 飞行遥测日志文件（写入表头）
    void start_csv_log(const std::string& mission_tag);
    // 追加写入一行实时遥测与当前目标指令记录（每 1 秒自动 flush 一次）
    void log_row(
        const std::string& phase,
        std::optional<double> tgt_x = std::nullopt,
        std::optional<double> tgt_y = std::nullopt,
        std::optional<double> tgt_z = std::nullopt,
        std::optional<double> tgt_yaw_rad = std::nullopt);

    // ---------- 连接与遥测 ----------
    // 打开底层链路、启动 1Hz 机载计算机心跳线程，并等待飞控首个 HEARTBEAT
    void connect(double timeout = 15.0);
    // 停止心跳线程、关闭底层通信端口并落盘关闭 CSV 日志文件
    void close();
    // 若尚未收到位置或姿态流，主动请求飞控以 20Hz 下发 LOCAL_POSITION_NED / ATTITUDE
    void ensure_telemetry_streams();
    // 在 duration 秒内轮询接收并解码所有关心的遥测消息，刷新本类状态缓存
    virtual void poll_telemetry(double duration = 0.05);

    // ---------- MAVLink 指令与底层控制帧发送 ----------
    // 发送 MAVLink COMMAND_LONG (76)，可选阻塞等待匹配的 COMMAND_ACK 回执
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
        const std::string& label = "");

    // 发送纯位置控制帧（0x0DF8，忽略偏航，由飞控原生锁航向）
    void send_local_position_ned(double x, double y, double z);
    // 发送位置 + 偏航角速度控制帧（0x05F8，锁点原地平滑转向，正值=右转/顺时针）
    void send_local_position_ned_yawrate(double x, double y, double z, double yaw_rate_radps);
    // 发送水平速度 + 高度位置控制帧（0x0DC3，飞控原生锁航向）
    void send_local_velxy_posz_ned(double vx, double vy, double z_ned, double vz_ned = 0.0);
    // 发送纯速度控制帧（0x0DC7，飞控原生锁航向；用于地面待命预热 OFFBOARD）
    void send_local_velocity_ned_lock_yaw(double vx, double vy, double vz);

    // 通过 MAV_CMD_DO_SET_MODE 切换 ACFly/PX4 兼容模式
    std::optional<int> set_custom_mode(
        int main_mode,
        int sub_mode = 0,
        bool wait_ack = false,
        double ack_timeout = 3.0,
        const std::string& label = "");

    // 请求飞控切入 AUTO.LAND 自动降落模式
    std::optional<int> set_auto_land_mode(bool wait_ack = false);
    // 发送解锁/上锁指令（实机严禁将 force 设为 true）
    std::optional<int> send_arm_command(bool arm = true, bool force = false, bool wait_ack = false);
    // 发送 MAV_CMD_NAV_TAKEOFF 起飞指令
    std::optional<int> send_nav_takeoff_command(double altitude_m, bool wait_ack = false);
    // 发送 MAV_CMD_NAV_LAND 降落指令
    std::optional<int> send_nav_land_command(bool wait_ack = false);

protected:
    std::atomic<bool> _stop_event{false};
    std::mutex _stop_mutex;
    std::condition_variable _stop_cv;
    std::thread _hb_thread;
    mutable std::mutex _lock;

    std::ofstream _log_file;
    std::string _log_path;
    double _log_start_sec = 0.0;
    double _log_last_flush_sec = 0.0;
    std::string _pending_log_statustext;
    double _boot_ref_sec = acfly::now_sec();

    uint32_t _time_boot_ms() const;
    void _heartbeat_loop();
    void _update_from_heartbeat(const mavlink_message_t& msg);
    void _handle_telemetry_message(const mavlink_message_t& msg);
};
