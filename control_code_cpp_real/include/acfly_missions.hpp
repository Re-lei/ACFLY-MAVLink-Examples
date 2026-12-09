#pragma once
/**
 * ACFly 实机飞行任务函数与 CLI 参数层
 * ====================================
 * 通过顺序调用 acfly_flight.hpp 中封装好的原子飞行功能函数，实现全部实机任务：
 *   1. run_telemetry_check()      : 拆桨遥测诊断（只读监看）
 *   2. run_takeoff_land_mission() : 自动起飞 -> 悬停 -> AUTO.LAND 降落
 *   3. run_forward_1m_mission()   : 自动起飞 -> 沿机头平滑前飞 1m -> AUTO.LAND 降落
 *   4. run_square_mission()       : 自动起飞 -> 正方形平移 / 正方形机头转向 -> AUTO.LAND 降落
 *
 * 同时封装统一会话生命周期包装 execute_flight_session()、公共命令行解析与各任务 CLI 入口，
 * 供主控程序 src/main_controller.cpp 与 example/ 下 5 个独立示例共同复用。
 */

#include "acfly_flight.hpp"

#include <functional>
#include <string>
#include <vector>

// ==================== 任务参数结构体 ====================
// 拆桨遥测诊断参数
struct TelemetryCheckParams {
    double duration_s = 0.0;  // 持续监测时长（秒）；0 表示一直运行直到按 Ctrl+C
};

// 自动起降任务参数（起飞 -> 悬停 -> 降落）
struct TakeoffLandMissionParams {
    double alt_m = kDefaultIndoorAltM;  // 目标相对起飞高度（m）
    double hover_sec = 3.0;             // 起飞到位后的悬停时间（s）
    double takeoff_timeout_s = 30.0;    // 起飞双收敛超时上限（s）
    FlightControlConfig flight;         // 底层 50Hz 控制与安全守卫参数
};

// 沿机头前飞 1m 任务参数（起飞 -> 相对航点 -> 降落；全程 0x0DF8 飞控原生锁航向）
struct ForwardMissionParams {
    double alt_m = kDefaultIndoorAltM;  // 目标相对起飞高度（m）
    double forward_m = 1.0;             // 相对初始机头前飞距离（m）
    double left_m = 0.0;                // 相对初始机头左移距离（m，右移为负）
    double up_m = 0.0;                  // 相对起飞悬停高度附加爬升（m）
    double speed_mps = 0.30;            // 平滑位置航点最大巡航速度（m/s）
    double takeoff_timeout_s = 30.0;    // 起飞双收敛超时上限（s）
    double waypoint_timeout_s = 25.0;   // 航点到达超时上限（s）
    FlightControlConfig flight;         // 底层 50Hz 控制与安全守卫参数
};

// 正方形航线任务参数（支持平移与机头转向两种模式；直飞使用 0x0DF8，转向使用 0x05F8 闭环角速度）
struct SquareMissionParams {
    double alt_m = kDefaultIndoorAltM;     // 起飞与巡航相对高度（m，默认 1.0）
    double side_m = kDefaultIndoorSideM;   // 正方形边长（m，默认 1.0）
    std::string square_dir = "right";      // 方框绕行方向："right"=顺时针右转；"left"=逆时针左转
    double speed_mps = 0.30;               // 平滑位置航点最大巡航速度（m/s）
    double hover_sec = 0.0;                // 起飞到位后及降落前额外稳机时间（s，默认 0.0）
    double corner_hover_sec = 0.0;         // 拐点额外稳机时间（s，默认 0.0）
    double yaw_tol_deg = 5.0;              // 转向模式下拐点对准容差（°）
    double max_yaw_rate_radps = 0.45;      // 拐点 0x05F8 闭环原地转向最大角速度（rad/s，默认 0.45 ≈ 25.8°/s）
    bool final_turn = true;                // 回到原点 P0 后是否执行第 4 次转向回正初始航向（默认 true）
    double max_yaw_overshoot_deg = 0.0;    // 可选转向过超保护阈值（°，默认 0.0 关闭）
    double takeoff_timeout_s = 30.0;       // 起飞超时上限（s）
    double leg_timeout_s = 25.0;           // 单条边飞行超时上限（s）
    double rotate_timeout_s = 15.0;        // 单个拐点原地转向超时上限（s，默认 15.0）
    bool enable_yaw_align = false;         // false=任务1平移不转向；true=任务2顶点 0x05F8 原地转向 + 直飞 0x0DF8 锁航向
    FlightControlConfig flight;            // 底层 50Hz 控制与安全守卫参数
};

// 正方形单条航段描述（使用相对起飞系累计终点坐标）
struct SquareLegSpec {
    std::string name;              // 航段显示名称（用于终端日志）
    double forward_m = 0.0;        // 航段终点相对前向坐标（m）
    double left_m = 0.0;           // 航段终点相对左向坐标（m，右侧为负）
    double up_m = 0.0;             // 航段终点相对高度偏移（m）
    double yaw_offset_deg = 0.0;   // 转向模式下本段直飞时对应的机头相对偏移角（°，仅用于航线日志显示）
    double turn_after_deg = 0.0;   // 转向模式下抵达本段终点后要原地转向的目标相对偏移角（°）
};

// 命令行解析后的公共链路与日志配置
struct CommonLinkCli {
    std::string connect = acfly::kDefaultRealConnect;  // 串口路径或 TCP/UDP 地址
    int baud = acfly::kDefaultRealBaud;                // 串口波特率
    std::string cmd_frame = "acfly-yaw-comp";          // 指令坐标系模式名称（用于启动横幅显示）
    RealFlightConfig vehicle_cfg;                      // OFFBOARD 模式匹配与 CSV 日志配置
};

// ==================== 参数校验与航线规划辅助函数 ====================
// 校验起降任务参数（高度下限、软围栏上限、悬停时长、爬升速度安全区间），非法时抛出 invalid_argument
void validate_takeoff_land_params(const TakeoffLandMissionParams& p);
// 校验正方形任务参数（含对角线最远点 sqrt(2)*side 与软围栏半径检查），非法时抛出 invalid_argument
void validate_square_mission_params(const SquareMissionParams& p);
// 构造任务 2（机头转向正方形）的默认参数结构体
SquareMissionParams make_yaw_square_default_params();
// 生成正方形 4 条航段（square_dir="right" 顺时针右转，或 "left" 逆时针左转）
std::vector<SquareLegSpec> build_square_legs(double side_m, const std::string& square_dir = "right");
// 起飞到位并锁存相对系后，打印全部 4 个目标航点的 NED 绝对坐标供人工核对
void print_planned_square(
    const FlightActionRunner& flight,
    const std::vector<SquareLegSpec>& legs,
    double side_m,
    bool enable_yaw_align);

// ==================== 任务函数（由主控代码或自定义任务调用） ====================
// 拆桨只读遥测诊断循环（每 0.5s 打印模式、解锁状态、位置/姿态频率与电池电压）
int run_telemetry_check(AcflyMavlinkController& ctrl, const TelemetryCheckParams& params);
// 执行自动起降完整流程：待命解锁 -> 起飞 -> 悬停 -> AUTO.LAND 降落
int run_takeoff_land_mission(FlightActionRunner& flight, const TakeoffLandMissionParams& params);
// 执行沿机头前飞 1m 完整流程：待命解锁 -> 起飞 -> 相对系平滑航点 -> AUTO.LAND 降落
int run_forward_1m_mission(FlightActionRunner& flight, const ForwardMissionParams& params);
// 执行正方形航线完整流程（平移或机头转向）：待命解锁 -> 起飞 -> 4 段 0x0DF8 直飞（转向模式顶点 0x05F8 原地转向+回正）-> AUTO.LAND
int run_square_mission(FlightActionRunner& flight, const SquareMissionParams& params);

// 统一飞行会话生命周期包装：连接 -> 开启日志 -> 打印横幅 -> 执行任务函数 -> Ctrl+C/异常紧急降落 -> 关闭连接
int execute_flight_session(
    const std::string& connect_str,
    int baud,
    const RealFlightConfig& vehicle_cfg,
    const FlightControlConfig& flight_cfg,
    const std::string& log_tag,
    const std::string& banner_line1,
    const std::string& banner_line2,
    const std::function<int(FlightActionRunner&)>& mission_fn);

// ==================== 公共命令行解析与各任务 CLI 入口 ====================
// 匹配 --opt value 或 --opt=value 形式的带值参数，匹配成功返回 true 并写入 out_value
bool match_value_option(
    int& i,
    int argc,
    char* argv[],
    const std::string& opt_name,
    std::string& out_value);

// 解析公共链路与日志参数（--connect / --baud / --offboard-mode / --log-dir / --no-log）
bool parse_common_link_option(
    int& i,
    int argc,
    char* argv[],
    CommonLinkCli& out,
    bool allow_log_options = true);

// 解析公共飞行控制与安全守卫参数（包含 parse_common_link_option 全部选项）
bool parse_common_flight_option(
    int& i,
    int argc,
    char* argv[],
    CommonLinkCli& link,
    FlightControlConfig& flight);

// 5 个任务的完整 CLI 运行入口（供 main_controller.cpp 与 example/ 示例直接调用）
int run_telemetry_check_cli(int argc, char* argv[]);
int run_takeoff_land_cli(int argc, char* argv[]);
int run_forward_1m_cli(int argc, char* argv[]);
int run_square_flight_cli(int argc, char* argv[]);
int run_square_flight_yaw_cli(int argc, char* argv[]);
