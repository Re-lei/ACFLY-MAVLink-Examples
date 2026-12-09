#pragma once
/**
 * ACFly 实机飞行功能函数库（坐标补偿 + 轨迹生成 + 50Hz 安全守卫与原子动作）
 * ==============================================================================
 * 包含：
 *   1. ControlAcflyCpp      : 0x0DC7 / 0x0DF8 / 0x05F8 发送封装 + 固定参考系 R(-yaw_ref) 位置逆补偿
 *   2. SmoothLineTrajectory : 3D 直线梯形加减速轨迹 + 0.35m Leash 牵引绳滞后限距
 *   3. FunctionAcflyCpp     : 单拍起飞、悬停、原地 0x05F8 闭环转向、相对系平滑航点与 AUTO.LAND 降落算法
 *   4. FlightActionRunner   : 50Hz 统一闭环与安全守卫引擎，对外提供顺序可组合的飞行动作函数：
 *                             wait_offboard_and_arm / takeoff / hover_home / hover_rel /
 *                             rotate_at_rel / fly_to_rel / land / emergency_land_on_interrupt
 */

#include "mavlink_link.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <utility>

// ==================== 1. 底层控制封装（0x0DC7 / 0x0DF8 / 0x05F8 + 固定参考系 R(-yaw_ref) 逆补偿） ====================
// ACFly 飞控在 MAV_FRAME_LOCAL_NED 下接收位置指令时，内部会按初始参考航向
// yaw_ref 执行 R(+yaw_ref) 旋转。本类在下发前统一乘以固定参考系逆矩阵 R(-yaw_ref)，
// 从而使任意原点与初始机头朝向下的锁点、直飞和 0x05F8 原地转向都能精确对齐地球 NED 坐标。
class ControlAcflyCpp {
public:
    explicit ControlAcflyCpp(AcflyMavlinkController& mav, bool compensate_acfly_yaw_in = true);

    // 地面未解锁待命预热：发送 0x0DC7 零速 setpoint，满足飞控切入 OFFBOARD 的持续流要求
    void hold_zero_vel_offboard();
    // 锁存本次任务的固定参考系航向零点 yaw_ref（起飞切入任务瞬间调用一次，转向期间不再变化）
    void lock_frame_yaw_ref(double yaw_rad);
    // 清除已锁存的参考系航向零点
    void reset_frame_yaw_ref();
    // 获取当前生效的参考航向（优先返回已锁存的 frame_yaw_ref_，否则退回实时 yaw_rad）
    std::optional<double> effective_frame_yaw_rad() const;

    // 地球 NED (x_ned, y_ned) -> ACFly 实机位置指令坐标（开启补偿时乘以 R(-yaw_ref)）
    std::pair<double, double> ned_to_cmd_xy(double x_ned, double y_ned) const;

    // 发送局部 NED 纯位置控制帧（0x0DF8：固定 R(-yaw_ref) 逆补偿 + 飞控原生锁航向）
    void send_position_ned(double x_ned, double y_ned, double z_ned);

    // 发送局部 NED 锁点 + 偏航角速度控制帧（0x05F8：固定 R(-yaw_ref) 逆补偿 + 正值顺时针右转）
    void send_position_ned_yawrate(
        double x_ned,
        double y_ned,
        double z_ned,
        double yaw_rate_radps);

private:
    AcflyMavlinkController& mav_;
    bool compensate_acfly_yaw_ = true;
    std::optional<double> frame_yaw_ref_;
};

// ==================== 2. 平滑直线轨迹参考生成器（梯形加减速 + Leash 限距） ====================
// 从当前实际位置冷启动（零阶跃），按设定的最大速度与加减速度沿 3D 直线推进参考点；
// 若机身实际位置落后参考点超过 leash_m（默认 0.35m），暂缓推进防止拉扯过冲。
class SmoothLineTrajectory {
public:
    explicit SmoothLineTrajectory(
        double speed_mps_in = 0.30,
        double accel_mps2_in = 0.40,
        double decel_mps2_in = 0.40,
        double leash_m_in = 0.35);

    double speed_mps = 0.30;   // 航段最大巡航速度（m/s）
    double accel_mps2 = 0.40;  // 起步加速上限（m/s^2）
    double decel_mps2 = 0.40;  // 末端减速刹车加速度（m/s^2）
    double leash_m = 0.35;     // 牵引绳限距：机身滞后参考点超过此值时暂停前推（m）

    bool active = false;       // 轨迹是否已启动
    bool done = false;         // 参考点是否已推进至终点
    double start_x = 0.0;
    double start_y = 0.0;
    double start_z = 0.0;
    double tgt_x = 0.0;
    double tgt_y = 0.0;
    double tgt_z = 0.0;
    double seg_len = 0.0;      // 本段直线总长度（m）
    double ux = 0.0;           // 直线单位方向向量 (ux, uy, uz)
    double uy = 0.0;
    double uz = 0.0;

    double s = 0.0;            // 沿直线已推进弧长（m）
    double sdot = 0.0;         // 当前参考点推进速度（m/s）
    double ref_x = 0.0;        // 当前时刻下发的参考位置 NED
    double ref_y = 0.0;
    double ref_z = 0.0;
    double last_time = 0.0;

    // 重置轨迹状态（切换下一航段前调用）
    void reset();
    // 以当前位置 (cur_x, cur_y, cur_z) 为起点、目标 (tx, ty, tz) 为终点初始化直线轨迹
    void start(
        double cur_x,
        double cur_y,
        double cur_z,
        double tx,
        double ty,
        double tz,
        double now);
    // 推进一拍轨迹并输出当前参考点 (out_x, out_y, out_z)；参考点抵达终点时返回 true
    bool step(
        double cur_x,
        double cur_y,
        double cur_z,
        double now,
        double& out_x,
        double& out_y,
        double& out_z);
};

// ==================== 3. 单拍飞行功能模块（起飞 / 悬停 / 转向 / 平滑位置航点 / AUTO.LAND） ====================
// 封装各飞行阶段的单拍（无内部阻塞循环）状态更新与控制指令下发，由 FlightActionRunner 在 50Hz 循环中驱动。
// 相对起飞系约定：forward > 0 沿初始机头向前，left > 0 向左（右飞为负），up > 0 向上（NED 中 Z 减小）。
class FunctionAcflyCpp {
public:
    FunctionAcflyCpp(
        AcflyMavlinkController& mav,
        ControlAcflyCpp& control,
        double climb_speed_mps_in = 0.35,
        bool use_nav_takeoff_in = true,
        double pos_tol_m_in = 0.20,
        double alt_tol_m_in = 0.20,
        double arrive_vel_mps_in = 0.20,
        double settle_s_in = 0.50);

    // 起飞瞬间锁存的地面 Home 基准（NED）
    bool home_valid = false;
    double home_x = 0.0;
    double home_y = 0.0;
    double home_z_ned = 0.0;

    // 相对航线参考系原点与参考机头朝向（通常锁存在 Home 正上方巡航高度处）
    bool rel_frame_valid = false;
    double rel_frame_x = 0.0;
    double rel_frame_y = 0.0;
    double rel_frame_z_ned = 0.0;
    double rel_frame_yaw_rad = 0.0;

    // 当前活跃航段的起终点（供偏线保护计算点到线段距离）
    double wp_start_x = 0.0;
    double wp_start_y = 0.0;
    double wp_tgt_x = 0.0;
    double wp_tgt_y = 0.0;
    double wp_tgt_z_ned = 0.0;

    // 降落阶段异常说明（非空时表示降落被飞手接管等原因中止）
    std::optional<std::string> landing_error;

    // 最近一拍实际下发的目标位置与目标偏航（供 CSV 日志记录）
    std::optional<double> last_tgt_x;
    std::optional<double> last_tgt_y;
    std::optional<double> last_tgt_z_ned;
    std::optional<double> last_tgt_yaw_rad;

    bool traj_active() const { return traj_.active; }

    // 切换下一航段前重置轨迹生成器与到达稳态计时器
    void reset_waypoint_state();
    // 进入原地转向阶段前重置转向状态与稳态计时器
    void reset_rotate_state();
    // 新任务开始时清零起飞、相对系、轨迹与降落的全部内部状态
    void reset_mission_state();

    // 将相对起飞系偏移 (forward, left, up) 换算为地球局部 NED 绝对坐标
    void compute_rel_target_ned(
        double forward,
        double left,
        double up,
        double& out_x,
        double& out_y,
        double& out_z_ned) const;

    // 发送单拍定点悬停指令（0x0DF8 飞控原生锁航向，更新 last_tgt_* 供日志记录）
    void send_hold_position_ned(double x_ned, double y_ned, double z_ned);

    // 单拍原地 0x05F8 闭环角速度转向：
    //   - 发送 0x05F8 锁点 XYZ + 基于 ATTITUDE.yaw 的 P 闭环 yaw_rate（Kp=1.2, 死区, 最小蠕动 0.12rad/s）；
    //   - 航向误差 <= yaw_tol_deg 且水平/高度与融合速度 4 项均收敛并持续 settle_s_ 后，
    //     立即补发一帧 0x0DF8 原生锁定新航向并返回 true。
    bool handle_rotate_yaw(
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
        const std::string& label = "转向",
        double max_yaw_rate_radps = 0.45);

    // 地面待命/解锁等待期间持续发送 0x0DC7 零速 setpoint
    void hold_for_offboard();
    // 锁定相对航线参考系原点 (x, y, z_ned) 与参考航向 yaw_rad
    void latch_rel_frame(double x, double y, double z_ned, double yaw_rad);

    // 单拍锁 XY 平滑垂直起飞：离地越过 0.40m 地面效应区后按 climb_speed_mps_ 匀速抬高目标 Z，
    // 若爬升中水平偏离 > pos_tol_m_ 则暂缓抬高优先拉回 Home XY；双收敛并稳态 settle_s_ 返回 true
    bool handle_takeoff_rel(
        double cur_x,
        double cur_y,
        double cur_z_ned,
        double vx,
        double vy,
        double vz_up,
        double height_m,
        double now);

    // 单拍 3D 相对系平滑位置航点（0x0DF8 原生锁航向 + 梯形轨迹 + Leash + 三重收敛迟滞判定），到位稳定返回 true
    bool handle_waypoint_3d_rel_frame(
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
        double now);

    // 单拍 AUTO.LAND 降落处理：在飞控确认切入 AUTO.LAND 前持续锁点悬停并每 2s 请求一次切模式；
    // 兼容 ACFly 触地自动上锁同帧把 custom_mode 切回 0x60000 的行为，触地上锁后返回 true
    bool handle_landing_pub(
        bool odom_fresh,
        double cur_x,
        double cur_y,
        double cur_z_ned,
        double now,
        bool send_nav_land = false);

private:
    AcflyMavlinkController& mav_;
    ControlAcflyCpp& control_;
    double climb_speed_mps_;
    bool use_nav_takeoff_;
    double pos_tol_m_;
    double alt_tol_m_;
    double arrive_vel_mps_;
    double settle_s_;

    bool takeoff_started_ = false;
    bool takeoff_nav_sent_ = false;
    bool takeoff_liftoff_ = false;
    double takeoff_cmd_alt_ = 0.40;
    double takeoff_last_time_ = 0.0;

    std::optional<double> settled_since_;
    SmoothLineTrajectory traj_;

    bool land_confirmed_ = false;
    bool land_pos_latched_ = false;
    double land_x_ = 0.0;
    double land_y_ = 0.0;
    double land_z_ned_ = 0.0;
    double land_request_time_ = 0.0;
    double land_start_sec_ = 0.0;

    bool rotate_started_ = false;
    double rotate_target_yaw_rad_ = 0.0;
    double rotate_delta_deg_ = 0.0;
};

// ==================== 4. 50Hz 原子飞行动作与安全守卫引擎 ====================
// 飞行控制与室内安全守卫共用参数
struct FlightControlConfig {
    double climb_speed_mps = kDefaultIndoorClimbSpeedMps;  // 锁 XY 起飞爬升速率（m/s）
    double pos_tol_m = 0.20;                               // 水平到达收敛容差（m）
    double alt_tol_m = 0.20;                               // 高度到达收敛容差（m）
    double arrive_vel_mps = 0.20;                          // 到达判定最大 3D 融合速度（m/s）
    double settle_s = 0.50;                                // 到位稳态确认持续时间（s）
    double max_xy_drift_m = kDefaultIndoorMaxXyDriftM;     // 水平偏线/漂移保护阈值（m，<=0 关闭）
    double max_alt_m = kDefaultIndoorMaxAltM;              // 室内软电子围栏高度上限（m）
    double max_radius_m = kDefaultIndoorMaxRadiusM;        // 室内软电子围栏水平半径上限（m）
    bool use_nav_takeoff = true;                           // 起飞首拍是否发送 MAV_CMD_NAV_TAKEOFF
    bool send_nav_land = false;                            // 切 AUTO.LAND 时是否同步补发 MAV_CMD_NAV_LAND
    bool compensate_acfly_yaw = true;                      // 是否启用 ACFly 固定参考系 R(-yaw_ref) 逆补偿
    double control_hz = 50.0;                              // 主控制闭环频率（Hz）
};

enum class ActionStatus {
    OK,         // 正常完成本动作，可继续执行下一动作
    SAFE_LAND,  // 触发可降落保护（定位断流、围栏、偏离、超时、转向过超），需无缝转入 AUTO.LAND
    ABORT       // 触发中止（心跳断流、飞手接管、意外上锁、定位跳变、地面意外解锁），严禁抢控
};

/**
 * 50Hz 原子飞行动作执行器：
 * 统一封装心跳/定位看门狗、定位跳变检测、软电子围栏、漂移防抖、飞手接管零抢控、
 * 地面意外解锁下压保护及 CSV 日志记录，使上层任务函数可按顺序直接调用各个飞行动作。
 */
class FlightActionRunner {
public:
    FlightActionRunner(AcflyMavlinkController& mav, const FlightControlConfig& cfg);

    // 1. 地面待命（持续预发 0x0DC7 零速）-> 等待遥控器切入 OFFBOARD 且定位有效 -> 自动解锁；
    //    若待命期间检测到意外解锁，自动触发 z+0.25m 下压保护直至上锁并返回 ABORT
    ActionStatus wait_offboard_and_arm(const std::string& start_banner = "");

    // 2. 锁 XY 斜坡垂直起飞至相对高度 target_alt_m；
    //    latch_rel_frame_after=true 时，起飞收敛后自动以 Home 正上方巡航高度锁存相对航线参考系
    ActionStatus takeoff(
        double target_alt_m,
        double timeout_s = 30.0,
        bool latch_rel_frame_after = true);

    // 3. 在指定局部 NED 坐标悬停 duration_s 秒（0x0DF8 原生锁航向）
    ActionStatus hover_at_ned(
        double x_ned,
        double y_ned,
        double z_ned,
        double duration_s,
        const std::string& label = "悬停",
        const std::string& csv_phase = "HOLD",
        bool log_vertical_speed = false);

    // 4. 在起飞点 Home 正上方相对高度 alt_m 处悬停 duration_s 秒
    ActionStatus hover_home(
        double alt_m,
        double duration_s,
        const std::string& label = "悬停",
        const std::string& csv_phase = "HOVER");

    // 5. 在相对起飞系坐标 (forward_m, left_m, up_m) 处悬停 duration_s 秒（0x0DF8 原生锁航向）
    ActionStatus hover_rel(
        double forward_m,
        double left_m,
        double up_m,
        double duration_s,
        const std::string& label = "悬停",
        const std::string& csv_phase = "HOLD");

    // 6. 在指定 NED 坐标原地 0x05F8 闭环角速度转向至绝对航向 target_yaw_rad（完成后立即发 0x0DF8 锁航向）
    ActionStatus rotate_at_ned(
        double hold_x_ned,
        double hold_y_ned,
        double hold_z_ned,
        double target_yaw_rad,
        double yaw_tol_deg,
        double max_yaw_rate_radps = 0.45,
        double max_yaw_overshoot_deg = 0.0,
        double timeout_s = 15.0,
        const std::string& label = "转向");

    // 7. 在相对起飞系坐标 (forward_m, left_m, up_m) 原地 0x05F8 闭环角速度转向至相对起飞航向偏移角 yaw_offset_deg
    ActionStatus rotate_at_rel(
        double forward_m,
        double left_m,
        double up_m,
        double yaw_offset_deg,
        double yaw_tol_deg,
        double max_yaw_rate_radps = 0.45,
        double max_yaw_overshoot_deg = 0.0,
        double timeout_s = 15.0,
        const std::string& label = "转向");

    // 8. 沿相对起飞系以 0x0DF8 梯形平滑轨迹飞向目标点 (forward_m, left_m, up_m)，全程受偏线保护约束
    ActionStatus fly_to_rel(
        double forward_m,
        double left_m,
        double up_m,
        double speed_mps,
        double timeout_s,
        const std::string& label = "航点",
        const std::string& start_msg = "",
        const std::string& timeout_reason = "");

    // 9. 切入 AUTO.LAND 原地降落并等待触地上锁（返回程序退出码：0=正常着陆，1=异常中止）
    int land(
        const std::string& enter_msg = "",
        const std::string& done_msg = "AUTO.LAND 已触地并自动上锁，任务完成");

    // 10. 统一收尾前置动作的非 OK 返回值：SAFE_LAND 无缝切入 land()；ABORT 立即返回 1 不抢控
    int finish_on_status(ActionStatus status);
    // 11. 收到中断信号或运行异常时的紧急降落保护（仅在已解锁且仍处于 OFFBOARD 时请求 AUTO.LAND）
    void emergency_land_on_interrupt(const std::string& trigger_reason = "收到 Ctrl+C / SIGTERM 中断信号");

    // 状态与只读查询
    AcflyMavlinkController& mav() { return mav_; }
    const AcflyMavlinkController& mav() const { return mav_; }
    const ControlAcflyCpp& control() const { return control_; }
    const FunctionAcflyCpp& func() const { return func_; }
    const FlightControlConfig& config() const { return cfg_; }
    double takeoff_yaw_rad() const { return takeoff_yaw_rad_; }

private:
    // 水平漂移保护的距离参考模式：无 / 距Home / 距定点 / 距当前航段线段
    enum class DriftMode { NONE, HOME, POINT, SEGMENT };

    AcflyMavlinkController& mav_;
    FlightControlConfig cfg_;
    double control_dt_ = 0.02;
    ControlAcflyCpp control_;
    FunctionAcflyCpp func_;

    // 跨动作同拍无缝交接标记：用于 ARMING->TAKEOFF 与 SAFE_LAND->LAND 当拍立即执行，不额外空等 20ms
    bool carry_tick_ = false;
    double carry_tick_start_ = 0.0;
    double carry_now_ = 0.0;

    double takeoff_yaw_rad_ = 0.0;
    bool ground_press_ = false;
    double ground_press_z_ned_ = 0.0;
    double last_arm_req_sec_ = 0.0;
    std::optional<double> drift_exceeded_since_;

    bool odom_ok_ = false;
    uint64_t last_checked_pos_cnt_ = 0;
    double prev_x_ = 0.0;
    double prev_y_ = 0.0;
    double prev_z_ = 0.0;
    double prev_yaw_ = 0.0;
    double last_wait_log_ = 0.0;
    double last_state_log_sec_ = 0.0;

    double begin_tick(double& tick_start);
    void end_tick(double tick_start);
    void carry_current_tick(double tick_start, double now);
    void log_current_row(const std::string& phase_name);
    // 常态化必需状态日志：飞行全程统一字段模板（每 0.5s 输出一条 [STATE]）
    void print_periodic_state(
        const char* phase_name,
        double tgt_x,
        double tgt_y,
        double tgt_alt_m,
        std::optional<double> tgt_yaw_rad,
        double now,
        double interval_s = 0.5);

    void abort_task(const std::string& reason);
    void trigger_safe_land(const std::string& reason);
    bool validate_telemetry_step(bool in_wait, bool allow_jump_abort);
    bool odom_fresh(double now) const;
    bool state_fresh(double now) const;

    bool check_geofence_and_drift(
        const char* phase_tag,
        DriftMode drift_mode,
        double ref_x,
        double ref_y,
        double now);

    ActionStatus check_inflight_guard(
        const char* phase_tag,
        DriftMode drift_mode,
        double ref_x,
        double ref_y,
        double phase_enter_sec,
        double timeout_s,
        const std::string& timeout_msg,
        double tick_start,
        double now);

    void run_ground_press_loop(double first_tick_start);
};
