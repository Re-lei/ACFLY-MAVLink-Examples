#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ACFly MAVLink 正方形航线控制程序（任务 2：飞行时机头始终朝向航线方向）
========================================================================
参考协议：https://github.com/acfly-tech/acfly_mavros.git（ACFly MAVLink 2.0 协议）

【任务内容】
与任务 1（acfly_square_flight.py）的飞行航线完全一致，但增加了“机头始终对准航线方向”的偏航控制：
  1. 切入 OFFBOARD 外部控制模式 -> 解锁电机 -> 自动起飞至 5 米高空并短暂悬停稳定
  2. 在 5 米高空依次飞完 5m × 5m 正方形的 4 条边（前 -> 右 -> 后 -> 左）：
       每一段航线都采用“两步走”策略，确保机头真正朝向飞行方向：
         ① 先在当前拐点【原地旋转机头】，对准下一段航线的方向（误差 <= 8°）
         ② 保持机头朝向该航线方向，【机头朝前直飞】5 米到达下一个拐点
       具体方向变化（假设起飞时机头朝正北 0°）：
         - 第 1 段（向前 5m）：机头朝北 (  0°)，向前直飞 5m
         - 第 2 段（向右 5m）：原地右转至朝东 (+90°)，机头朝东直飞 5m
         - 第 3 段（向后 5m）：原地右转至朝南 (+180°)，机头朝南直飞 5m
         - 第 4 段（向左 5m）：原地右转至朝西 (-90°)，机头朝西直飞 5m 回到起飞点上方
  3. 回到起飞点上方稳定悬停后，停止位置推流并发送自动降落指令，安全着陆并上锁

【与任务 1 的核心技术差异】
  - 任务 1 使用 type_mask = 0x0DF8（屏蔽了 yaw 偏航位，飞控只管飞到目标 x,y,z，不转机头）
  - 任务 2 使用 type_mask = 0x09F8（打开了 bit 10 的 yaw 偏航控制位），通过
    math.atan2(dy, dx) 算出当前航段的航向角，在 SET_POSITION_TARGET_LOCAL_NED 中
    同时下发“目标位置 (x, y, z) + 目标机头朝向 yaw”！

【运行示例】
  python d:\\ACFLY\\control_code\\acfly_square_flight_yaw.py
  python d:\\ACFLY\\control_code\\acfly_square_flight_yaw.py --alt 5.0 --side 5.0 --yaw-tol 8
  python d:\\ACFLY\\control_code\\acfly_square_flight_yaw.py --connect COM6 --baud 115200
"""

# ==================== 标准库与基础模块导入 ====================
import argparse                  # 解析命令行参数
import math                      # 三角函数 atan2、角度弧度转换、距离计算 hypot
import os                        # 设置环境变量
import sys                       # 异常退出与模块导入路径处理
import time                      # 计时、延时、超时判断
from typing import Optional

# 【关键设置】必须在导入 pymavlink 之前强制开启 MAVLink 2.0（与 ACFly 飞控一致）
os.environ["MAVLINK20"] = "1"

try:
    from pymavlink import mavutil
except ImportError:
    print("[错误] 未安装 pymavlink，请先运行：pip install -r requirements.txt")
    sys.exit(1)

# 确保无论从哪个工作目录运行本脚本，都能顺利导入同目录的模块
_CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
if _CURRENT_DIR not in sys.path:
    sys.path.insert(0, _CURRENT_DIR)

# 复用基础模式常量、正方形航点生成函数，以及已支持 ATTITUDE 遥测读取的控制器类
from acfly_takeoff_land import ACFLY_MAIN_MODE_OFFBOARD
from acfly_square_flight import (
    SquareFlightController,
    build_square_waypoints,
)


# ==================== 角度归一化工具函数 ====================
def wrap_pi(angle_rad: float) -> float:
    """
    将任意弧度角归一化到 (-pi, +pi] 区间（即 -180° ~ +180°）。

    为什么要归一化？
    比如“当前朝向 180° 再右转 90°”直接相加会变成 270°，但 MAVLink / 飞控习惯用
    -90° 表示正西。用 atan2(sin(a), cos(a)) 可以极其稳健地自动转换，避免跨 ±180° 跳变出错。
    """
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def angle_diff(target_rad: float, current_rad: float) -> float:
    """
    计算从 current_rad 转到 target_rad 的“最短有符号角度差”（单位：弧度，范围 -pi ~ +pi）。

    举例说明：
      当前朝向 +175°，目标朝向 -175°（两角其实只差 10°）。
      直接相减会算出 -350°，而经过 wrap_pi() 后得到 +10°（+0.1745 rad），
      这样判断机头是否对准时不会在 ±180° 边界处误判！
    """
    return wrap_pi(target_rad - current_rad)


# ==================== 带偏航控制的 type_mask 常量 ====================
# 对比任务 1 的 0x0DF8 (0b0000_1101_1111_1000)：
# 这里去掉了 POSITION_TARGET_TYPEMASK_YAW_IGNORE (bit 10 = 1024)，
# 因此 bit 0,1,2 (x,y,z 位置) = 0 且 bit 10 (yaw 偏航角) = 0 -> 同时启用【位置 + 机头朝向】控制！
# 其余速度、加速度和偏航角速率仍置 1 忽略，组合值为 0x09F8 (0b0000_1001_1111_1000 = 2552)。
TYPE_MASK_POS_YAW = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)


class HeadingSquareFlightController(SquareFlightController):
    """
    在 SquareFlightController 基础上增加“机头朝向（Yaw）控制”的航线控制器。

    主要新增方法：
      1. send_local_position_ned_yaw() : 发送“目标位置 (x,y,z) + 目标机头朝向 yaw”指令
      2. rotate_to_yaw()               : 在原地悬停旋转机头，直到机头对准下一段航线方向
      3. fly_to_waypoint_with_yaw()    : 机头锁定航线方向，飞向目标航点并判定到达
      4. hold_position_with_yaw()      : 保持当前位置与指定机头朝向悬停稳机
    """

    def send_local_position_ned_yaw(self, x: float, y: float, z: float, yaw_rad: float) -> None:
        """
        发送带机头偏航角控制的 SET_POSITION_TARGET_LOCAL_NED (消息号 84)。

        参数说明：
          x, y, z : 目标位置（LOCAL_NED 坐标系，单位：米；空中 5 米对应 z = -5.0）
          yaw_rad : 目标机头朝向（单位：弧度，NED 定义：0=正北，+pi/2=正东，±pi=正南，-pi/2=正西）
        """
        assert self.master is not None
        self.master.mav.set_position_target_local_ned_send(
            0,                                      # time_boot_ms（填 0 由飞控自行处理）
            self.target_system,                     # 目标飞控系统 ID
            self.target_component,                  # 目标飞控组件 ID
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,    # 使用局部北-东-地坐标系
            TYPE_MASK_POS_YAW,                      # 0x09F8：启用 x, y, z 位置 + yaw 偏航角
            float(x),                               # 目标北向位置 X (m)
            float(y),                               # 目标东向位置 Y (m)
            float(z),                               # 目标地向位置 Z (m，向下为正)
            0.0, 0.0, 0.0,                          # vx, vy, vz（已由掩码忽略）
            0.0, 0.0, 0.0,                          # afx, afy, afz（已由掩码忽略）
            float(wrap_pi(yaw_rad)),                # 目标偏航角 yaw（弧度，已归一化到 -pi ~ +pi）
            0.0,                                    # yaw_rate（已由掩码忽略）
        )

    def hold_position_with_yaw(
        self,
        x: float,
        y: float,
        z_ned: float,
        yaw_rad: float,
        duration: float,
        label: str = "悬停",
    ) -> None:
        """在指定位置 (x, y, z_ned) 和机头朝向 yaw_rad 处以 10 Hz 持续推流悬停。"""
        if duration <= 0.0:
            return
        print(
            f"[{label}] 保持位置 NED=({x:+.2f}, {y:+.2f}, {z_ned:+.2f})，"
            f"机头朝向 {math.degrees(wrap_pi(yaw_rad)):+.1f}°，悬停 {duration:.1f} 秒..."
        )
        end_time = time.time() + duration
        last_print = 0.0

        while time.time() < end_time:
            self.send_local_position_ned_yaw(x, y, z_ned, yaw_rad)
            self.poll_telemetry(0.1)

            now = time.time()
            if not self.armed:
                raise RuntimeError(f"{label}阶段飞控意外上锁，任务中止！")

            if now - last_print >= 1.0:
                alt_str = f"{self.alt_m:.2f} m" if self.alt_m is not None else "未知"
                yaw_str = f"{math.degrees(self.yaw_rad):+.1f}°" if self.yaw_rad is not None else "未知"
                print(
                    f"  [{label}] 当前NED=({self.pos_x:+.2f}, {self.pos_y:+.2f}) | "
                    f"高度: {alt_str} | 当前机头: {yaw_str} | 剩余: {max(0.0, end_time - now):.1f}s"
                )
                last_print = now

    def rotate_to_yaw(
        self,
        x: float,
        y: float,
        z_ned: float,
        target_yaw_rad: float,
        leg_name: str,
        yaw_tol_deg: float = 8.0,
        settle_sec: float = 0.5,
        timeout: float = 8.0,
    ) -> bool:
        """
        原地转向：悬停在当前位置 (x, y, z_ned) 不动，先把机头旋转对准目标航向 target_yaw_rad。

        为什么先原地转向，再开始往前飞？
        如果一边移动一边转机头，无人机前 2~3 米会是“斜着/侧着飞”的。
        先在拐点把机头转到位，然后再直线飞向下一个点，就能保证整段航线都严格“机头朝前”！

        参数说明：
          x, y, z_ned    : 当前拐点坐标（转向期间保持位置不动）
          target_yaw_rad : 下一段航线的目标机头朝向（弧度）
          leg_name       : 当前航段名称（日志打印用）
          yaw_tol_deg    : 允许的机头角度误差（默认 8.0 度）
          settle_sec     : 对准后稳定保持的秒数（默认 0.5 秒）
          timeout        : 最长等待转向时间（默认 8.0 秒）
        """
        target_deg = math.degrees(wrap_pi(target_yaw_rad))
        yaw_tol_rad = math.radians(yaw_tol_deg)
        print(f"[转向] 【{leg_name}】先在原地将机头转向目标航向 {target_deg:+.1f}° ...")

        t0 = time.time()
        last_print = 0.0
        aligned_since: Optional[float] = None

        while time.time() - t0 < timeout:
            # 10 Hz 发送当前位置 + 目标机头航向（让飞机原地转动）
            self.send_local_position_ned_yaw(x, y, z_ned, target_yaw_rad)
            self.poll_telemetry(0.1)

            now = time.time()
            if not self.armed:
                raise RuntimeError(f"【{leg_name}】转向阶段飞控意外上锁，任务中止！")

            # 兜底：若飞控未上报 ATTITUDE 消息，无法读取实时机头角，则原地等待 2.5 秒让飞控完成转向
            if self.yaw_rad is None:
                if now - t0 >= 2.5:
                    print(f"[转向] 未收到 ATTITUDE 实时角度，已发送转向指令 2.5s，继续飞行。")
                    return True
                continue

            # 计算当前机头角与目标航向的最短角度误差（单位：弧度与角度）
            err_rad = abs(angle_diff(target_yaw_rad, self.yaw_rad))
            err_deg = math.degrees(err_rad)

            if now - last_print >= 1.0:
                print(
                    f"  [转向] t={now - t0:4.1f}s | 当前机头: {math.degrees(self.yaw_rad):+.1f}° | "
                    f"目标: {target_deg:+.1f}° | 误差: {err_deg:.1f}°"
                )
                last_print = now

            # 角度误差持续小于阈值 settle_sec 秒，说明机头已稳稳对准航线！
            if err_rad <= yaw_tol_rad:
                if aligned_since is None:
                    aligned_since = now
                elif now - aligned_since >= settle_sec:
                    print(
                        f"[转向] 机头已对准航线 {target_deg:+.1f}° ✓"
                        f"（当前 {math.degrees(self.yaw_rad):+.1f}°，误差 {err_deg:.1f}°）"
                    )
                    return True
            else:
                aligned_since = None

        cur_str = f"{math.degrees(self.yaw_rad):+.1f}°" if self.yaw_rad is not None else "未知"
        print(f"[警告] 转向等待超时（当前机头 {cur_str}，目标 {target_deg:+.1f}°），继续沿航线飞行。")
        return False

    def fly_to_waypoint_with_yaw(
        self,
        target_x: float,
        target_y: float,
        target_z_ned: float,
        target_yaw_rad: float,
        leg_name: str,
        pos_tol: float = 0.35,
        alt_tol: float = 0.35,
        settle_sec: float = 0.8,
        timeout: float = 25.0,
    ) -> bool:
        """
        在保持机头朝向 target_yaw_rad 的前提下，飞向目标航点 (target_x, target_y, target_z_ned)。

        与任务 1 的 fly_to_waypoint() 逻辑一致，区别仅在于循环内调用
        send_local_position_ned_yaw()，确保整个飞行过程中机头始终死死锁定在航线方向上！
        """
        target_alt = -target_z_ned
        target_deg = math.degrees(wrap_pi(target_yaw_rad))
        print(
            f"[航段] 开始执行【{leg_name}】 -> 目标 NED=({target_x:+.2f}, {target_y:+.2f}, {target_z_ned:+.2f}), "
            f"锁定机头={target_deg:+.1f}°"
        )
        t0 = time.time()
        last_print = 0.0
        arrived_since: Optional[float] = None

        while time.time() - t0 < timeout:
            # 10 Hz 持续发送“目标位置 + 目标航向”
            self.send_local_position_ned_yaw(target_x, target_y, target_z_ned, target_yaw_rad)
            self.poll_telemetry(0.1)

            now = time.time()
            if not self.armed:
                raise RuntimeError(f"执行【{leg_name}】时飞控意外上锁，请检查定位及飞控状态！")

            dist_xy = math.hypot(target_x - self.pos_x, target_y - self.pos_y)
            alt = self.alt_m
            err_alt = abs(target_alt - alt) if alt is not None else 999.0

            if now - last_print >= 1.0:
                alt_str = f"{alt:.2f} m" if alt is not None else "未知"
                if self.yaw_rad is not None:
                    yaw_str = (
                        f"{math.degrees(self.yaw_rad):+.1f}°"
                        f"(差{math.degrees(abs(angle_diff(target_yaw_rad, self.yaw_rad))):.1f}°)"
                    )
                else:
                    yaw_str = "未知"
                print(
                    f"  [{leg_name}] t={now - t0:4.1f}s | 距目标: {dist_xy:.2f}m | "
                    f"当前NED=({self.pos_x:+.2f}, {self.pos_y:+.2f}) | 高度: {alt_str} | 机头: {yaw_str}"
                )
                last_print = now

            # 水平距离与高度误差同时进入容差范围并持续稳定 settle_sec 秒，判定到达
            if dist_xy <= pos_tol and err_alt <= alt_tol:
                if arrived_since is None:
                    arrived_since = now
                elif now - arrived_since >= settle_sec:
                    print(
                        f"[航段] 【{leg_name}】已到达 ✓（剩余水平误差 {dist_xy:.2f}m，高度 {alt:.2f}m）"
                    )
                    return True
            else:
                arrived_since = None

        print(f"[警告] 【{leg_name}】等待到达超时（当前距目标 {dist_xy:.2f}m），将继续下一阶段。")
        return False


def run_heading_square_mission(
    ctrl: HeadingSquareFlightController,
    target_alt: float,
    side_m: float,
    hover_sec: float,
    yaw_tol_deg: float,
    skip_mode: bool,
) -> None:
    """
    执行任务 2 完整流程：
      切 OFFBOARD -> 解锁 -> 起飞 5m -> 悬停稳定
      -> 依次对 4 条边执行“原地转向对准航线 -> 机头朝前飞 5m”
      -> 回到起点稳机 -> 自动降落
    """
    if ctrl.yaw_rad is None:
        ctrl.poll_telemetry(0.5)

    home_x, home_y = ctrl.pos_x, ctrl.pos_y
    if ctrl.yaw_rad is not None:
        home_yaw = ctrl.yaw_rad
        print(f"[初始化] 起飞点 NED=({home_x:.2f}, {home_y:.2f})，初始机头朝向 = {math.degrees(home_yaw):+.1f}°")
    else:
        home_yaw = 0.0
        print(f"[初始化] 未收到 ATTITUDE 消息，默认以正北 (0.0°) 作为“前方”；起飞点 NED=({home_x:.2f}, {home_y:.2f})")

    # NED 坐标系 Z 轴向下为正：5 米高空对应 z = -5.0
    target_z_ned = -abs(target_alt)

    # 复用任务 1 的正方形航点计算函数，保证两条任务的几何航线完全一致！
    waypoints = build_square_waypoints(home_x, home_y, home_yaw, side_m)

    # 预先计算并打印每一段航线的起止点及对应的“航线方向角”
    # 航线方向角公式：leg_yaw = math.atan2(dy, dx)
    #   - 在 NED 中 X=北(0°), Y=东(+90°)，atan2(dy, dx) 算出来的弧度正好与 MAVLink 的 yaw 定义完全一致！
    print("[航线规划] 正方形航线航点与各段机头目标朝向：")
    prev_x, prev_y = home_x, home_y
    planned_legs = []
    for leg_name, wx, wy in waypoints:
        leg_yaw = math.atan2(wy - prev_y, wx - prev_x)
        planned_legs.append((leg_name, prev_x, prev_y, wx, wy, leg_yaw))
        print(
            f"  - {leg_name} -> 目标 NED=({wx:+.2f}, {wy:+.2f}, {target_z_ned:+.2f}) | "
            f"航线机头朝向 = {math.degrees(leg_yaw):+.1f}°"
        )
        prev_x, prev_y = wx, wy

    # ==================== 第 1~3 步：切 OFFBOARD -> 解锁 -> 起飞 ====================
    if not skip_mode:
        ctrl.set_mode(ACFLY_MAIN_MODE_OFFBOARD)
        time.sleep(0.2)

    ctrl.arm()
    time.sleep(0.2)

    ctrl.takeoff_command(target_alt)

    # ==================== 第 4 步：电机预热并爬升至目标高度 ====================
    # 起飞爬升阶段沿用已实测验证的纯位置喂狗推流，保证起飞平稳可靠
    print(f"[爬升] 电机预热并起飞至 {target_alt:.2f} m（约 5 秒预热后开始上升）...")
    t0 = time.time()
    last_print = 0.0
    reached = False

    while time.time() - t0 < 40.0:
        ctrl.send_local_position_ned(home_x, home_y, target_z_ned)
        ctrl.poll_telemetry(0.1)
        now = time.time()
        alt = ctrl.alt_m

        if now - last_print >= 1.0:
            alt_str = f"{alt:.2f} m" if alt is not None else "未知"
            print(
                f"  [爬升] t={now - t0:4.1f}s | 高度: {alt_str} | "
                f"垂直速度: {ctrl.vz_mps:+.2f} m/s | armed={ctrl.armed} | mode=0x{ctrl.custom_mode:X}"
            )
            last_print = now

        if alt is not None and alt >= target_alt - 0.30:
            print(f"[爬升] 已到达目标高度 {alt:.2f} m ✓")
            reached = True
            break

        if (now - t0 > 6.0) and (not ctrl.armed):
            raise RuntimeError("起飞过程中飞控意外上锁，请检查定位（是否已勾选 GPS）及飞控状态。")

    if not reached:
        print(f"[警告] 爬升等待超时（当前高度: {ctrl.alt_m} m），将直接降落以策安全。")
        ctrl.land_command()
        ctrl.wait_landed(timeout=45.0)
        return

    # 起飞到位后短暂悬停稳机
    ctrl.hold_position_with_yaw(home_x, home_y, target_z_ned, home_yaw, duration=hover_sec, label="起飞稳机")

    # ==================== 第 5 步：依次飞完 4 条边（每段先对准机头再沿航线直飞） ====================
    last_yaw = home_yaw
    for leg_name, sx, sy, wx, wy, leg_yaw in planned_legs:
        # 步骤 5.1：先在当前拐点 (sx, sy) 原地把机头转到本段航线方向 leg_yaw
        ctrl.rotate_to_yaw(
            x=sx,
            y=sy,
            z_ned=target_z_ned,
            target_yaw_rad=leg_yaw,
            leg_name=leg_name,
            yaw_tol_deg=yaw_tol_deg,
        )
        # 步骤 5.2：保持机头锁定为 leg_yaw，沿航线直飞至下一拐点 (wx, wy)
        ctrl.fly_to_waypoint_with_yaw(
            target_x=wx,
            target_y=wy,
            target_z_ned=target_z_ned,
            target_yaw_rad=leg_yaw,
            leg_name=leg_name,
        )
        last_yaw = leg_yaw

    # 回到起飞点上方稳机片刻，消除水平惯性后再降落
    ctrl.hold_position_with_yaw(home_x, home_y, target_z_ned, last_yaw, duration=hover_sec, label="降落前稳机")

    # ==================== 第 6 步：停止推流并发送自动降落指令 ====================
    ctrl.land_command()
    ctrl.wait_landed(timeout=45.0)


def parse_args() -> argparse.Namespace:
    """解析命令行参数，支持灵活调整高度、边长、悬停时长、转向容差和连接方式。"""
    parser = argparse.ArgumentParser(
        description="ACFly MAVLink 任务 2：起飞 5m -> 前/右/后/左各飞 5m（机头始终朝向航线方向）-> 自动降落"
    )
    parser.add_argument(
        "--connect",
        default="tcp:127.0.0.1:9010",
        help="MAVLink 连接地址，默认 tcp:127.0.0.1:9010（FlightSim TCP 转发）；直连串口可填 COM6",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="串口波特率（仅直连 COM 口时生效，默认 115200）",
    )
    parser.add_argument(
        "--alt",
        type=float,
        default=5.0,
        help="起飞与巡航高度（单位：米，默认 5.0）",
    )
    parser.add_argument(
        "--side",
        type=float,
        default=5.0,
        help="正方形每条边的飞行距离（单位：米，默认 5.0）",
    )
    parser.add_argument(
        "--hover",
        type=float,
        default=2.0,
        help="起飞到位后及降落前的稳机悬停时间（单位：秒，默认 2.0）",
    )
    parser.add_argument(
        "--yaw-tol",
        type=float,
        default=8.0,
        help="拐点原地转向时，判定机头已对准航线的角度容差（单位：度，默认 8.0）",
    )
    parser.add_argument(
        "--skip-mode",
        action="store_true",
        help="跳过自动切入 OFFBOARD 模式步骤",
    )
    return parser.parse_args()


def main() -> None:
    """程序主入口：连接飞控、执行机头随航线转向的正方形任务，并内置 Ctrl+C 紧急降落保护。"""
    args = parse_args()
    ctrl = HeadingSquareFlightController(connect_str=args.connect, baud=args.baud)

    try:
        ctrl.connect(timeout=15.0)
        print("==================================================================")
        print(
            f"任务 2 开始：起飞 {args.alt:.1f}m -> 前/右/后/左各飞 {args.side:.1f}m"
            "（机头始终朝向航线方向）-> 自动降落"
        )
        print(f"连接地址：{args.connect}")
        print("提示：随时按 Ctrl+C 可触发紧急降落！")
        print("==================================================================")

        run_heading_square_mission(
            ctrl,
            args.alt,
            args.side,
            args.hover,
            args.yaw_tol,
            args.skip_mode,
        )
        print("[完成] 任务 2（机头朝向航线的正方形飞行）全部执行完毕！")

    except KeyboardInterrupt:
        print("\n[中断] 检测到 Ctrl+C，正在发送紧急降落指令 MAV_CMD_NAV_LAND ...")
        if ctrl.master is not None:
            try:
                ctrl.land_command()
            except Exception as exc:
                print(f"[警告] 发送紧急降落指令失败: {exc}")

    except Exception as exc:
        print(f"[异常] {exc}")
        sys.exit(1)

    finally:
        ctrl.close()


if __name__ == "__main__":
    main()
