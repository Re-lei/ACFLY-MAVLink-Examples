#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ACFly MAVLink 正方形航线控制程序（任务 1：机头保持初始朝向平移）
==================================================================
参考协议：https://github.com/acfly-tech/acfly_mavros.git（ACFly MAVLink 2.0 协议）

【任务内容】
启动 FlightSim 仿真并连接飞控后，无人机自动执行以下完整飞行流程：
  1. 切入 OFFBOARD 外部控制模式 -> 解锁电机 -> 自动起飞至 5 米高空并短暂悬停稳定
  2. 以起飞时的机头方向为“前方”，在 5 米高度依次水平飞行一个 5m × 5m 的正方形：
       - 第 1 段：向前飞 5 米
       - 第 2 段：向右飞 5 米
       - 第 3 段：向后飞 5 米
       - 第 4 段：向左飞 5 米（精确回到起飞点正上方）
     （全程使用“纯位置控制”，机头始终保持初始朝向，像螃蟹一样平稳平移）
  3. 回到起飞点上方稳定悬停后，停止位置推流并发送自动降落指令，安全着陆并上锁

【与 acfly_takeoff_land.py 的关系】
本脚本直接复用同目录下的 AcflyMavlinkController 控制器类（继承并扩展），
保留原有经实测验证的连接、1 Hz 心跳、切模式、解锁、起飞、降落机制，
新增：
  - 读取飞控 ATTITUDE (30) 姿态消息获取初始机头朝向（确保“前后左右”与机头一致）
  - 相对机头方向的 4 个正方形航点自动计算
  - 航点飞行与到达判定函数 fly_to_waypoint()（全程 10 Hz 持续喂狗）

【运行示例】
  python d:\\ACFLY\\control_code\\acfly_square_flight.py
  python d:\\ACFLY\\control_code\\acfly_square_flight.py --alt 5.0 --side 5.0
  python d:\\ACFLY\\control_code\\acfly_square_flight.py --connect COM6 --baud 115200
"""

# ==================== 标准库与基础模块导入 ====================
import argparse                  # 解析命令行参数（如 --alt 5.0 --side 5.0）
import math                      # 数学运算：三角函数 cos/sin、距离计算 hypot、角度弧度转换
import os                        # 设置环境变量
import sys                       # 异常退出与模块路径处理
import time                      # 计时、延时、超时检测
from typing import List, Optional, Tuple

# 【关键设置】必须在导入 pymavlink 之前强制开启 MAVLink 2.0（与 ACFly 飞控一致）
os.environ["MAVLINK20"] = "1"

# 确保无论从哪个工作目录运行本脚本，都能顺利导入同目录的 acfly_takeoff_land.py
_CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
if _CURRENT_DIR not in sys.path:
    sys.path.insert(0, _CURRENT_DIR)

# 复用已经封装并实测通过的 ACFly 基础控制器类和模式常量
from acfly_takeoff_land import (
    ACFLY_MAIN_MODE_OFFBOARD,
    AcflyMavlinkController,
)


class SquareFlightController(AcflyMavlinkController):
    """
    在基础控制器 AcflyMavlinkController 上扩展而来的航线控制器。

    主要新增能力：
      1. 在 poll_telemetry() 中额外监听 ATTITUDE (30) 消息，获取飞机当前机头朝向（yaw_rad）；
      2. 提供 hold_position() 悬停稳机函数；
      3. 提供 fly_to_waypoint() 航点飞行与到达判定函数。
    """

    def __init__(self, connect_str: str, baud: int = 115200, sysid: int = 255, compid: int = 190):
        # 调用父类构造函数，初始化连接参数、高度/位置缓存、心跳线程与线程锁
        super().__init__(connect_str=connect_str, baud=baud, sysid=sysid, compid=compid)

        # 新增状态缓存：无人机当前偏航角 / 机头朝向（单位：弧度，NED 定义：0=正北，+pi/2=正东）
        # 尚未收到 ATTITUDE 消息时为 None
        self.yaw_rad: Optional[float] = None

    def poll_telemetry(self, duration: float = 0.05) -> None:
        """
        重写父类的遥测轮询函数：在原有 5 种消息的基础上，额外接收 ATTITUDE (30) 姿态消息，
        用来读取飞机当前的机头朝向 yaw（弧度）。

        参数说明：
          duration : 本次轮询持续时间（秒），在控制循环中传 0.1 即自然实现 10 Hz 节拍。
        """
        if self.master is None:
            return
        deadline = time.time() + duration
        while time.time() < deadline:
            msg = self.master.recv_match(
                type=[
                    "HEARTBEAT",
                    "LOCAL_POSITION_NED",
                    "GLOBAL_POSITION_INT",
                    "VFR_HUD",
                    "ATTITUDE",       # 新增：包含 roll / pitch / yaw 姿态角（单位：弧度）
                    "STATUSTEXT",
                ],
                blocking=True,
                timeout=max(0.005, deadline - time.time()),
            )
            if msg is None:
                break

            mtype = msg.get_type()
            if mtype == "HEARTBEAT":
                if msg.get_srcSystem() == self.target_system:
                    self._update_from_heartbeat(msg)
            elif mtype == "LOCAL_POSITION_NED":
                # NED 坐标系中 Z 向下为正，因此相对高度 = -z，上升速度 = -vz
                with self._lock:
                    self.pos_x = float(msg.x)
                    self.pos_y = float(msg.y)
                    self.alt_m = -float(msg.z)
                    self.vz_mps = -float(msg.vz)
                    self.alt_source = "LOCAL_POSITION_NED"
            elif mtype == "GLOBAL_POSITION_INT":
                with self._lock:
                    if self.alt_source != "LOCAL_POSITION_NED":
                        self.alt_m = float(msg.relative_alt) / 1000.0
                        self.vz_mps = -float(msg.vz) / 100.0
                        self.alt_source = "GLOBAL_POSITION_INT"
            elif mtype == "VFR_HUD":
                with self._lock:
                    if self.alt_source == "":
                        self.alt_m = float(msg.alt)
                        self.vz_mps = float(msg.climb)
                        self.alt_source = "VFR_HUD"
            elif mtype == "ATTITUDE":
                # 读取飞控解算的偏航角 yaw（弧度，范围约 -pi ~ +pi，0=正北，顺时针为正）
                with self._lock:
                    self.yaw_rad = float(msg.yaw)
            elif mtype == "STATUSTEXT":
                text = getattr(msg, "text", "")
                if isinstance(text, bytes):
                    text = text.decode("utf-8", errors="ignore")
                print(f"  [飞控消息] {text.strip()}")

    def hold_position(self, x: float, y: float, z_ned: float, duration: float, label: str = "悬停") -> None:
        """
        在指定局部 NED 坐标 (x, y, z_ned) 处以 10 Hz 持续发送纯位置指令并悬停指定秒数。

        说明：
          - 本任务不主动改变机头朝向，直接调用父类的 send_local_position_ned()（type_mask=0x0DF8 忽略 yaw）；
          - 持续 10 Hz 发包可以一边稳住机身，一边喂狗 ACFly 的 2 秒 OFFBOARD 看门狗。
        """
        if duration <= 0.0:
            return
        print(f"[{label}] 保持位置 NED=({x:.2f}, {y:.2f}, {z_ned:.2f})，悬停 {duration:.1f} 秒...")
        end_time = time.time() + duration
        last_print = 0.0

        while time.time() < end_time:
            # 10 Hz 发送目标位置（仅控制 x, y, z，不改机头偏航）
            self.send_local_position_ned(x, y, z_ned)
            self.poll_telemetry(0.1)

            now = time.time()
            if not self.armed:
                raise RuntimeError(f"{label}阶段飞控意外上锁，任务中止！")

            if now - last_print >= 1.0:
                alt_str = f"{self.alt_m:.2f} m" if self.alt_m is not None else "未知"
                yaw_deg = math.degrees(self.yaw_rad) if self.yaw_rad is not None else 0.0
                print(
                    f"  [{label}] 当前NED=({self.pos_x:+.2f}, {self.pos_y:+.2f}) | "
                    f"高度: {alt_str} | 机头: {yaw_deg:+.1f}° | 剩余: {max(0.0, end_time - now):.1f}s"
                )
                last_print = now

    def fly_to_waypoint(
        self,
        target_x: float,
        target_y: float,
        target_z_ned: float,
        leg_name: str,
        pos_tol: float = 0.35,
        alt_tol: float = 0.35,
        settle_sec: float = 0.8,
        timeout: float = 25.0,
    ) -> bool:
        """
        控制无人机飞向单个目标航点 (target_x, target_y, target_z_ned)，保持机头初始朝向平移。

        到达判定逻辑（防误判设计）：
          水平距离误差 <= pos_tol（默认 0.35 米）且 高度误差 <= alt_tol（默认 0.35 米），
          并连续稳定保持 settle_sec（默认 0.8 秒），才判定“稳稳到达”该航点。

        参数说明：
          target_x, target_y, target_z_ned : 目标点的 LOCAL_NED 坐标（米；5 米高空对应 z = -5.0）
          leg_name   : 当前航段中文名称（例如 "第1段：向前飞 5.0m"），用于日志打印
          pos_tol    : 水平距离到达容差（米）
          alt_tol    : 高度到达容差（米）
          settle_sec : 进入误差范围后需持续稳定的秒数，避免飞过头瞬间误判到达
          timeout    : 单段航线最长等待时间（秒），防止极端情况下死等

        返回值：
          True 表示按要求到达航点；False 表示等待超时。
        """
        target_alt = -target_z_ned
        print(
            f"[航段] 开始执行【{leg_name}】 -> 目标 NED=({target_x:+.2f}, {target_y:+.2f}, {target_z_ned:+.2f})"
        )
        t0 = time.time()
        last_print = 0.0
        arrived_since: Optional[float] = None  # 记录首次进入到达误差圈的时刻

        while time.time() - t0 < timeout:
            # 1. 以 10 Hz 发送目标位置（type_mask = 0x0DF8，仅控位置，不转机头）
            self.send_local_position_ned(target_x, target_y, target_z_ned)
            # 2. 轮询 0.1 秒遥测，刷新最新位置和高度
            self.poll_telemetry(0.1)

            now = time.time()
            # 安全检查：飞行途中如果飞控意外上锁，立即抛异常中止
            if not self.armed:
                raise RuntimeError(f"执行【{leg_name}】时飞控意外上锁，请检查定位及飞控状态！")

            # 计算当前位置到目标点的水平直线距离（勾股定理 sqrt(dx^2 + dy^2)）
            dist_xy = math.hypot(target_x - self.pos_x, target_y - self.pos_y)
            alt = self.alt_m
            err_alt = abs(target_alt - alt) if alt is not None else 999.0

            # 每秒打印一次飞行进度，方便实时观察偏差收敛情况
            if now - last_print >= 1.0:
                alt_str = f"{alt:.2f} m" if alt is not None else "未知"
                yaw_deg = math.degrees(self.yaw_rad) if self.yaw_rad is not None else 0.0
                print(
                    f"  [{leg_name}] t={now - t0:4.1f}s | 距目标: {dist_xy:.2f}m | "
                    f"当前NED=({self.pos_x:+.2f}, {self.pos_y:+.2f}) | 高度: {alt_str} | 机头: {yaw_deg:+.1f}°"
                )
                last_print = now

            # 到达判定：水平误差和高度误差同时满足要求，且连续稳定 settle_sec 秒
            if dist_xy <= pos_tol and err_alt <= alt_tol:
                if arrived_since is None:
                    arrived_since = now
                elif now - arrived_since >= settle_sec:
                    print(
                        f"[航段] 【{leg_name}】已到达 ✓（剩余水平误差 {dist_xy:.2f}m，高度 {alt:.2f}m）"
                    )
                    return True
            else:
                # 若中途被风或惯性带出误差圈，重置稳定计时器
                arrived_since = None

        print(f"[警告] 【{leg_name}】等待到达超时（当前距目标 {dist_xy:.2f}m），将继续下一阶段。")
        return False


def build_square_waypoints(
    home_x: float,
    home_y: float,
    home_yaw: float,
    side_m: float,
) -> List[Tuple[str, float, float]]:
    """
    根据起飞点 (home_x, home_y) 和起飞时的机头朝向 home_yaw，
    计算“前 -> 右 -> 后 -> 左”四个正方形顶点的 NED 水平坐标。

    【核心数学原理（NED 坐标系中的方向矢量）】
    在 NED 坐标系中：X 轴指向正北（yaw = 0），Y 轴指向正东（yaw = +90°）。
    如果无人机起飞时机头朝向角度为 home_yaw（弧度）：
      - 机头正前方的单位方向向量 = (cos(home_yaw),  sin(home_yaw))
      - 机身正右方的单位方向向量 = (-sin(home_yaw), cos(home_yaw))
        （顺时针旋转 90° 即 home_yaw + pi/2，代入 cos/sin 即可得）

    举个最直观的例子：假设飞机起飞时刚好朝正北（home_yaw = 0°）：
      - 前方单位向量 = (1, 0)（向北）
      - 右方单位向量 = (0, 1)（向东）
      - 第 1 点（向前 5m）：(home_x + 5, home_y)
      - 第 2 点（向右 5m）：(home_x + 5, home_y + 5)
      - 第 3 点（向后 5m）：(home_x,     home_y + 5)
      - 第 4 点（向左 5m）：(home_x,     home_y)  <-- 完美回到起飞点正上方！
    """
    # 前方（机头方向）和右方（机头右侧 90°）的单位向量
    fwd_x = math.cos(home_yaw)
    fwd_y = math.sin(home_yaw)
    right_x = -math.sin(home_yaw)
    right_y = math.cos(home_yaw)

    # 依次累加位移，算出 4 个航点的目标坐标
    p1_x = home_x + side_m * fwd_x
    p1_y = home_y + side_m * fwd_y

    p2_x = p1_x + side_m * right_x
    p2_y = p1_y + side_m * right_y

    p3_x = p2_x - side_m * fwd_x       # 向后飞 = 减去前方向量
    p3_y = p2_y - side_m * fwd_y

    p4_x = home_x                      # 向左飞 side_m 刚好精确回到起飞点 (home_x, home_y)
    p4_y = home_y

    return [
        (f"第1段：向前飞 {side_m:.1f}m", p1_x, p1_y),
        (f"第2段：向右飞 {side_m:.1f}m", p2_x, p2_y),
        (f"第3段：向后飞 {side_m:.1f}m", p3_x, p3_y),
        (f"第4段：向左飞 {side_m:.1f}m（返回起点）", p4_x, p4_y),
    ]


def run_square_mission(
    ctrl: SquareFlightController,
    target_alt: float,
    side_m: float,
    hover_sec: float,
    skip_mode: bool,
) -> None:
    """
    执行任务 1 完整流程：
      切 OFFBOARD -> 解锁 -> 起飞 5m -> 悬停稳定 -> 前 5m -> 右 5m -> 后 5m -> 左 5m -> 自动降落
    """
    # 如果连接阶段尚未收到 ATTITUDE 姿态消息，多轮询 0.5 秒尽量拿到真实初始机头朝向
    if ctrl.yaw_rad is None:
        ctrl.poll_telemetry(0.5)

    home_x, home_y = ctrl.pos_x, ctrl.pos_y
    if ctrl.yaw_rad is not None:
        home_yaw = ctrl.yaw_rad
        print(f"[初始化] 起飞点 NED=({home_x:.2f}, {home_y:.2f})，初始机头朝向 = {math.degrees(home_yaw):+.1f}°")
    else:
        home_yaw = 0.0
        print(f"[初始化] 未收到 ATTITUDE 消息，默认以正北 (0.0°) 作为“前方”；起飞点 NED=({home_x:.2f}, {home_y:.2f})")

    # NED 坐标系 Z 轴向下为正：飞到 5.0 米高空对应 z = -5.0
    target_z_ned = -abs(target_alt)

    # 预先生成 4 个正方形航点并打印出来，方便起飞前核对航线
    waypoints = build_square_waypoints(home_x, home_y, home_yaw, side_m)
    print("[航线规划] 正方形航线航点列表（机头保持初始朝向平移）：")
    for name, wx, wy in waypoints:
        print(f"  - {name} -> NED=({wx:+.2f}, {wy:+.2f}, {target_z_ned:+.2f})")

    # ==================== 第 1~3 步：切 OFFBOARD -> 解锁 -> 起飞 ====================
    if not skip_mode:
        ctrl.set_mode(ACFLY_MAIN_MODE_OFFBOARD)
        time.sleep(0.2)

    ctrl.arm()
    time.sleep(0.2)

    ctrl.takeoff_command(target_alt)

    # ==================== 第 4 步：电机预热并爬升至目标高度 ====================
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

        # 高度进入 0.30 m 容差内即视为爬升到位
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

    # 起飞到位后短暂悬停稳定，避免带着上升余速直接侧移
    ctrl.hold_position(home_x, home_y, target_z_ned, duration=hover_sec, label="起飞稳机")

    # ==================== 第 5 步：依次飞完“前 -> 右 -> 后 -> 左”4 段正方形航线 ====================
    for leg_name, wx, wy in waypoints:
        ctrl.fly_to_waypoint(wx, wy, target_z_ned, leg_name=leg_name)
        # 在每个拐角稍微停顿 1 秒，让正方形轨迹拐点更加清晰平稳
        ctrl.hold_position(wx, wy, target_z_ned, duration=1.0, label="拐点稳机")

    # 回到起飞点上方再稳定悬停片刻，确保水平速度归零后再降落
    ctrl.hold_position(home_x, home_y, target_z_ned, duration=hover_sec, label="降落前稳机")

    # ==================== 第 6 步：停止推流并发送自动降落指令 ====================
    ctrl.land_command()
    ctrl.wait_landed(timeout=45.0)


def parse_args() -> argparse.Namespace:
    """解析命令行参数，支持灵活修改高度、边长、悬停时间和连接方式。"""
    parser = argparse.ArgumentParser(
        description="ACFly MAVLink 任务 1：起飞 5m -> 前/右/后/左各飞 5m（机头不转向平移）-> 自动降落"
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
        "--skip-mode",
        action="store_true",
        help="跳过自动切入 OFFBOARD 模式步骤",
    )
    return parser.parse_args()


def main() -> None:
    """程序主入口：连接飞控、执行正方形航线任务，并内置 Ctrl+C 紧急降落安全保护。"""
    args = parse_args()
    ctrl = SquareFlightController(connect_str=args.connect, baud=args.baud)

    try:
        ctrl.connect(timeout=15.0)
        print("==================================================================")
        print(
            f"任务 1 开始：起飞 {args.alt:.1f}m -> 前/右/后/左各飞 {args.side:.1f}m"
            "（机头保持初始朝向）-> 自动降落"
        )
        print(f"连接地址：{args.connect}")
        print("提示：随时按 Ctrl+C 可触发紧急降落！")
        print("==================================================================")

        run_square_mission(ctrl, args.alt, args.side, args.hover, args.skip_mode)
        print("[完成] 任务 1（正方形平移航线）全部执行完毕！")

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
