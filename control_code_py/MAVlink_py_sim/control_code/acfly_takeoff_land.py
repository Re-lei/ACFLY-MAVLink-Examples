#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ACFly MAVLink 自动起飞至 5 米高空并降落控制程序（已实测通过）
==============================================================
参考协议：https://github.com/acfly-tech/acfly_mavros.git（ACFly MAVLink 2.0 协议）

【程序定位】
本脚本是一个基于 Python + pymavlink 的无人机外部控制（OFFBOARD）示例程序，
既可以连接 ACFLY FlightSim 硬件在环（HITL）仿真软件的 TCP 转发端口，
也可以通过串口直连真实的 ACFly 飞控硬件。

【整体通信链路（HITL 仿真场景）】
  本 Python 脚本  <-- TCP (127.0.0.1:9010) -->  FlightSim 仿真软件  <-- 串口(115200) -->  真实 ACFly 飞控

【ACFly 外部控制起降核心时序（已在 FlightSim + ACFly 飞控实测验证）】
  1. 后台以 1 Hz（每秒 1 次）持续发送 ONBOARD_CONTROLLER 心跳包，向飞控报平安
  2. 发送 MAV_CMD_DO_SET_MODE (176) 切入 OFFBOARD 外部控制模式（main=6, sub=0 -> 0x60000）
  3. 发送 MAV_CMD_COMPONENT_ARM_DISARM (400) 解锁电机
  4. 发送 MAV_CMD_NAV_TAKEOFF (22, p1..p6=0.0, p7=5.0) 触发自动起飞
     （注意：ACFly 飞控不接受 NaN 参数，其余参数必须填 0.0）
  5. 在电机起转预热(~5s)、爬升与悬停期间，持续以 10 Hz（每秒 10 次）发送
     SET_POSITION_TARGET_LOCAL_NED，用于“喂狗”ACFly 的 2 秒 OFFBOARD 看门狗，
     防止飞控误以为机载电脑失联而在预热阶段自动上锁
  6. 到达 5.0 米并悬停指定秒数后，停止位置推流，发送 MAV_CMD_NAV_LAND (21) 自动降落并上锁

【支持连接方式】
  - 默认（配合 FlightSim 仿真软件 TCP 转发）：tcp:127.0.0.1:9010
  - 直连飞控串口：--connect COM6 --baud 115200
  - UDP 连接：--connect udpin:0.0.0.0:14550

【运行示例】
  python acfly_takeoff_land.py
  python acfly_takeoff_land.py --alt 5.0 --hover 5
  python acfly_takeoff_land.py --connect COM6 --baud 115200
"""

# ==================== 标准库导入 ====================
import argparse                  # 解析命令行参数（例如 --alt 5.0 --hover 5）
import os                        # 设置环境变量（这里用于强制开启 MAVLink 2.0）
import sys                       # 用于异常时退出程序（sys.exit）
import threading                 # 多线程支持：后台定时发送心跳包 + 线程锁保护共享变量
import time                      # 计时、延时、超时判断
from typing import Optional      # 类型标注：表示变量可能为指定类型，也可能是 None

# 【关键设置】必须在导入 pymavlink 之前设置环境变量 MAVLINK20 = "1"
# 原因：pymavlink 在 import 时就会读取该环境变量，决定使用 MAVLink 1.0 还是 2.0 协议格式。
# ACFly 飞控及 acfly_mavros 使用 MAVLink 2.0，因此这里强制启用。
os.environ["MAVLINK20"] = "1"

# 导入 MAVLink 通信核心库 pymavlink
try:
    from pymavlink import mavutil
except ImportError:
    print("[错误] 未安装 pymavlink，请先运行：pip install -r requirements.txt")
    sys.exit(1)


# ==================== ACFly / PX4 兼容模式常量 ====================
# ACFly 的自定义飞行模式编号兼容 PX4 的主/子模式编码（custom_mode 高位存放 main_mode）
ACFLY_MAIN_MODE_POSCTL = 3      # 手动定点模式 (custom_mode = 0x30000，摇杆控制且自动定高定点)
ACFLY_MAIN_MODE_OFFBOARD = 6    # OFFBOARD 外部控制模式 (custom_mode = 0x60000，由机载电脑/Python脚本控制)

# 飞控返回 COMMAND_ACK（指令回执）时的结果码对照表，用于把数字翻译成人类可读的提示
MAV_RESULT_TEXT = {
    0: "ACCEPTED (已接受)",                  # 飞控同意并开始执行该指令
    1: "TEMPORARILY_REJECTED (暂时拒绝)",    # 当前条件不满足（例如定位还没好），稍后可重试
    2: "DENIED (拒绝)",                      # 飞控拒绝执行（例如模式不对、安全检查未通过）
    3: "UNSUPPORTED (不支持)",               # 飞控固件不支持这条指令
    4: "FAILED (执行失败)",                  # 指令虽然合法，但执行过程中失败
    5: "IN_PROGRESS (执行中)",               # 指令正在执行，还未完成
    6: "CANCELLED (已取消)",                 # 指令被后续操作取消
}


class AcflyMavlinkController:
    """
    基于 MAVLink 2.0 的 ACFly 飞控控制器类。

    该类把底层的“连接、发心跳、收遥测、发指令、发位置目标、等降落”全部封装成
    简单易懂的方法，方便主流程或后续编写新的控制任务直接复用。
    """

    def __init__(self, connect_str: str, baud: int = 115200, sysid: int = 255, compid: int = 190):
        """
        初始化控制器参数与状态缓存（此时尚未真正建立网络连接）。

        参数说明：
          connect_str : 连接地址，例如 "tcp:127.0.0.1:9010"、"COM6"、"udpin:0.0.0.0:14550"
          baud        : 串口波特率（仅直连 COM 口时生效，ACFly 默认 115200）
          sysid       : 本脚本在 MAVLink 网络中的“系统编号”，默认 255（地面站/机载端常用 ID）
          compid      : 本脚本在 MAVLink 网络中的“组件编号”，默认 190
        """
        # ---------- 连接与身份配置 ----------
        self.connect_str = connect_str
        self.baud = baud
        self.source_system = sysid               # 发送方系统 ID（本机）
        self.source_component = compid           # 发送方组件 ID（本机）

        self.master: Optional[mavutil.mavfile] = None  # pymavlink 连接对象，connect() 后赋值
        self.target_system: int = 1              # 目标飞控的系统 ID（收到飞控心跳后自动更新）
        self.target_component: int = 1           # 目标飞控的组件 ID（收到飞控心跳后自动更新）

        # ---------- 飞行状态缓存（由遥测消息持续刷新） ----------
        self.armed: bool = False                 # 电机是否已解锁（True=已解锁可转动，False=已上锁）
        self.base_mode: int = 0                  # MAVLink 基础模式位掩码（包含解锁状态等标志位）
        self.custom_mode: int = 0                # 飞控自定义模式值（如 0x60000 表示 OFFBOARD）
        self.pos_x: float = 0.0                  # LOCAL_NED 局部坐标 X（向北为正，单位：米）
        self.pos_y: float = 0.0                  # LOCAL_NED 局部坐标 Y（向东为正，单位：米）
        self.alt_m: Optional[float] = None       # 当前相对高度（已转换为“向上为正”，单位：米；未收到数据时为 None）
        self.vz_mps: float = 0.0                 # 当前垂直速度（已转换为“向上为正”，单位：m/s）
        self.alt_source: str = ""                # 记录当前高度数据来自哪种消息（便于优先使用精度最高的源）

        # ---------- 多线程控制工具 ----------
        self._stop_event = threading.Event()              # 退出信号旗：置位后通知后台心跳线程优雅结束
        self._hb_thread: Optional[threading.Thread] = None # 后台心跳线程对象
        self._lock = threading.Lock()                     # 互斥锁：防止多线程同时读写状态变量导致数据错乱

    def connect(self, timeout: float = 15.0) -> None:
        """
        建立 MAVLink 连接、启动后台心跳线程，并等待飞控返回第一个心跳包。

        参数说明：
          timeout : 等待飞控心跳包的最大超时时间（秒），超时未收到则抛出 TimeoutError
        """
        print(f"[连接] 正在连接飞控: {self.connect_str} (baud={self.baud}) ...")

        # 创建 MAVLink 链路对象（支持 TCP / UDP / 串口，autoreconnect=True 允许链路闪断后自动重连）
        self.master = mavutil.mavlink_connection(
            self.connect_str,
            baud=self.baud,
            source_system=self.source_system,
            source_component=self.source_component,
            autoreconnect=True,
        )

        # 启动 1 Hz 机载计算机心跳线程（与 acfly_config.yaml 保持一致）
        # daemon=True 表示设为守护线程：如果主程序意外结束，该后台线程会自动退出，不会卡死进程
        self._stop_event.clear()
        self._hb_thread = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self._hb_thread.start()

        # 阻塞等待飞控发来的第一个 HEARTBEAT 心跳包，确认双方通信已打通
        print(f"[连接] 等待飞控 HEARTBEAT 心跳包（超时 {timeout:.0f}s）...")
        msg = self.master.wait_heartbeat(timeout=timeout)
        if msg is None:
            raise TimeoutError(
                f"在 {timeout:.0f} 秒内未收到飞控心跳包！\n"
                "请检查：\n"
                "  1) 若使用 FlightSim 仿真软件，请先点击【开始仿真】进入 3D 场景；\n"
                "  2) 若直连串口，请检查 COM 口号是否正确且未被占用。"
            )

        # wait_heartbeat() 成功后，pymavlink 会自动记录对端飞控的 system/component ID
        self.target_system = self.master.target_system or 1
        self.target_component = self.master.target_component or 1
        # 用收到的第一个心跳包立即刷新一次模式和解锁状态
        self._update_from_heartbeat(msg)

        # 先读取 0.5 秒遥测数据，以便提前拿到无人机当前的初始坐标 (pos_x, pos_y) 作为起飞点
        self.poll_telemetry(0.5)
        print(
            f"[连接] 已连接飞控！SYSID={self.target_system}, COMPID={self.target_component}, "
            f"armed={self.armed}, custom_mode=0x{self.custom_mode:X}, "
            f"起点NED=({self.pos_x:.2f}, {self.pos_y:.2f})"
        )

    def close(self) -> None:
        """
        安全关闭 MAVLink 连接并停止后台心跳线程（通常在 finally 块中调用）。
        """
        # 1. 发出停止信号，让 _heartbeat_loop 退出 while 循环
        self._stop_event.set()
        # 2. 等待后台心跳线程结束（最多等 1.5 秒）
        if self._hb_thread and self._hb_thread.is_alive():
            self._hb_thread.join(timeout=1.5)
        # 3. 关闭底层串口或 TCP/UDP 套接字，释放系统资源
        if self.master is not None:
            try:
                self.master.close()
            except Exception:
                pass
            self.master = None

    def _heartbeat_loop(self) -> None:
        """
        后台线程函数：以 1 Hz（每秒 1 次）持续向飞控发送 ONBOARD_CONTROLLER 心跳包。

        为什么需要发心跳包？
        飞控需要确认外部机载计算机还“活着”。如果长时间收不到心跳，飞控可能拒绝切入
        外部控制模式或触发失联保护。
        """
        while not self._stop_event.is_set():
            if self.master is not None:
                try:
                    self.master.mav.heartbeat_send(
                        mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,  # 表明自己是“机载控制器”
                        mavutil.mavlink.MAV_AUTOPILOT_INVALID,        # 非飞控本体（没有自驾仪类型）
                        0,                                            # base_mode（机载端填 0 即可）
                        0,                                            # custom_mode（机载端填 0 即可）
                        mavutil.mavlink.MAV_STATE_ACTIVE,             # 状态：正常活跃运行中
                    )
                except Exception:
                    # 链路短暂波动时忽略单次发送异常，下一秒继续尝试
                    pass
            # 等待 1.0 秒；相比 time.sleep(1.0)，Event.wait() 在调用 close() 时能立刻被唤醒退出
            self._stop_event.wait(1.0)

    def _update_from_heartbeat(self, msg) -> None:
        """
        解析飞控发来的 HEARTBEAT 心跳包，更新飞行模式与电机解锁状态。
        """
        with self._lock:
            self.base_mode = msg.base_mode
            self.custom_mode = msg.custom_mode
            # base_mode 是一个二进制“开关集合”，其中第 7 位（MAV_MODE_FLAG_SAFETY_ARMED = 128）
            # 表示解锁状态。通过按位与（&）运算即可判断该位是否为 1（True=已解锁，False=已上锁）。
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def poll_telemetry(self, duration: float = 0.05) -> None:
        """
        在指定时长内轮询接收飞控遥测消息，实时刷新位置、高度、垂直速度、模式和解锁状态。

        参数说明：
          duration : 本次轮询持续时间（秒）。例如在主循环中传 0.1，既能收齐这 0.1 秒内的遥测，
                     又自然实现了 10 Hz（每 0.1 秒一次）的控制节拍。
        """
        if self.master is None:
            return
        deadline = time.time() + duration
        while time.time() < deadline:
            # 仅筛选我们关心的 5 种 MAVLink 消息，忽略其他高频传感器消息以减少处理开销
            msg = self.master.recv_match(
                type=["HEARTBEAT", "LOCAL_POSITION_NED", "GLOBAL_POSITION_INT", "VFR_HUD", "STATUSTEXT"],
                blocking=True,
                timeout=max(0.005, deadline - time.time()),
            )
            if msg is None:
                # 超时还没收到新消息，说明当前缓冲区已读空，提前结束本次轮询
                break

            mtype = msg.get_type()
            if mtype == "HEARTBEAT":
                # 只处理目标飞控发来的心跳（过滤掉地面站或其他设备的广播心跳）
                if msg.get_srcSystem() == self.target_system:
                    self._update_from_heartbeat(msg)

            elif mtype == "LOCAL_POSITION_NED":
                # 【最高优先级位置源】LOCAL_POSITION_NED（局部北-东-地坐标系，单位：米 / m/s）
                # 重要提示：NED 中 D = Down（向下为正），飞机往上飞 5 米时 msg.z = -5.0！
                # 因此这里取负号转换：相对高度 alt_m = -z，上升速度 vz_mps = -vz（向上为正，更符合直觉）
                with self._lock:
                    self.pos_x = float(msg.x)
                    self.pos_y = float(msg.y)
                    self.alt_m = -float(msg.z)
                    self.vz_mps = -float(msg.vz)
                    self.alt_source = "LOCAL_POSITION_NED"

            elif mtype == "GLOBAL_POSITION_INT":
                # 【备用高度源 1】全球定位融合消息（仅当尚未收到 LOCAL_POSITION_NED 时使用）
                # 协议规定：relative_alt 单位是毫米（需除以 1000 变米），vz 单位是厘米/秒且向下为正（需取负再除以 100）
                with self._lock:
                    if self.alt_source != "LOCAL_POSITION_NED":
                        self.alt_m = float(msg.relative_alt) / 1000.0
                        self.vz_mps = -float(msg.vz) / 100.0
                        self.alt_source = "GLOBAL_POSITION_INT"

            elif mtype == "VFR_HUD":
                # 【备用高度源 2】平显仪表数据（仅当前两种消息都还没收到时作为兜底）
                with self._lock:
                    if self.alt_source == "":
                        self.alt_m = float(msg.alt)
                        self.vz_mps = float(msg.climb)
                        self.alt_source = "VFR_HUD"

            elif mtype == "STATUSTEXT":
                # 飞控主动上报的文本提示或告警信息（例如“GPS 已定位”、“解锁失败原因”等）
                text = getattr(msg, "text", "")
                if isinstance(text, bytes):
                    text = text.decode("utf-8", errors="ignore")
                print(f"  [飞控消息] {text.strip()}")

    def send_command_long(
        self,
        command: int,
        p1: float = 0.0,
        p2: float = 0.0,
        p3: float = 0.0,
        p4: float = 0.0,
        p5: float = 0.0,
        p6: float = 0.0,
        p7: float = 0.0,
        wait_ack: bool = True,
        ack_timeout: float = 3.0,
        label: str = "",
    ) -> Optional[int]:
        """
        通用指令发送函数：发送 MAVLink COMMAND_LONG (消息号 76)，并可选择等待飞控回执 COMMAND_ACK (77)。

        通俗理解：
        COMMAND_LONG 就像是给飞控发一张“标准表格”，表格里有一个指令编号（command）和最多
        7 个数字参数（p1~p7）。比如切模式、解锁、起飞、降落全都是用这张表发出去的。

        参数说明：
          command     : MAVLink 指令编号（如 176=切模式、400=解锁、22=起飞、21=降落）
          p1 ~ p7     : 该指令对应的 7 个浮点参数，不用的参数默认填 0.0
          wait_ack    : 是否等待飞控返回 COMMAND_ACK 确认回执
          ack_timeout : 等待回执的超时时间（秒）
          label       : 打印日志用的可读标签名（如 "ARM"、"NAV_TAKEOFF(5.0m)"）

        返回值：
          收到回执时返回结果码（0 表示成功 ACCEPTED）；不等待或超时则返回 None。
        """
        assert self.master is not None
        tag = label or f"CMD({command})"

        # 发送 COMMAND_LONG 数据包（第 4 个参数 confirmation 填 0 表示首次发送）
        self.master.mav.command_long_send(
            self.target_system,
            self.target_component,
            command,
            0,
            float(p1),
            float(p2),
            float(p3),
            float(p4),
            float(p5),
            float(p6),
            float(p7),
        )
        if not wait_ack:
            return None

        # 等待飞控返回对应 command 编号的 COMMAND_ACK 回执
        # 注意：在等待回执期间，也顺手解析心跳、位置和文本消息，避免丢失重要遥测
        deadline = time.time() + ack_timeout
        while time.time() < deadline:
            msg = self.master.recv_match(
                type=["COMMAND_ACK", "HEARTBEAT", "LOCAL_POSITION_NED", "STATUSTEXT"],
                blocking=True,
                timeout=max(0.05, deadline - time.time()),
            )
            if msg is None:
                continue
            mtype = msg.get_type()
            if mtype == "COMMAND_ACK" and msg.command == command:
                res_str = MAV_RESULT_TEXT.get(msg.result, f"CODE={msg.result}")
                print(f"[指令回执] {tag} -> {res_str}")
                return int(msg.result)
            elif mtype == "HEARTBEAT" and msg.get_srcSystem() == self.target_system:
                self._update_from_heartbeat(msg)
            elif mtype == "LOCAL_POSITION_NED":
                with self._lock:
                    self.pos_x = float(msg.x)
                    self.pos_y = float(msg.y)
                    self.alt_m = -float(msg.z)
                    self.vz_mps = -float(msg.vz)
                    self.alt_source = "LOCAL_POSITION_NED"
            elif mtype == "STATUSTEXT":
                text = getattr(msg, "text", "")
                if isinstance(text, bytes):
                    text = text.decode("utf-8", errors="ignore")
                print(f"  [飞控消息] {text.strip()}")

        print(f"[警告] {tag} 等待 COMMAND_ACK 超时（{ack_timeout:.1f}s）")
        return None

    def set_mode(self, main_mode: int, sub_mode: int = 0) -> Optional[int]:
        """
        通过 MAV_CMD_DO_SET_MODE (176) 切换飞控飞行模式。

        参数说明：
          main_mode : 主模式编号（例如 ACFLY_MAIN_MODE_OFFBOARD = 6）
          sub_mode  : 子模式编号（默认 0）
        """
        print(f"[切模式] 请求切换飞行模式: main_mode={main_mode}, sub_mode={sub_mode}")
        return self.send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            p1=float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),  # 启用自定义模式位
            p2=float(main_mode),                                          # 主模式号
            p3=float(sub_mode),                                           # 子模式号
            label=f"DO_SET_MODE(main={main_mode}, sub={sub_mode})",
        )

    def arm(self, force: bool = False) -> Optional[int]:
        """
        发送电机解锁指令 MAV_CMD_COMPONENT_ARM_DISARM (400)。

        参数说明：
          force : 是否强制解锁。False（默认）会经过飞控安全检查；
                  True 会填入 MAVLink 强制解锁魔数 21196.0（真机慎用！）。
        """
        print("[解锁] 发送解锁指令 (ARM) ...")
        return self.send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            p1=1.0,                         # 1.0 = 解锁 (ARM)，0.0 = 上锁 (DISARM)
            p2=21196.0 if force else 0.0,   # 0.0 = 正常安全解锁，21196.0 = 强制解锁
            label="ARM",
        )

    def takeoff_command(self, altitude_m: float) -> Optional[int]:
        """
        发送自动起飞指令 MAV_CMD_NAV_TAKEOFF (22)。

        参数说明：
          altitude_m : 目标起飞高度（米，正数），放在第 7 个参数 p7 中。
        注意：
          ACFly 飞控解析此指令时要求 p1~p6 为有限浮点数，不可传入 float('nan')，因此全填 0.0。
        """
        print(f"[起飞] 发送 MAV_CMD_NAV_TAKEOFF，目标高度 = {altitude_m:.2f} m ...")
        return self.send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            p1=0.0,         # 最小俯仰角（多旋翼不使用，填 0.0）
            p2=0.0,         # 保留字段
            p3=0.0,         # 保留字段
            p4=0.0,         # 目标偏航角（ACFly 要求有限浮点数，不可传 NaN）
            p5=0.0,         # 目标纬度（0 表示原地起飞）
            p6=0.0,         # 目标经度（0 表示原地起飞）
            p7=altitude_m,  # 目标起飞高度（单位：米）
            label=f"NAV_TAKEOFF({altitude_m:.1f}m)",
        )

    def land_command(self) -> Optional[int]:
        """
        发送原地自动降落指令 MAV_CMD_NAV_LAND (21)。
        收到该指令后，飞控会接管下降过程，触地后自动停桨上锁。
        """
        print("[降落] 发送 MAV_CMD_NAV_LAND，开始自动降落 ...")
        return self.send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            p1=0.0,         # 复飞高度（默认 0）
            p2=0.0,         # 精准降落模式（0=普通降落）
            p3=0.0,         # 保留字段
            p4=0.0,         # 目标偏航角（ACFly 要求有限浮点数，不可传 NaN）
            p5=0.0,         # 降落纬度（0 表示当前位置原地降落）
            p6=0.0,         # 降落经度（0 表示当前位置原地降落）
            p7=0.0,         # 地面高度偏移
            label="NAV_LAND",
        )

    def send_local_position_ned(self, x: float, y: float, z: float) -> None:
        """
        发送目标位置设定点 SET_POSITION_TARGET_LOCAL_NED (消息号 84)。

        两大作用：
          1. 告诉飞控要飞到/悬停在哪个局部坐标点 (x, y, z)；
          2. 持续“喂狗”——ACFly 的 OFFBOARD 模式有约 2 秒看门狗，如果超过 2 秒收不到
             外部控制指令，飞控会判定机载电脑掉线并退出控制/自动上锁。

        坐标系注意：
          LOCAL_NED 是“北-东-地”坐标系（North-East-Down），z 轴朝向地心（向下为正）！
          因此：地面高度 0 米 -> z = 0.0；空中 5 米高度 -> z = -5.0。
        """
        assert self.master is not None

        # type_mask（类型掩码）用来告诉飞控：下面一堆参数里“哪些要生效，哪些要忽略”。
        # 规则：某一位写 0 表示【启用】，写 1 表示【忽略】！（注意：0 是启用，1 是忽略，别记反）
        # 二进制从右往左（第 0 位 -> 第 11 位）逐位拆解：
        #   bit 0, 1, 2 (x, y, z 位置)       = 0, 0, 0  -> 启用位置控制！
        #   bit 3, 4, 5 (vx, vy, vz 速度)    = 1, 1, 1  -> 忽略速度参数
        #   bit 6, 7, 8 (afx, afy, afz 加速度)= 1, 1, 1  -> 忽略加速度参数
        #   bit 9       (是否为力控制)        = 0        -> 不是力控制
        #   bit 10      (yaw 偏航角)          = 1        -> 忽略偏航角，保持当前机头朝向
        #   bit 11      (yaw_rate 偏航角速度) = 1        -> 忽略偏航角速度
        # 组合起来即 0b0000_1101_1111_1000（十六进制 0x0DF8）
        type_mask = 0b0000_1101_1111_1000

        self.master.mav.set_position_target_local_ned_send(
            0,                                      # time_boot_ms：时间戳（填 0 由飞控自行处理）
            self.target_system,                     # 目标飞控系统 ID
            self.target_component,                  # 目标飞控组件 ID
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,    # 使用局部北-东-地坐标系
            type_mask,                              # 掩码：只启用 x, y, z 位置
            float(x),                               # 目标北向位置 X (m)
            float(y),                               # 目标东向位置 Y (m)
            float(z),                               # 目标地向位置 Z (m，空中 5m 应传 -5.0)
            0.0, 0.0, 0.0,                          # vx, vy, vz（已被掩码忽略）
            0.0, 0.0, 0.0,                          # afx, afy, afz（已被掩码忽略）
            0.0, 0.0,                               # yaw, yaw_rate（已被掩码忽略）
        )

    def wait_landed(self, timeout: float = 45.0) -> bool:
        """
        持续监测下降过程，直到确认无人机安全着陆并上锁（或超时返回 False）。

        采用双重着陆判定策略：
          - 判定 1（主判定）：下达降落至少 3 秒后，飞控已自动上锁（armed=False）且高度 < 0.5m；
          - 判定 2（兜底判定）：高度持续 < 0.18m 且垂直速度 < 0.12 m/s 保持 6 秒，且已上锁。
        """
        print(f"[降落] 监测下降过程，等待着陆并自动上锁（超时 {timeout:.0f}s）...")
        start = time.time()
        last_print = 0.0                        # 控制每秒只打印一次日志，防止刷屏
        low_alt_since: Optional[float] = None   # 记录飞机开始“贴地静止”的起始时刻

        while time.time() - start < timeout:
            # 每 0.1 秒刷新一次遥测状态
            self.poll_telemetry(0.1)
            now = time.time()
            alt = self.alt_m

            # 每隔 1 秒在终端打印一次当前下降进度
            if now - last_print >= 1.0:
                alt_str = f"{alt:.2f} m" if alt is not None else "未知"
                print(
                    f"  [降落] t={now - start:4.1f}s | 高度: {alt_str} | "
                    f"垂直速度: {self.vz_mps:+.2f} m/s | armed={self.armed} | mode=0x{self.custom_mode:X}"
                )
                last_print = now

            # 判定 1：开始降落已满 3 秒 + 飞控已自动上锁 + 高度贴近地面（< 0.5m）
            if (now - start >= 3.0) and (not self.armed) and (alt is not None and alt < 0.5):
                print(f"[降落] 飞控已自动上锁，安全着陆（高度 {alt:.2f} m）✓")
                return True

            # 判定 2：持续 6 秒贴地（< 0.18m）且基本静止（|vz| < 0.12 m/s）并已上锁（兜底保险）
            if alt is not None and alt < 0.18 and abs(self.vz_mps) < 0.12:
                if low_alt_since is None:
                    low_alt_since = now
                elif now - low_alt_since >= 6.0 and not self.armed:
                    print(f"[降落] 高度稳定在 {alt:.2f} m，判定已着陆 ✓")
                    return True
            else:
                # 只要高度或速度超出阈值，就重置静止计时器
                low_alt_since = None

        print("[警告] 降落等待超时，请在仿真界面确认飞机状态。")
        return False


def run_takeoff_and_land(
    ctrl: AcflyMavlinkController,
    target_alt: float,
    hover_sec: float,
    skip_mode: bool,
) -> None:
    """
    执行完整的自动起降飞行任务流程：
      切 OFFBOARD 模式 -> 解锁电机 -> 发送起飞指令 -> 持续推流并等待爬升到目标高度
      -> 空中悬停指定秒数 -> 发送自动降落指令 -> 等待着陆上锁

    参数说明：
      ctrl       : 已连接成功的 AcflyMavlinkController 控制器实例
      target_alt : 目标飞行高度（正数，单位：米，例如 5.0）
      hover_sec  : 到达目标高度后的悬停时长（单位：秒，例如 5.0）
      skip_mode  : 为 True 时跳过自动切换 OFFBOARD 模式的步骤
    """
    # 记录起飞前的水平坐标 (home_x, home_y)，保证飞机在原地正上方垂直爬升和悬停
    home_x, home_y = ctrl.pos_x, ctrl.pos_y
    # 转换为 NED 坐标系的 Z 值（向上飞 5 米 -> NED 中 Z = -5.0）
    target_z_ned = -abs(target_alt)

    # ---------- 第 1 步：切换至 OFFBOARD 外部控制模式 (0x60000) ----------
    if not skip_mode:
        ctrl.set_mode(ACFLY_MAIN_MODE_OFFBOARD)
        time.sleep(0.2)  # 留一点缓冲时间让飞控完成模式状态机切换

    # ---------- 第 2 步：解锁电机 (ARM) ----------
    ctrl.arm()
    time.sleep(0.2)      # 等待解锁生效

    # ---------- 第 3 步：发送起飞指令 MAV_CMD_NAV_TAKEOFF ----------
    ctrl.takeoff_command(target_alt)

    # ---------- 第 4 步：电机预热与爬升监测（10 Hz 持续喂狗） ----------
    # 说明：ACFly 收到起飞指令后，电机会先怠速预热约 5 秒再正式拉升。
    # 整个过程中我们必须以 10 Hz 持续发送目标位置，喂狗 2 秒看门狗，否则飞控会自动上锁！
    print(f"[爬升] 电机预热并起飞至 {target_alt:.2f} m（约 5 秒预热后开始上升）...")
    t0 = time.time()
    last_print = 0.0
    reached = False

    while time.time() - t0 < 40.0:  # 最长等待 40 秒爬升超时保护
        # 发送目标位置点 (home_x, home_y, -target_alt)
        ctrl.send_local_position_ned(home_x, home_y, target_z_ned)
        # 接收 0.1 秒遥测（既更新高度，又刚好构成 1/0.1s = 10 Hz 的发送频率）
        ctrl.poll_telemetry(0.1)
        now = time.time()
        alt = ctrl.alt_m

        # 每秒打印一次当前爬升状态
        if now - last_print >= 1.0:
            alt_str = f"{alt:.2f} m" if alt is not None else "未知"
            print(
                f"  [爬升] t={now - t0:4.1f}s | 高度: {alt_str} | "
                f"垂直速度: {ctrl.vz_mps:+.2f} m/s | armed={ctrl.armed} | mode=0x{ctrl.custom_mode:X}"
            )
            last_print = now

        # 到达判定：留出 0.30 米的误差容忍度（例如目标 5.0m，飞到 >= 4.70m 即视为到达）
        if alt is not None and alt >= target_alt - 0.30:
            print(f"[爬升] 已到达目标高度 {alt:.2f} m ✓")
            reached = True
            break

        # 异常检测：如果起飞 6 秒后电机反而变成上锁状态，说明解锁/起飞被飞控安全机制打断
        if (now - t0 > 6.0) and (not ctrl.armed):
            raise RuntimeError("起飞过程中飞控意外上锁，请检查定位（是否已勾选 GPS）及飞控状态。")

    if not reached:
        print(f"[警告] 爬升等待超时（当前高度: {ctrl.alt_m} m），将执行降落。")

    # ---------- 第 5 步：高空定点悬停（继续以 10 Hz 发送目标位置） ----------
    print(f"[悬停] 在 {target_alt:.1f} m 高空悬停 {hover_sec:.1f} 秒...")
    hover_end = time.time() + hover_sec
    last_print = 0.0
    while time.time() < hover_end:
        ctrl.send_local_position_ned(home_x, home_y, target_z_ned)
        ctrl.poll_telemetry(0.1)
        now = time.time()
        if now - last_print >= 1.0:
            alt_str = f"{ctrl.alt_m:.2f} m" if ctrl.alt_m is not None else "未知"
            print(
                f"  [悬停] 高度: {alt_str} | 垂直速度: {ctrl.vz_mps:+.2f} m/s | "
                f"剩余: {max(0.0, hover_end - now):.1f}s"
            )
            last_print = now

    # ---------- 第 6 步：停止位置推流并发送自动降落指令 MAV_CMD_NAV_LAND ----------
    # 退出上面的 while 循环后不再发送位置目标，改为下发降落指令并监测直至安全着陆上锁
    ctrl.land_command()
    ctrl.wait_landed(timeout=45.0)


def parse_args() -> argparse.Namespace:
    """
    定义并解析命令行参数，方便在不修改源码的情况下调整高度、悬停时间和连接方式。
    """
    parser = argparse.ArgumentParser(
        description="ACFly MAVLink 起飞至 5 米高空并自动降落控制程序"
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
        help="目标起飞高度（单位：米，默认 5.0）",
    )
    parser.add_argument(
        "--hover",
        type=float,
        default=5.0,
        help="到达目标高度后的悬停时间（单位：秒，默认 5.0）",
    )
    parser.add_argument(
        "--skip-mode",
        action="store_true",
        help="跳过自动切入 OFFBOARD 模式步骤（当你已手动切好模式时使用）",
    )
    return parser.parse_args()


def main() -> None:
    """
    程序主入口：负责参数读取、建立连接、执行任务、处理 Ctrl+C 紧急降落以及最后的资源清理。
    """
    # 1. 读取命令行参数并创建控制器对象
    args = parse_args()
    ctrl = AcflyMavlinkController(connect_str=args.connect, baud=args.baud)

    try:
        # 2. 连接飞控（通过 FlightSim TCP 转发或直接串口）
        ctrl.connect(timeout=15.0)
        print("==================================================")
        print(f"任务开始：起飞至 {args.alt:.1f} 米 -> 悬停 {args.hover:.1f} 秒 -> 自动降落")
        print(f"连接地址：{args.connect}")
        print("提示：随时按 Ctrl+C 可触发紧急降落！")
        print("==================================================")

        # 3. 执行“起飞 -> 悬停 -> 降落”核心任务
        run_takeoff_and_land(ctrl, args.alt, args.hover, args.skip_mode)
        print("[完成] 起飞 5 米并降落任务全部执行完毕！")

    except KeyboardInterrupt:
        # 安全保护机制：用户在终端按下 Ctrl+C 时，不直接撒手不管，而是立刻向飞控发降落指令！
        print("\n[中断] 检测到 Ctrl+C，正在发送紧急降落指令 MAV_CMD_NAV_LAND ...")
        if ctrl.master is not None:
            try:
                ctrl.land_command()
            except Exception as exc:
                print(f"[警告] 发送紧急降落指令失败: {exc}")

    except Exception as exc:
        # 捕获超时、意外上锁等其他运行时错误，打印清晰报错信息后以非零状态码退出
        print(f"[异常] {exc}")
        sys.exit(1)

    finally:
        # 无论任务成功、报错还是被 Ctrl+C 中断，最终都会关闭后台线程和通信端口
        ctrl.close()


# Python 标准惯例：只有直接运行本文件时才执行 main()；
# 如果以后有其他控制脚本通过 `from acfly_takeoff_land import AcflyMavlinkController` 复用这个类，
# 这里的代码不会自动起飞，非常方便二次开发！
if __name__ == "__main__":
    main()
