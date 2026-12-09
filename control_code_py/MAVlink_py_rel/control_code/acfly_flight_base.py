from __future__ import annotations

import math
import os
import signal
import sys
import time
from typing import Any, Optional

_HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG_PATH = os.path.join(_HERE, "flight_config.yaml")
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from acfly_mavlink import (  # noqa: E402
    ACFLY_MAIN_MODE_OFFBOARD,
    AcflyMavlinkClient,
    FlightCsvLogger,
    wrap_pi,
)


def _parse_yaml_scalar(raw: str) -> Any:
    """无 PyYAML 依赖时的轻量标量解析（支持引号字符串、bool、null、int/十六进制、float）。"""
    val = raw.strip()
    if not val:
        return None
    if (val.startswith('"') and val.endswith('"')) or (val.startswith("'") and val.endswith("'")):
        return val[1:-1]
    low = val.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    if low in ("null", "none", "~"):
        return None
    try:
        return int(val, 0)
    except ValueError:
        pass
    try:
        return float(val)
    except ValueError:
        return val


def _strip_yaml_comment(line: str) -> str:
    in_single = False
    in_double = False
    for idx, ch in enumerate(line):
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "#" and not in_single and not in_double:
            return line[:idx]
    return line


def _load_simple_yaml(text: str) -> dict[str, Any]:
    """轻量二级 YAML 解析器（当环境未安装 PyYAML 时自动启用）。"""
    data: dict[str, Any] = {}
    section: Optional[str] = None
    for raw_line in text.splitlines():
        clean = _strip_yaml_comment(raw_line).rstrip()
        if not clean.strip():
            continue
        indent = len(clean) - len(clean.lstrip(" "))
        if ":" not in clean:
            continue
        key, rest = clean.lstrip(" ").split(":", 1)
        key = key.strip()
        rest = rest.strip()
        if indent == 0:
            if rest == "":
                data[key] = {}
                section = key
            else:
                data[key] = _parse_yaml_scalar(rest)
                section = None
        elif section is not None and isinstance(data.get(section), dict):
            data[section][key] = _parse_yaml_scalar(rest)
    return data


def load_flight_config(config_path: Optional[str] = None) -> dict[str, Any]:
    """读取 flight_config.yaml 参数配置（优先用 PyYAML，未安装时自动回退内置解析器）。"""
    path = DEFAULT_CONFIG_PATH if config_path is None else config_path
    if not path or not os.path.isfile(path):
        if config_path is not None:
            raise FileNotFoundError(f"未找到配置文件: {path}")
        return {}
    with open(path, "r", encoding="utf-8") as f:
        text = f.read()
    try:
        import yaml  # type: ignore

        loaded = yaml.safe_load(text)
        return loaded if isinstance(loaded, dict) else {}
    except ImportError:
        return _load_simple_yaml(text)


class FlightAbortError(RuntimeError):
    """任务中止异常（如飞手切出 OFFBOARD 接管、意外上锁或心跳断流）。"""


class FlightSafeLanded(RuntimeError):
    """触发核心安全保护（围栏/超时/定位断流）并已完成安全降落时抛出，用于跳过后续航段。"""


# ==================== 1. 底层坐标映射与指令封装 ====================
class _LowLevelControl:
    """封装固定 R(-frame_yaw) 坐标逆补偿与 0x0DF8 / 0x05F8 帧发送。"""

    def __init__(self, mav: AcflyMavlinkClient, compensate_acfly_yaw: bool = True) -> None:
        self.mav = mav
        self.compensate_acfly_yaw = compensate_acfly_yaw
        # 任务启动时锁存一次，整次飞行固定不变，避免原地转向时悬停点跟着摆动
        self.frame_yaw_rad: Optional[float] = None

    def set_frame_yaw(self, yaw_rad: float) -> None:
        self.frame_yaw_rad = float(yaw_rad)

    def _ned_to_cmd_xy(self, x_ned: float, y_ned: float) -> tuple[float, float]:
        if not self.compensate_acfly_yaw:
            return x_ned, y_ned
        yaw = self.frame_yaw_rad if self.frame_yaw_rad is not None else self.mav.telemetry.yaw_rad
        if yaw is None or not math.isfinite(yaw):
            return x_ned, y_ned
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * x_ned + s * y_ned, -s * x_ned + c * y_ned)

    def hold_zero_vel(self) -> None:
        """地面待命预热：发送零速帧 (0x0DC7)。"""
        self.mav.send_local_velocity_ned_lock_yaw(0.0, 0.0, 0.0)

    def send_pos_lock_yaw(self, x_ned: float, y_ned: float, z_ned: float) -> None:
        """发送纯位置帧 (0x0DF8：飞控原生锁航向)。"""
        cx, cy = self._ned_to_cmd_xy(x_ned, y_ned)
        self.mav.send_local_position_ned(cx, cy, z_ned)

    def send_pos_yawrate(self, x_ned: float, y_ned: float, z_ned: float, yaw_rate_radps: float) -> None:
        """发送锁点 + 偏航角速度帧 (0x05F8：正值顺时针右转，免疫绝对偏航零偏)。"""
        cx, cy = self._ned_to_cmd_xy(x_ned, y_ned)
        self.mav.send_local_position_ned_yawrate(cx, cy, z_ned, yaw_rate_radps)


# ==================== 2. 平滑直线轨迹生成器（梯形加减速 + Leash 牵引绳） ====================
class _SmoothLineTrajectory:
    """3D 直线梯形平滑参考点生成器：机身落后超过 leash_m 时暂缓推进参考点，防止过冲。"""

    def __init__(
        self,
        speed_mps: float = 0.30,
        accel_mps2: float = 0.40,
        decel_mps2: float = 0.40,
        leash_m: float = 0.35,
    ) -> None:
        self.speed_mps = max(0.05, speed_mps)
        self.accel_mps2 = max(0.10, accel_mps2)
        self.decel_mps2 = max(0.10, decel_mps2)
        self.leash_m = max(0.15, leash_m)

        self.done = True
        self.start_x = self.start_y = self.start_z = 0.0
        self.tgt_x = self.tgt_y = self.tgt_z = 0.0
        self.ux = self.uy = self.uz = 0.0
        self.seg_len = self.s = self.sdot = 0.0
        self.ref_x = self.ref_y = self.ref_z = 0.0
        self.last_time = 0.0

    def start(
        self,
        cur_x: float,
        cur_y: float,
        cur_z: float,
        tgt_x: float,
        tgt_y: float,
        tgt_z: float,
        now: float,
        speed_mps: Optional[float] = None,
    ) -> None:
        if speed_mps is not None:
            self.speed_mps = max(0.05, speed_mps)
        self.start_x, self.start_y, self.start_z = cur_x, cur_y, cur_z
        self.tgt_x, self.tgt_y, self.tgt_z = tgt_x, tgt_y, tgt_z
        dx, dy, dz = tgt_x - cur_x, tgt_y - cur_y, tgt_z - cur_z
        self.seg_len = math.sqrt(dx * dx + dy * dy + dz * dz)
        if self.seg_len > 1e-6:
            self.ux, self.uy, self.uz = dx / self.seg_len, dy / self.seg_len, dz / self.seg_len
            self.done = False
        else:
            self.ux = self.uy = self.uz = 0.0
            self.done = True
        self.s = 0.0
        self.sdot = 0.0
        self.ref_x, self.ref_y, self.ref_z = cur_x, cur_y, cur_z
        self.last_time = now

    def step(self, cur_x: float, cur_y: float, cur_z: float, now: float) -> tuple[float, float, float, bool]:
        if self.done:
            return self.tgt_x, self.tgt_y, self.tgt_z, True

        dt = max(0.0, min(0.1, now - self.last_time))
        self.last_time = now
        if dt <= 1e-6:
            return self.ref_x, self.ref_y, self.ref_z, False

        remaining = self.seg_len - self.s
        if remaining <= 1e-3:
            self.done = True
            self.ref_x, self.ref_y, self.ref_z = self.tgt_x, self.tgt_y, self.tgt_z
            return self.ref_x, self.ref_y, self.ref_z, True

        adt = self.decel_mps2 * dt
        v_brake = -adt + math.sqrt(adt * adt + 2.0 * self.decel_mps2 * remaining)
        v_des = min(self.speed_mps, v_brake)

        lag = math.sqrt((self.ref_x - cur_x) ** 2 + (self.ref_y - cur_y) ** 2 + (self.ref_z - cur_z) ** 2)
        if lag > self.leash_m:
            v_des = 0.0

        dv = max(-self.accel_mps2 * dt, min(self.accel_mps2 * dt, v_des - self.sdot))
        self.sdot = max(0.0, self.sdot + dv)
        ds = self.sdot * dt
        if ds >= remaining:
            self.s = self.seg_len
            self.sdot = 0.0
            self.done = True
            self.ref_x, self.ref_y, self.ref_z = self.tgt_x, self.tgt_y, self.tgt_z
        else:
            self.s += ds
            self.ref_x = self.start_x + self.ux * self.s
            self.ref_y = self.start_y + self.uy * self.s
            self.ref_z = self.start_z + self.uz * self.s
        return self.ref_x, self.ref_y, self.ref_z, self.done


# ==================== 3. 对外高层飞行控制接口 ====================
class AcflyFlightController:
    """
    ACFly 精简高层飞控接口（内部自动运行 50Hz 控制环 + 核心安全保护 + CSV 日志）。

    典型用法：
        with AcflyFlightController(connect="/dev/ttyS0") as drone:
            drone.wait_offboard_and_arm()
            drone.takeoff(alt=1.0)
            drone.fly_to(forward=1.0, left=0.0)
            drone.turn_to(90)
            drone.land()
    """

    def __init__(
        self,
        connect: str = "/dev/ttyS0",
        baud: int = 921600,
        speed_mps: float = 0.30,
        climb_speed_mps: float = 0.35,
        max_yaw_rate_radps: float = 0.45,
        pos_tol_m: float = 0.20,
        alt_tol_m: float = 0.20,
        yaw_tol_deg: float = 5.0,
        arrive_vel_mps: float = 0.20,
        settle_s: float = 0.50,
        max_alt_m: float = 2.50,
        max_radius_m: float = 3.00,
        traj_accel_mps2: float = 0.40,
        traj_decel_mps2: float = 0.40,
        traj_leash_m: float = 0.35,
        yaw_kp: float = 1.2,
        yaw_deadband_deg: float = 2.5,
        yaw_min_creep_radps: float = 0.12,
        takeoff_timeout_s: float = 30.0,
        waypoint_timeout_s: float = 25.0,
        turn_timeout_s: float = 15.0,
        compensate_acfly_yaw: bool = True,
        offboard_mode: int = ACFLY_MAIN_MODE_OFFBOARD,
        control_hz: float = 50.0,
        log_dir: Optional[str] = "logs",
        log_prefix: str = "acfly_mission",
        verbose: bool = False,
    ) -> None:
        self.mav = AcflyMavlinkClient(
            connect_str=connect,
            baud=baud,
            offboard_mode_arg=offboard_mode,
        )
        self.ctrl = _LowLevelControl(self.mav, compensate_acfly_yaw=compensate_acfly_yaw)
        self.logger = FlightCsvLogger(enabled=bool(log_dir), log_dir=log_dir or "logs")
        self._log_prefix = log_prefix

        self.speed_mps = max(0.05, speed_mps)
        self.climb_speed_mps = max(0.10, climb_speed_mps)
        self.max_yaw_rate_radps = max(0.10, abs(max_yaw_rate_radps))
        self.pos_tol_m = pos_tol_m
        self.alt_tol_m = alt_tol_m
        self.yaw_tol_deg = max(1.0, abs(yaw_tol_deg))
        self.arrive_vel_mps = arrive_vel_mps
        self.settle_s = settle_s
        self.max_alt_m = max_alt_m
        self.max_radius_m = max_radius_m
        self.traj_accel_mps2 = max(0.10, traj_accel_mps2)
        self.traj_decel_mps2 = max(0.10, traj_decel_mps2)
        self.traj_leash_m = max(0.15, traj_leash_m)
        self.yaw_kp = max(0.1, yaw_kp)
        self.yaw_deadband_deg = max(0.5, abs(yaw_deadband_deg))
        self.yaw_min_creep_radps = max(0.02, abs(yaw_min_creep_radps))
        self.takeoff_timeout_s = max(1.0, takeoff_timeout_s)
        self.waypoint_timeout_s = max(1.0, waypoint_timeout_s)
        self.turn_timeout_s = max(1.0, turn_timeout_s)
        self.control_dt = 1.0 / max(10.0, control_hz)
        self.verbose = verbose

        # 基准原点与当前悬停锁定点（NED）
        self.home_valid = False
        self.home_x = self.home_y = self.home_z_ned = 0.0
        self.takeoff_yaw_rad = 0.0
        self._origin_x = self._origin_y = self._origin_z_ned = 0.0
        self._hold_x = self._hold_y = self._hold_z_ned = 0.0
        self._in_safe_land = False
        self._prev_sigterm = None

    @classmethod
    def from_config(
        cls,
        config_path: Optional[str] = None,
        overrides: Optional[dict[str, Any]] = None,
        log_prefix: str = "acfly_mission",
    ) -> "AcflyFlightController":
        """从 flight_config.yaml 构建飞控控制器（支持 overrides 覆盖任意构造参数）。"""
        cfg = load_flight_config(config_path)
        conn = cfg.get("connection") or {}
        spd = cfg.get("speed") or {}
        safe = cfg.get("safety") or {}
        log_cfg = cfg.get("logging") or {}
        arr = cfg.get("arrival") or {}
        traj = cfg.get("trajectory") or {}
        tout = cfg.get("timeouts") or {}
        adv = cfg.get("advanced") or {}

        log_enabled = log_cfg.get("enabled", True)
        log_dir = (log_cfg.get("log_dir", "logs") if log_enabled else None)
        offboard_raw = adv.get("offboard_mode", ACFLY_MAIN_MODE_OFFBOARD)
        offboard_mode = int(offboard_raw, 0) if isinstance(offboard_raw, str) else int(offboard_raw)

        kwargs: dict[str, Any] = {
            "connect": str(conn.get("connect", "/dev/ttyS0")),
            "baud": int(conn.get("baud", 921600)),
            "speed_mps": float(spd.get("cruise_mps", 0.30)),
            "climb_speed_mps": float(spd.get("climb_mps", 0.35)),
            "max_yaw_rate_radps": float(spd.get("max_yaw_rate_radps", 0.45)),
            "pos_tol_m": float(arr.get("pos_tol_m", 0.20)),
            "alt_tol_m": float(arr.get("alt_tol_m", 0.20)),
            "yaw_tol_deg": float(arr.get("yaw_tol_deg", 5.0)),
            "arrive_vel_mps": float(arr.get("arrive_vel_mps", 0.20)),
            "settle_s": float(arr.get("settle_s", 0.50)),
            "max_alt_m": float(safe.get("max_alt_m", 2.50)),
            "max_radius_m": float(safe.get("max_radius_m", 3.00)),
            "traj_accel_mps2": float(traj.get("accel_mps2", 0.40)),
            "traj_decel_mps2": float(traj.get("decel_mps2", 0.40)),
            "traj_leash_m": float(traj.get("leash_m", 0.35)),
            "yaw_kp": float(traj.get("yaw_kp", 1.2)),
            "yaw_deadband_deg": float(traj.get("yaw_deadband_deg", 2.5)),
            "yaw_min_creep_radps": float(traj.get("yaw_min_creep_radps", 0.12)),
            "takeoff_timeout_s": float(tout.get("takeoff_s", 30.0)),
            "waypoint_timeout_s": float(tout.get("waypoint_s", 25.0)),
            "turn_timeout_s": float(tout.get("turn_s", 15.0)),
            "compensate_acfly_yaw": bool(adv.get("compensate_acfly_yaw", True)),
            "offboard_mode": offboard_mode,
            "control_hz": float(adv.get("control_hz", 50.0)),
            "log_dir": log_dir,
            "log_prefix": log_prefix,
            "verbose": bool(log_cfg.get("verbose", False)),
        }
        if overrides:
            for k, v in overrides.items():
                if v is not None or k == "log_dir":
                    kwargs[k] = v
        return cls(**kwargs)

    # ---------- 上下文管理（自动建链、关闭与 Ctrl+C 紧急降落） ----------
    def connect(self, timeout: float = 15.0) -> None:
        self.mav.connect(timeout=timeout)
        self.logger.start(self._log_prefix)

    def close(self) -> None:
        self.mav.close()
        self.logger.close()

    def __enter__(self) -> "AcflyFlightController":
        def _on_sigterm(_signum, _frame):
            raise KeyboardInterrupt()

        self._prev_sigterm = signal.signal(signal.SIGTERM, _on_sigterm)
        self.connect()
        return self

    def __exit__(self, exc_type, _exc_val, _exc_tb) -> bool:
        try:
            if exc_type is KeyboardInterrupt:
                self._emergency_land_on_interrupt()
        finally:
            self.close()
            if self._prev_sigterm is not None:
                signal.signal(signal.SIGTERM, self._prev_sigterm)
        # KeyboardInterrupt / FlightAbortError / FlightSafeLanded 均打印清晰原因后交由上层退出
        return False

    # ---------- 遥测查询与单拍节拍器 ----------
    def get_pose(self) -> tuple[float, float, float, float]:
        """返回当前 (x_ned, y_ned, 相对起飞点高度m, 当前航向度)。"""
        t = self.mav.telemetry
        rel_alt = (self.home_z_ned - t.pos_z) if self.home_valid else -t.pos_z
        yaw_deg = math.degrees(t.yaw_rad) if t.yaw_rad is not None else 0.0
        return t.pos_x, t.pos_y, rel_alt, yaw_deg

    def _state_fresh(self, now: float) -> bool:
        t = self.mav.telemetry
        return t.heartbeat_count > 0 and (now - t.last_heartbeat_mono) <= 2.0

    def _odom_fresh(self, now: float) -> bool:
        t = self.mav.telemetry
        return (
            t.has_local_pos
            and t.has_attitude
            and t.yaw_rad is not None
            and (now - t.last_local_pos_mono) <= 0.5
            and (now - t.last_attitude_mono) <= 0.5
        )

    def _tick_poll(self, tick_start: float) -> float:
        sleep_s = self.control_dt - (time.monotonic() - tick_start)
        if sleep_s > 0.001:
            self.mav.poll_telemetry(duration=sleep_s)
        return time.monotonic()

    def _log(
        self,
        phase: str,
        tgt_x: Optional[float] = None,
        tgt_y: Optional[float] = None,
        tgt_z: Optional[float] = None,
        tgt_yaw: Optional[float] = None,
    ) -> None:
        t = self.mav.telemetry
        rel_alt = (self.home_z_ned - t.pos_z) if self.home_valid else (-t.pos_z if t.has_local_pos else None)
        self.logger.log_row(t, phase, rel_alt, tgt_x, tgt_y, tgt_z, tgt_yaw)

    # ---------- 核心安全保护（飞手接管 / 断流 / 软围栏 / 超时） ----------
    def _check_flight_safety(self, phase: str, start_mono: float, timeout_s: float, now: float) -> None:
        t = self.mav.telemetry
        if not self._state_fresh(now):
            raise FlightAbortError("飞控心跳断流超过 2.0s，任务中止")
        if not self.mav.is_offboard_mode():
            raise FlightAbortError(f"飞控已退出 OFFBOARD (mode=0x{t.custom_mode:X})，飞手已接管")
        if not t.armed:
            raise FlightAbortError("飞行中检测到飞控意外上锁，任务中止")

        if not self._odom_fresh(now):
            self._trigger_safe_land("飞行中定位流中断 (>0.5s)")
        if self.home_valid:
            rel_alt = self.home_z_ned - t.pos_z
            dist_home = math.hypot(t.pos_x - self.home_x, t.pos_y - self.home_y)
            if rel_alt > self.max_alt_m + 0.35:
                self._trigger_safe_land(f"高度 {rel_alt:.2f}m 超过安全上限 {self.max_alt_m:.2f}m")
            if dist_home > self.max_radius_m + 0.35:
                self._trigger_safe_land(f"水平距离 {dist_home:.2f}m 超过安全半径 {self.max_radius_m:.2f}m")
        if timeout_s > 0 and (now - start_mono) > timeout_s:
            self._trigger_safe_land(f"[{phase}] 超过 {timeout_s:.0f}s 未到位")

    def _trigger_safe_land(self, reason: str) -> None:
        print(f"[安全降落] {reason} -> 立即切换 AUTO.LAND")
        if not self._in_safe_land:
            self._in_safe_land = True
            try:
                self.land()
            finally:
                self._in_safe_land = False
        raise FlightSafeLanded(reason)

    def _emergency_land_on_interrupt(self) -> None:
        print("\n[中断] 收到退出信号，检查飞控状态...")
        if self.mav.master is None:
            return
        try:
            self.mav.poll_telemetry(0.05)
        except Exception:
            pass
        if not self.mav.telemetry.armed:
            print("[中断] 飞控已上锁，安全退出。")
            return
        if not self.mav.is_offboard_mode():
            print("[中断] 飞手已接管，不发送降落指令，直接退出。")
            return
        print("[中断] 请求切入 AUTO.LAND 原地降落...")
        self.mav.set_auto_land_mode(wait_ack=False)
        time.sleep(0.2)

    # ---------- 动作 1：待命预热 + 等待切入 OFFBOARD + 自动解锁 ----------
    def wait_offboard_and_arm(self) -> None:
        """地面预发零速帧，等待手动切入 OFFBOARD 且定位有效后自动解锁并锁存起飞坐标系。"""
        print("[待命] 正在预热零速指令，请等待定位稳定后手动切入 OFFBOARD ...")
        last_print = 0.0
        last_arm_req = 0.0
        arming = False

        while True:
            tick_start = time.monotonic()
            self.mav.poll_telemetry(duration=0.005)
            now = time.monotonic()
            t = self.mav.telemetry

            if not self._state_fresh(now):
                self._tick_poll(tick_start)
                continue

            fresh = self._odom_fresh(now)
            self.ctrl.hold_zero_vel()

            if not arming:
                if t.armed:
                    raise FlightAbortError("待命阶段检测到飞机已解锁，为安全起见中止任务")
                if self.mav.is_offboard_mode() and fresh:
                    assert t.yaw_rad is not None
                    self.takeoff_yaw_rad = t.yaw_rad
                    self.ctrl.set_frame_yaw(self.takeoff_yaw_rad)
                    arming = True
                    last_arm_req = 0.0
                    print(f"[解锁] 已进入 OFFBOARD（初始航向 {math.degrees(self.takeoff_yaw_rad):+.1f}°），请求解锁...")
                elif now - last_print >= 2.0:
                    status = "等待定位流" if self.mav.is_offboard_mode() else f"请切入 OFFBOARD (mode=0x{t.custom_mode:X})"
                    print(f"[待命] {status} | NED=({t.pos_x:+.2f}, {t.pos_y:+.2f}, {t.pos_z:+.2f})")
                    last_print = now
            else:
                if (not fresh) or (not self.mav.is_offboard_mode()):
                    arming = False
                    print("[待命] 已退出 OFFBOARD 或定位失效，回到地面待命...")
                elif t.armed:
                    print("[解锁] 飞控已确认解锁 ✓")
                    self._log("ARMING")
                    return
                elif now - last_arm_req >= 5.0:
                    self.mav.arm_disarm(arm=True, force=False, wait_ack=False)
                    last_arm_req = now

            self._log("ARMING" if arming else "WAIT")
            self._tick_poll(tick_start)

    # ---------- 动作 2：锁 XY 平滑垂直起飞 ----------
    def takeoff(self, alt: float = 1.0, climb_speed: Optional[float] = None, timeout: Optional[float] = None) -> None:
        """原地锁 XY 平滑爬升至相对地面 alt 米，到位后锁定全局相对参考系原点。"""
        abs_alt = abs(alt)
        climb_spd = self.climb_speed_mps if climb_speed is None else max(0.10, climb_speed)
        timeout_s = self.takeoff_timeout_s if timeout is None else timeout
        clear_alt = min(abs_alt, 0.40)

        t = self.mav.telemetry
        self.home_x, self.home_y, self.home_z_ned = t.pos_x, t.pos_y, t.pos_z
        self.home_valid = True
        self._origin_x = self.home_x
        self._origin_y = self.home_y
        self._origin_z_ned = self.home_z_ned - abs_alt
        self._hold_x, self._hold_y, self._hold_z_ned = self._origin_x, self._origin_y, self._origin_z_ned

        print(f"[起飞] 锁定 Home NED=({self.home_x:+.2f}, {self.home_y:+.2f}, {self.home_z_ned:+.2f}) -> 爬升 +{abs_alt:.2f}m")
        self.mav.send_nav_takeoff(abs_alt, wait_ack=False)

        start_mono = time.monotonic()
        last_time = start_mono
        last_print = start_mono
        cmd_alt = clear_alt
        liftoff = False
        settled_since: Optional[float] = None

        while True:
            tick_start = time.monotonic()
            self.mav.poll_telemetry(duration=0.005)
            now = time.monotonic()
            self._check_flight_safety("TAKEOFF", start_mono, timeout_s, now)

            t = self.mav.telemetry
            dt = max(0.0, min(0.1, now - last_time))
            last_time = now

            rel_alt = self.home_z_ned - t.pos_z
            dist_xy = math.hypot(t.pos_x - self.home_x, t.pos_y - self.home_y)
            speed_3d = math.sqrt(t.vx_mps ** 2 + t.vy_mps ** 2 + t.vz_mps ** 2)

            if (not liftoff) and rel_alt >= 0.12:
                liftoff = True
                cmd_alt = max(clear_alt, min(abs_alt, rel_alt))

            if liftoff and cmd_alt < abs_alt:
                # 水平漂移超过容差时暂缓抬高 Z，先拉回 XY
                if not (rel_alt >= clear_alt - 0.05 and dist_xy > self.pos_tol_m):
                    cmd_alt = min(abs_alt, cmd_alt + climb_spd * dt)

            cmd_z = self.home_z_ned - cmd_alt
            self.ctrl.send_pos_lock_yaw(self.home_x, self.home_y, cmd_z)
            self._log("TAKEOFF", self.home_x, self.home_y, cmd_z)

            if self.verbose and (now - last_print >= 1.0):
                print(f"  [起飞] 高度={rel_alt:.2f}/{abs_alt:.2f}m | 水平偏移={dist_xy:.2f}m | 速度={speed_3d:.2f}m/s")
                last_print = now

            err_alt = abs(abs_alt - rel_alt)
            in_pos = (
                cmd_alt >= abs_alt - 1e-3
                and err_alt <= self.alt_tol_m
                and dist_xy <= self.pos_tol_m
                and speed_3d <= max(0.25, self.arrive_vel_mps)
            )
            out_pos = (
                err_alt > self.alt_tol_m + 0.12
                or dist_xy > self.pos_tol_m + 0.12
                or speed_3d > max(0.45, 2.0 * self.arrive_vel_mps)
            )
            if settled_since is not None:
                if out_pos:
                    settled_since = None
                elif now - settled_since >= self.settle_s:
                    print(f"[起飞] 到位 ✓（高度 {rel_alt:.2f}m，水平偏移 {dist_xy:.2f}m）")
                    return
            elif in_pos:
                settled_since = now

            self._tick_poll(tick_start)

    # ---------- 动作 3：平滑位置航点（内部共用实现） ----------
    def _fly_to_ned(
        self,
        tgt_x: float,
        tgt_y: float,
        tgt_z_ned: float,
        label: str,
        speed: Optional[float],
        timeout: Optional[float],
    ) -> None:
        spd = self.speed_mps if speed is None else max(0.05, speed)
        timeout_s = self.waypoint_timeout_s if timeout is None else timeout
        t = self.mav.telemetry
        start_mono = time.monotonic()
        last_print = start_mono
        traj = _SmoothLineTrajectory(
            speed_mps=spd,
            accel_mps2=self.traj_accel_mps2,
            decel_mps2=self.traj_decel_mps2,
            leash_m=self.traj_leash_m,
        )
        traj.start(t.pos_x, t.pos_y, t.pos_z, tgt_x, tgt_y, tgt_z_ned, start_mono)
        settled_since: Optional[float] = None

        print(f"[航点] {label} -> NED=({tgt_x:+.2f}, {tgt_y:+.2f}, {tgt_z_ned:+.2f})，限速 {spd:.2f}m/s")

        while True:
            tick_start = time.monotonic()
            self.mav.poll_telemetry(duration=0.005)
            now = time.monotonic()
            self._check_flight_safety("WAYPOINT", start_mono, timeout_s, now)

            t = self.mav.telemetry
            ref_x, ref_y, ref_z, ref_done = traj.step(t.pos_x, t.pos_y, t.pos_z, now)
            self.ctrl.send_pos_lock_yaw(ref_x, ref_y, ref_z)
            self._log("WAYPOINT", ref_x, ref_y, ref_z)

            err_xy = math.hypot(tgt_x - t.pos_x, tgt_y - t.pos_y)
            err_z = abs(tgt_z_ned - t.pos_z)
            speed_3d = math.sqrt(t.vx_mps ** 2 + t.vy_mps ** 2 + t.vz_mps ** 2)

            if self.verbose and (now - last_print >= 1.0):
                print(f"  [航点] 剩余 XY={err_xy:.2f}m Z={err_z:.2f}m | 速度={speed_3d:.2f}m/s")
                last_print = now

            in_pos = ref_done and err_xy <= self.pos_tol_m and err_z <= self.alt_tol_m and speed_3d <= self.arrive_vel_mps
            out_pos = (
                err_xy > self.pos_tol_m + 0.12
                or err_z > self.alt_tol_m + 0.12
                or speed_3d > 2.0 * self.arrive_vel_mps
            )
            if settled_since is not None:
                if out_pos:
                    settled_since = None
                elif now - settled_since >= self.settle_s:
                    self._hold_x, self._hold_y, self._hold_z_ned = tgt_x, tgt_y, tgt_z_ned
                    print(f"[航点] {label} 到位 ✓（误差 XY={err_xy:.2f}m, Z={err_z:.2f}m）")
                    return
            elif in_pos:
                settled_since = now

            self._tick_poll(tick_start)

    def fly_to(
        self,
        forward: float = 0.0,
        left: float = 0.0,
        up: float = 0.0,
        speed: Optional[float] = None,
        timeout: Optional[float] = None,
    ) -> None:
        """飞往相对【起飞原点 + 初始机头朝向】的坐标 (forward, left, up)，多段航线无累积漂移。"""
        c, s = math.cos(self.takeoff_yaw_rad), math.sin(self.takeoff_yaw_rad)
        tgt_x = self._origin_x + forward * c + left * s
        tgt_y = self._origin_y + forward * s - left * c
        tgt_z = self._origin_z_ned - up
        self._fly_to_ned(tgt_x, tgt_y, tgt_z, f"起飞系(前{forward:+.2f}, 左{left:+.2f}, 上{up:+.2f})", speed, timeout)

    def fly_relative(
        self,
        forward: float = 0.0,
        left: float = 0.0,
        up: float = 0.0,
        speed: Optional[float] = None,
        timeout: Optional[float] = None,
    ) -> None:
        """从当前悬停点出发，沿【当前机头朝向】相对飞行 (forward, left, up)。"""
        yaw = self.mav.telemetry.yaw_rad
        yaw = self.takeoff_yaw_rad if yaw is None else yaw
        c, s = math.cos(yaw), math.sin(yaw)
        tgt_x = self._hold_x + forward * c + left * s
        tgt_y = self._hold_y + forward * s - left * c
        tgt_z = self._hold_z_ned - up
        self._fly_to_ned(tgt_x, tgt_y, tgt_z, f"机体相对(前{forward:+.2f}, 左{left:+.2f}, 上{up:+.2f})", speed, timeout)

    # ---------- 动作 4：原地平滑转向（0x05F8 闭环角速度，免疫绝对偏航零偏） ----------
    def _turn_to_rad(
        self,
        target_yaw_rad: float,
        preferred_sign: float,
        max_yaw_rate: Optional[float],
        timeout: Optional[float],
    ) -> None:
        rate_lim = self.max_yaw_rate_radps if max_yaw_rate is None else max(0.10, abs(max_yaw_rate))
        timeout_s = self.turn_timeout_s if timeout is None else timeout
        target_yaw = wrap_pi(target_yaw_rad)
        cur_yaw = self.mav.telemetry.yaw_rad
        assert cur_yaw is not None
        delta_deg = math.degrees(wrap_pi(target_yaw - cur_yaw))
        dir_text = "右转" if (delta_deg if abs(delta_deg) < 175.0 else preferred_sign) >= 0 else "左转"
        print(f"[转向] 原地{dir_text}：{math.degrees(cur_yaw):+.1f}° -> {math.degrees(target_yaw):+.1f}°")

        start_mono = time.monotonic()
        last_print = start_mono
        deadband_rad = math.radians(min(self.yaw_deadband_deg, self.yaw_tol_deg * 0.5))
        yaw_tol_rad = math.radians(self.yaw_tol_deg)
        min_creep = min(self.yaw_min_creep_radps, rate_lim)
        settled_since: Optional[float] = None

        while True:
            tick_start = time.monotonic()
            self.mav.poll_telemetry(duration=0.005)
            now = time.monotonic()
            self._check_flight_safety("TURN", start_mono, timeout_s, now)

            t = self.mav.telemetry
            assert t.yaw_rad is not None
            yaw_err = wrap_pi(target_yaw - t.yaw_rad)
            if abs(yaw_err) > math.pi * 0.95:
                yaw_err = math.copysign(abs(yaw_err), preferred_sign)

            if abs(yaw_err) <= deadband_rad:
                cmd_rate = 0.0
            else:
                raw_rate = self.yaw_kp * yaw_err
                if abs(raw_rate) < min_creep:
                    raw_rate = math.copysign(min_creep, yaw_err)
                cmd_rate = max(-rate_lim, min(rate_lim, raw_rate))

            self.ctrl.send_pos_yawrate(self._hold_x, self._hold_y, self._hold_z_ned, cmd_rate)
            self._log("TURN", self._hold_x, self._hold_y, self._hold_z_ned, target_yaw)

            dist_xy = math.hypot(t.pos_x - self._hold_x, t.pos_y - self._hold_y)
            err_z = abs(t.pos_z - self._hold_z_ned)
            speed_3d = math.sqrt(t.vx_mps ** 2 + t.vy_mps ** 2 + t.vz_mps ** 2)

            if self.verbose and (now - last_print >= 1.0):
                print(f"  [转向] 当前={math.degrees(t.yaw_rad):+.1f}° 误差={math.degrees(yaw_err):+.1f}° | 偏移={dist_xy:.2f}m")
                last_print = now

            in_pos = (
                abs(yaw_err) <= yaw_tol_rad
                and dist_xy <= self.pos_tol_m + 0.05
                and err_z <= self.alt_tol_m + 0.05
                and speed_3d <= max(0.25, self.arrive_vel_mps)
            )
            out_pos = (
                abs(yaw_err) > yaw_tol_rad + math.radians(4.0)
                or dist_xy > self.pos_tol_m + 0.15
                or err_z > self.alt_tol_m + 0.15
                or speed_3d > max(0.45, 2.0 * self.arrive_vel_mps)
            )
            if settled_since is not None:
                if out_pos:
                    settled_since = None
                elif now - settled_since >= self.settle_s:
                    # 转向完成立刻发一帧 0x0DF8 锁定新航向
                    self.ctrl.send_pos_lock_yaw(self._hold_x, self._hold_y, self._hold_z_ned)
                    print(f"[转向] 到位 ✓（当前航向 {math.degrees(t.yaw_rad):+.1f}°，误差 {math.degrees(yaw_err):+.1f}°）")
                    return
            elif in_pos:
                settled_since = now

            self._tick_poll(tick_start)

    def turn_to(self, yaw_offset_deg: float, max_yaw_rate: Optional[float] = None, timeout: Optional[float] = None) -> None:
        """原地转到相对【起飞初始航向】的角度（正值=右转，如 90/180/270/0，多拐角无累积误差）。"""
        target = wrap_pi(self.takeoff_yaw_rad + math.radians(yaw_offset_deg))
        sign = 1.0 if yaw_offset_deg >= 0.0 else -1.0
        self._turn_to_rad(target, sign, max_yaw_rate, timeout)

    def turn_by(self, delta_deg: float, max_yaw_rate: Optional[float] = None, timeout: Optional[float] = None) -> None:
        """原地相对【当前机头】旋转 delta_deg 度（正值=右转，负值=左转）。"""
        cur = self.mav.telemetry.yaw_rad
        cur = self.takeoff_yaw_rad if cur is None else cur
        target = wrap_pi(cur + math.radians(delta_deg))
        sign = 1.0 if delta_deg >= 0.0 else -1.0
        self._turn_to_rad(target, sign, max_yaw_rate, timeout)

    # ---------- 动作 5：定点悬停 ----------
    def hover(self, duration_s: float) -> None:
        """在当前锁定点原地悬停指定秒数（0x0DF8 锁航向）。"""
        print(f"[悬停] 原地悬停 {duration_s:.1f}s ...")
        start_mono = time.monotonic()
        while True:
            tick_start = time.monotonic()
            self.mav.poll_telemetry(duration=0.005)
            now = time.monotonic()
            self._check_flight_safety("HOVER", start_mono, duration_s + 2.0, now)
            self.ctrl.send_pos_lock_yaw(self._hold_x, self._hold_y, self._hold_z_ned)
            self._log("HOVER", self._hold_x, self._hold_y, self._hold_z_ned)
            if now - start_mono >= duration_s:
                return
            self._tick_poll(tick_start)

    # ---------- 动作 6：切换 AUTO.LAND 并等待触地上锁 ----------
    def land(self) -> None:
        """保持悬停点并请求 AUTO.LAND，直到飞控触地自动上锁（兼容 ACFly 触地瞬间切回 0x60000 特性）。"""
        print("[降落] 请求切入 AUTO.LAND，等待触地自动上锁...")
        start_mono = time.monotonic()
        last_req = 0.0
        land_confirmed = False

        t0 = self.mav.telemetry
        land_x = t0.pos_x if t0.has_local_pos else self._hold_x
        land_y = t0.pos_y if t0.has_local_pos else self._hold_y
        land_z = t0.pos_z if t0.has_local_pos else self._hold_z_ned

        while True:
            tick_start = time.monotonic()
            self.mav.poll_telemetry(duration=0.005)
            now = time.monotonic()
            t = self.mav.telemetry

            if not self._state_fresh(now):
                raise FlightAbortError("降落期间飞控心跳断流")

            if self.mav.is_auto_land_mode():
                land_confirmed = True
                if not t.armed:
                    print("[完成] 已触地并自动上锁 ✓")
                    self._log("DONE")
                    return
            elif land_confirmed:
                # ACFly 触地上锁同一帧会把 custom_mode 切回 0x60000 且 armed=False
                if not t.armed:
                    print("[完成] 已触地并自动上锁 ✓")
                    self._log("DONE")
                    return
                if self.mav.is_pilot_takeover_mode(since_mono=start_mono):
                    raise FlightAbortError("降落期间飞手切回人工模式接管")
                if now - last_req >= 2.0:
                    self.mav.set_auto_land_mode(wait_ack=False)
                    last_req = now
            else:
                if not t.armed:
                    print("[完成] 飞控已上锁 ✓")
                    self._log("DONE")
                    return
                if not self.mav.is_offboard_mode():
                    raise FlightAbortError("降落请求前飞控已退出 OFFBOARD（飞手已接管）")
                if self._odom_fresh(now):
                    self.ctrl.send_pos_lock_yaw(land_x, land_y, land_z)
                if now - last_req >= 2.0:
                    self.mav.set_auto_land_mode(wait_ack=False)
                    last_req = now

            self._log("LAND", land_x, land_y, land_z)
            self._tick_poll(tick_start)
