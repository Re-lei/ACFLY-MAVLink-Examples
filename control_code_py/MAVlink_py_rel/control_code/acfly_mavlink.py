from __future__ import annotations

import csv
import importlib
import importlib.util
import math
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
import zipfile
from dataclasses import dataclass, field
from datetime import datetime
from typing import Dict, Optional, Sequence

# 必须在导入 pymavlink 之前强制开启 MAVLink 2.0 并指定 acfly 方言
os.environ["MAVLINK20"] = "1"
os.environ["MAVLINK_DIALECT"] = "acfly"

_MODULE_DIR = os.path.dirname(os.path.abspath(__file__))
_ACFLY_MAVLINK_REPO_URL = os.environ.get(
    "ACFLY_MAVLINK_REPO_URL",
    "https://github.com/acfly-tech/mavlink-gbp-release.git",
)
_ACFLY_MAVLINK_BRANCH = os.environ.get(
    "ACFLY_MAVLINK_BRANCH",
    "acfly/release/humble/mavlink",
)
_LOCAL_MAVLINK_DIR = os.path.join(_MODULE_DIR, "mavlink-gbp-release")
_LOCAL_ACFLY_XML = os.path.join(_LOCAL_MAVLINK_DIR, "message_definitions", "v1.0", "acfly.xml")

_DEFAULT_ACFLY_XML_CANDIDATES = (
    os.environ.get("ACFLY_MAVLINK_XML", ""),
    _LOCAL_ACFLY_XML,
    os.path.expanduser(
        "~/Acfly_autocontrol/src/acfly_mavros_src/mavlink/message_definitions/v1.0/acfly.xml"
    ),
    os.path.abspath(
        os.path.join(
            _MODULE_DIR,
            "..",
            "acfly_sim",
            "env",
            "mavlink-gbp-release",
            "message_definitions",
            "v1.0",
            "acfly.xml",
        )
    ),
    os.path.abspath(
        os.path.join(
            _MODULE_DIR,
            "..",
            "..",
            "acfly_sim",
            "env",
            "mavlink-gbp-release",
            "message_definitions",
            "v1.0",
            "acfly.xml",
        )
    ),
    "/home/re_lei/data/acfly_sim/env/mavlink-gbp-release/message_definitions/v1.0/acfly.xml",
)


def _find_acfly_xml() -> Optional[str]:
    for path in _DEFAULT_ACFLY_XML_CANDIDATES:
        if path and os.path.isfile(path):
            return path
    return None


def _download_acfly_mavlink_source(target_dir: str = _LOCAL_MAVLINK_DIR) -> str:
    """本地未找到 ACFly MAVLink 源码时，自动下载到当前目录的 mavlink-gbp-release/ 下。"""
    xml_path = os.path.join(target_dir, "message_definitions", "v1.0", "acfly.xml")
    if os.path.isfile(xml_path):
        return xml_path

    parent_dir = os.path.dirname(os.path.abspath(target_dir))
    os.makedirs(parent_dir, exist_ok=True)
    tmp_dir = tempfile.mkdtemp(prefix=".mavlink_dl_", dir=parent_dir)
    cloned_dir = os.path.join(tmp_dir, "repo")
    last_err: Optional[Exception] = None

    try:
        # 方式 1：优先使用 git 浅克隆指定分支（速度最快）
        git_bin = shutil.which("git")
        if git_bin:
            print(
                f"[协议] 本地未找到 ACFly MAVLink 源码，正在通过 git 下载到 {target_dir} "
                f"(分支: {_ACFLY_MAVLINK_BRANCH}) ..."
            )
            try:
                subprocess.check_call(
                    [
                        git_bin,
                        "clone",
                        "--depth",
                        "1",
                        "--branch",
                        _ACFLY_MAVLINK_BRANCH,
                        "--single-branch",
                        _ACFLY_MAVLINK_REPO_URL,
                        cloned_dir,
                    ]
                )
            except Exception as exc:
                last_err = exc
                shutil.rmtree(cloned_dir, ignore_errors=True)

        # 方式 2：若无 git 或 git 失败，回退为标准库直接下载 GitHub ZIP 压缩包
        if not os.path.isfile(os.path.join(cloned_dir, "message_definitions", "v1.0", "acfly.xml")):
            base_url = _ACFLY_MAVLINK_REPO_URL[:-4] if _ACFLY_MAVLINK_REPO_URL.endswith(".git") else _ACFLY_MAVLINK_REPO_URL
            zip_url = f"{base_url}/archive/refs/heads/{_ACFLY_MAVLINK_BRANCH}.zip"
            zip_file = os.path.join(tmp_dir, "mavlink.zip")
            print(f"[协议] 正在下载压缩包 {zip_url} ...")
            try:
                urllib.request.urlretrieve(zip_url, zip_file)
                extract_dir = os.path.join(tmp_dir, "extract")
                with zipfile.ZipFile(zip_file, "r") as zf:
                    zf.extractall(extract_dir)
                entries = [
                    os.path.join(extract_dir, name)
                    for name in os.listdir(extract_dir)
                    if os.path.isdir(os.path.join(extract_dir, name))
                ]
                if not entries:
                    raise RuntimeError("解压后的压缩包为空")
                shutil.move(entries[0], cloned_dir)
            except Exception as exc:
                last_err = exc

        downloaded_xml = os.path.join(cloned_dir, "message_definitions", "v1.0", "acfly.xml")
        if not os.path.isfile(downloaded_xml):
            raise RuntimeError(
                f"自动下载 ACFly MAVLink 源码失败（目标目录: {target_dir}）。\n"
                f"  仓库: {_ACFLY_MAVLINK_REPO_URL} (分支: {_ACFLY_MAVLINK_BRANCH})\n"
                f"  原因: {last_err}\n"
                "  可检查网络连接，或通过环境变量 ACFLY_MAVLINK_REPO_URL 指定镜像源 / ACFLY_MAVLINK_XML 指定本地 acfly.xml。"
            )

        if os.path.exists(target_dir):
            shutil.rmtree(target_dir)
        shutil.move(cloned_dir, target_dir)
        print(f"[协议] ACFly MAVLink 源码已下载完成 -> {target_dir}")
        return xml_path
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def ensure_acfly_dialect(auto_download: bool = True):
    """确保当前 Python 环境已加载基于 acfly.xml 编译的 MAVLink 2.0 acfly 方言。"""
    try:
        import pymavlink  # noqa: F401
    except ImportError as exc:
        raise SystemExit(
            "[错误] 当前 Python 环境未安装 pymavlink！\n"
            "  - 如在本机仿真环境运行，请使用: /home/re_lei/data/acfly_sim/env/python/bin/python\n"
            "  - 如在机载开发板运行，请先执行: pip3 install pymavlink pyserial"
        ) from exc

    try:
        return importlib.import_module("pymavlink.dialects.v20.acfly")
    except ImportError:
        pass

    xml_path = _find_acfly_xml()
    if xml_path is None and auto_download:
        try:
            xml_path = _download_acfly_mavlink_source(_LOCAL_MAVLINK_DIR)
        except Exception as exc:
            raise SystemExit(f"[错误] {exc}") from exc

    if xml_path is None:
        raise SystemExit(
            "[错误] 当前 pymavlink 缺少 acfly 方言，且未找到 acfly.xml！\n"
            "请通过环境变量 ACFLY_MAVLINK_XML 指定 acfly.xml 路径，或联网运行以自动下载源码。"
        )

    import pymavlink.dialects.v20 as v20_pkg

    v20_dir = os.path.dirname(v20_pkg.__file__)
    if os.access(v20_dir, os.W_OK):
        out_py = os.path.join(v20_dir, "acfly.py")
        local_fallback = False
    else:
        gen_dir = os.path.join(_MODULE_DIR, "_generated_dialects")
        os.makedirs(gen_dir, exist_ok=True)
        out_py = os.path.join(gen_dir, "acfly.py")
        local_fallback = True

    repo_root = os.path.abspath(os.path.join(os.path.dirname(xml_path), "..", ".."))
    env = os.environ.copy()
    if os.path.isdir(os.path.join(repo_root, "pymavlink")):
        env["PYTHONPATH"] = repo_root + os.pathsep + env.get("PYTHONPATH", "")

    if not os.path.isfile(out_py):
        print(f"[协议] 正在从 {xml_path} 编译 MAVLink 2.0 acfly 方言 -> {out_py} ...")
        subprocess.check_call(
            [
                sys.executable,
                "-m",
                "pymavlink.tools.mavgen",
                "--lang=Python3",
                "--wire-protocol=2.0",
                f"--output={out_py}",
                xml_path,
            ],
            env=env,
        )

    if not local_fallback:
        return importlib.import_module("pymavlink.dialects.v20.acfly")

    spec = importlib.util.spec_from_file_location("pymavlink.dialects.v20.acfly", out_py)
    if spec is None or spec.loader is None:
        raise SystemExit(f"[错误] 无法加载已生成的 acfly 方言模块: {out_py}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["pymavlink.dialects.v20.acfly"] = mod
    spec.loader.exec_module(mod)
    setattr(v20_pkg, "acfly", mod)
    return mod


acfly_mav = ensure_acfly_dialect()
from pymavlink import mavutil  # noqa: E402

mavutil.set_dialect("acfly")


# ==================== ACFly 模式与掩码常量 ====================
# ACFly / PX4 兼容主模式（HEARTBEAT.custom_mode 第 16~23 位）
ACFLY_MAIN_MODE_MANUAL = 1
ACFLY_MAIN_MODE_ALTCTL = 2
ACFLY_MAIN_MODE_POSCTL = 3
ACFLY_MAIN_MODE_AUTO = 4
ACFLY_MAIN_MODE_ACRO = 5
ACFLY_MAIN_MODE_OFFBOARD = 6
ACFLY_MAIN_MODE_STABILIZED = 7

# ACFly / PX4 兼容 AUTO 子模式（HEARTBEAT.custom_mode 第 24~31 位）
ACFLY_SUB_MODE_AUTO_READY = 1
ACFLY_SUB_MODE_AUTO_TAKEOFF = 2
ACFLY_SUB_MODE_AUTO_LOITER = 3
ACFLY_SUB_MODE_AUTO_MISSION = 4
ACFLY_SUB_MODE_AUTO_RTL = 5
ACFLY_SUB_MODE_AUTO_LAND = 6

# 基于 acfly 方言枚举构造 SET_POSITION_TARGET_LOCAL_NED type_mask
TYPE_MASK_POS_ONLY = (
    acfly_mav.POSITION_TARGET_TYPEMASK_VX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)  # 0x0DF8: 仅控制 x, y, z（由 ACFly 飞控原生锁航向）

TYPE_MASK_POS_YAW = (
    acfly_mav.POSITION_TARGET_TYPEMASK_VX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)  # 0x09F8: 控制 x, y, z + yaw

TYPE_MASK_POS_YAWRATE = (
    acfly_mav.POSITION_TARGET_TYPEMASK_VX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE
)  # 0x05F8: 控制 x, y, z + yaw_rate（原地锁点平滑转向，免疫绝对偏航零偏）

TYPE_MASK_VEL_YAWRATE = (
    acfly_mav.POSITION_TARGET_TYPEMASK_X_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_Y_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_Z_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE
)  # 0x05C7: 控制 vx, vy, vz + yaw_rate（适配 ACFly 机体/局部速度闭环）

TYPE_MASK_VEL_ONLY = (
    acfly_mav.POSITION_TARGET_TYPEMASK_X_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_Y_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_Z_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)  # 0x0DC7: 仅控制 vx, vy, vz（飞控原生锁航向，对应 fly_velxyz_slam）

TYPE_MASK_POSVEL_ONLY = (
    acfly_mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)  # 0x0DC0: 控制 x, y, z + vx, vy, vz（飞控原生锁航向，对应 fly_posvel_slam）

TYPE_MASK_POSVEL_YAW = (
    acfly_mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)  # 0x09C0: 控制 x, y, z + vx, vy, vz + yaw（忽略 yaw_rate）

TYPE_MASK_VELXY_POSZ_ONLY = (
    acfly_mav.POSITION_TARGET_TYPEMASK_X_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_Y_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)  # 0x0DC3: 控制 vx, vy + z(含 vz 前馈)（飞控原生锁航向，对应 fly_velxy_posez_slam）

TYPE_MASK_VELXY_POSZ_YAW = (
    acfly_mav.POSITION_TARGET_TYPEMASK_X_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_Y_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | acfly_mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)  # 0x09C3: 控制 vx, vy + z(含 vz 前馈) + yaw（忽略 yaw_rate）

MAV_RESULT_TEXT = {
    acfly_mav.MAV_RESULT_ACCEPTED: "ACCEPTED (已接受)",
    acfly_mav.MAV_RESULT_TEMPORARILY_REJECTED: "TEMPORARILY_REJECTED (暂时拒绝)",
    acfly_mav.MAV_RESULT_DENIED: "DENIED (拒绝)",
    acfly_mav.MAV_RESULT_UNSUPPORTED: "UNSUPPORTED (不支持)",
    acfly_mav.MAV_RESULT_FAILED: "FAILED (执行失败)",
    acfly_mav.MAV_RESULT_IN_PROGRESS: "IN_PROGRESS (执行中)",
    acfly_mav.MAV_RESULT_CANCELLED: "CANCELLED (已取消)",
    acfly_mav.MAV_RESULT_COMMAND_LONG_ONLY: "COMMAND_LONG_ONLY (仅支持 COMMAND_LONG)",
    acfly_mav.MAV_RESULT_COMMAND_INT_ONLY: "COMMAND_INT_ONLY (仅支持 COMMAND_INT)",
    acfly_mav.MAV_RESULT_COMMAND_UNSUPPORTED_MAV_FRAME: "UNSUPPORTED_MAV_FRAME (坐标系不支持)",
    acfly_mav.MAV_RESULT_NOT_IN_CONTROL: "NOT_IN_CONTROL (当前无控制权)",
}

DEFAULT_WATCH_TYPES = (
    "HEARTBEAT",
    "LOCAL_POSITION_NED",
    "ATTITUDE",
    "SYS_STATUS",
    "STATUSTEXT",
    "EXTENDED_SYS_STATE",
    "SYS_STATUS_ACFLY",
    "BATTERY_STATUS_ACFLY",
    "ACFLYPOSSENSOR_INFO",
    "ACFLY_MISSION_STATUS",
)


def extract_main_mode(custom_mode: int) -> int:
    return (int(custom_mode) >> 16) & 0xFF


def extract_sub_mode(custom_mode: int) -> int:
    return (int(custom_mode) >> 24) & 0xFF


def wrap_pi(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def enum_name(enum_group: str, value: int) -> str:
    entry = acfly_mav.enums.get(enum_group, {}).get(int(value))
    return entry.name if entry is not None else str(value)


def _is_network_endpoint(connect_str: str) -> bool:
    lower = connect_str.lower()
    return lower.startswith(("tcp:", "tcpin:", "udp:", "udpin:", "udpout:", "udpbcast:"))


@dataclass
class PosSensorSnapshot:
    ind: int
    sensor_name: str
    sensor_type: int
    data_frame: int
    data_type: int
    pos_e: float
    pos_n: float
    pos_u: float
    vel_e: float
    vel_n: float
    vel_u: float
    trust_xy: float
    trust_z: float
    delay: float
    last_mono: float


@dataclass
class AcflyTelemetry:
    """线程共享的 ACFly 标准 + 方言扩展遥测状态。"""

    # HEARTBEAT (0)
    armed: bool = False
    base_mode: int = 0
    custom_mode: int = 0
    mavlink_version: int = 3
    last_heartbeat_mono: float = 0.0
    heartbeat_count: int = 0

    # LOCAL_POSITION_NED (32)
    has_local_pos: bool = False
    pos_x: float = 0.0
    pos_y: float = 0.0
    pos_z: float = 0.0  # NED：向下为正
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    vz_mps: float = 0.0  # 向上速度为正（取 -msg.vz）
    last_local_pos_mono: float = 0.0
    local_pos_count: int = 0

    # ATTITUDE (30)
    has_attitude: bool = False
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: Optional[float] = None
    last_attitude_mono: float = 0.0
    attitude_count: int = 0

    # SYS_STATUS (1) / BATTERY_STATUS_ACFLY (602)
    battery_voltage_v: Optional[float] = None
    battery_remaining_pct: Optional[int] = None
    acfly_bat_voltage_v: Optional[float] = None
    acfly_bat_remaining_pct: Optional[int] = None
    acfly_bat_health: Optional[int] = None
    acfly_bat_fault_bitmask: int = 0

    # EXTENDED_SYS_STATE (245)
    landed_state: int = 0
    vtol_state: int = 0

    # SYS_STATUS_ACFLY (200)
    has_sys_status_acfly: bool = False
    acfly_cpu_usage_pct: Optional[float] = None
    acfly_remaining_memory: int = 0
    acfly_adc_voltage_v: Optional[float] = None
    acfly_sys_status_flag: int = 0
    acfly_sys_status_flag2: int = 0
    acfly_pos_cflags: int = 0
    acfly_pos_aflags: int = 0
    acfly_imu_cflags: int = 0
    acfly_imu_aflags: int = 0
    acfly_mode_code: Optional[int] = None
    acfly_mode_code_reason: Optional[int] = None
    last_sys_status_acfly_mono: float = 0.0
    sys_status_acfly_count: int = 0

    # ACFLY_MISSION_STATUS (205)
    mission_seq: int = 0
    mission_flag: int = 0
    mission_distance: float = 0.0

    # ACFLYPOSSENSOR_INFO (206)
    pos_sensors: Dict[int, PosSensorSnapshot] = field(default_factory=dict)

    # STATUSTEXT (253)
    last_statustext: str = ""
    pending_log_statustext: str = ""

    def effective_battery_voltage_v(self) -> Optional[float]:
        if self.battery_voltage_v is not None:
            return self.battery_voltage_v
        if self.acfly_bat_voltage_v is not None:
            return self.acfly_bat_voltage_v
        return self.acfly_adc_voltage_v

    def acfly_mode_summary(self) -> str:
        if not self.has_sys_status_acfly or self.acfly_mode_code is None:
            return ""
        mc = enum_name("MODE_CODE", self.acfly_mode_code)
        if self.acfly_mode_code_reason is not None:
            mr = enum_name("MODE_CODE_REASON", self.acfly_mode_code_reason)
            return f"{mc}({mr})"
        return mc

    def consume_pending_statustext(self) -> str:
        note = self.pending_log_statustext.replace(",", ";").replace("\n", " ").strip()
        self.pending_log_statustext = ""
        return note


class AcflyMavlinkClient:
    """ACFly MAVLink 2.0 方言通信客户端（封装连接、心跳、遥测解码与指令发送）。"""

    def __init__(
        self,
        connect_str: str,
        baud: int = 921600,
        offboard_mode_arg: int = ACFLY_MAIN_MODE_OFFBOARD,
        sysid: int = 255,
        compid: int = 190,
        heartbeat_type: int = acfly_mav.MAV_TYPE_ONBOARD_CONTROLLER,
        request_pos_sensor_info: bool = False,
    ) -> None:
        self.connect_str = connect_str
        self.baud = baud
        self.source_system = sysid
        self.source_component = compid
        self.heartbeat_type = heartbeat_type
        self.request_pos_sensor_info = request_pos_sensor_info

        # OFFBOARD 判定配置（<=255 按 main_mode 匹配；>255 按精确 custom_mode 匹配）
        if offboard_mode_arg <= 255:
            self.offboard_main_mode = offboard_mode_arg
            self.offboard_custom_mode_exact = 0
        else:
            self.offboard_main_mode = ACFLY_MAIN_MODE_OFFBOARD
            self.offboard_custom_mode_exact = offboard_mode_arg

        self.master = None
        self.target_system = 1
        self.target_component = 1
        self.telemetry = AcflyTelemetry()

        self._boot_ref_mono = time.monotonic()
        self._stop_event = threading.Event()
        self._hb_thread: Optional[threading.Thread] = None
        self._tx_lock = threading.Lock()
        self._state_lock = threading.Lock()

    # ---------- 模式与状态查询 ----------
    def is_offboard_mode(self) -> bool:
        cm = self.telemetry.custom_mode
        if self.offboard_custom_mode_exact != 0:
            return cm == self.offboard_custom_mode_exact
        return extract_main_mode(cm) == self.offboard_main_mode

    def is_auto_land_mode(self) -> bool:
        """判断是否处于 AUTO.LAND 模式（同时兼容 custom_mode 与 SYS_STATUS_ACFLY.mode_code）。"""
        t = self.telemetry
        if (
            extract_main_mode(t.custom_mode) == ACFLY_MAIN_MODE_AUTO
            and extract_sub_mode(t.custom_mode) == ACFLY_SUB_MODE_AUTO_LAND
        ):
            return True
        if t.has_sys_status_acfly and t.acfly_mode_code in (
            acfly_mav.MODE_CODE_AUTO_LAND,
            acfly_mav.MODE_CODE_FORCE_LAND,
        ):
            return True
        return False

    def is_pilot_takeover_mode(self, since_mono: float = 0.0) -> bool:
        """判断是否已切回人工控制（兼容标准 custom_mode 与 ACFly SYS_STATUS_ACFLY.mode_code_reason）。"""
        t = self.telemetry
        mm = extract_main_mode(t.custom_mode)
        if mm in (ACFLY_MAIN_MODE_MANUAL, ACFLY_MAIN_MODE_ALTCTL, ACFLY_MAIN_MODE_POSCTL):
            return True
        if (
            t.has_sys_status_acfly
            and t.last_sys_status_acfly_mono >= since_mono
            and t.acfly_mode_code == acfly_mav.MODE_CODE_MANUAL_FLIGHT
            and t.acfly_mode_code_reason == acfly_mav.MODE_CODE_REASON_RC_TAKEOVER
        ):
            return True
        return False

    def _time_boot_ms(self) -> int:
        return int(max(0.0, time.monotonic() - self._boot_ref_mono) * 1000.0) & 0xFFFFFFFF

    # ---------- 底层连接与心跳 ----------
    def connect(self, timeout: float = 15.0) -> None:
        is_net = _is_network_endpoint(self.connect_str)
        conn_desc = self.connect_str if is_net else f"{self.connect_str} (baud={self.baud})"
        print(f"[协议] 已加载 MAVLink 2.0 acfly 方言: {acfly_mav.__file__}")
        print(f"[连接] 正在连接 ACFly 飞控: {conn_desc} ...")

        kwargs = {
            "source_system": self.source_system,
            "source_component": self.source_component,
            "dialect": "acfly",
            "autoreconnect": True,
        }
        if not is_net:
            kwargs["baud"] = self.baud
        self.master = mavutil.mavlink_connection(self.connect_str, **kwargs)

        self._stop_event.clear()
        self._hb_thread = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self._hb_thread.start()

        print(f"[连接] 等待飞控 HEARTBEAT 心跳包（超时 {timeout:.0f}s）...")
        deadline = time.monotonic() + timeout
        hb_msg = None
        while time.monotonic() < deadline:
            remaining = max(0.05, deadline - time.monotonic())
            msg = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=min(0.2, remaining))
            if msg is None:
                continue
            if (
                msg.get_srcSystem() == self.source_system
                and msg.get_srcComponent() == self.source_component
            ):
                continue
            if getattr(msg, "autopilot", acfly_mav.MAV_AUTOPILOT_INVALID) == acfly_mav.MAV_AUTOPILOT_INVALID:
                continue
            hb_msg = msg
            break

        if hb_msg is None:
            raise TimeoutError(
                f"在 {timeout:.0f} 秒内未收到飞控心跳包！\n"
                f"请检查：\n"
                f"  1) 串口/地址 {self.connect_str} 是否连通（串口需确认 TX/RX 交叉且 GND 共地）；\n"
                f"  2) 飞控通信口是否已配置为 MAVLink 2.0（串口波特率 {self.baud}）；\n"
                f"  3) 确认未同时运行其他 MAVLink 节点占用 {self.connect_str}。"
            )

        self.target_system = hb_msg.get_srcSystem() or 1
        self.target_component = hb_msg.get_srcComponent() or 1
        self._update_from_heartbeat(hb_msg)

        # 预读 0.8s 遥测，如缺失 32/30 流则主动请求 20Hz，并按需订阅 ACFly 扩展流
        self.poll_telemetry(0.8)
        self.ensure_telemetry_streams()

        t = self.telemetry
        acfly_state = f", acfly_state={t.acfly_mode_summary()}" if t.acfly_mode_summary() else ""
        print(
            f"[连接] 已连接 ACFly 飞控！SYSID={self.target_system}, COMPID={self.target_component}, "
            f"MAVLink v{t.mavlink_version}, armed={t.armed}, custom_mode=0x{t.custom_mode:X} "
            f"(main={extract_main_mode(t.custom_mode)}, sub={extract_sub_mode(t.custom_mode)}){acfly_state}"
        )

    def close(self) -> None:
        self._stop_event.set()
        if self._hb_thread is not None and self._hb_thread.is_alive():
            self._hb_thread.join(timeout=1.5)
        if self.master is not None:
            try:
                self.master.close()
            except Exception:
                pass
            self.master = None

    def _send_msg(self, msg) -> None:
        assert self.master is not None
        with self._tx_lock:
            self.master.mav.send(msg)

    def _heartbeat_loop(self) -> None:
        while not self._stop_event.is_set():
            if self.master is not None:
                try:
                    hb = acfly_mav.MAVLink_heartbeat_message(
                        type=self.heartbeat_type,
                        autopilot=acfly_mav.MAV_AUTOPILOT_INVALID,
                        base_mode=0,
                        custom_mode=0,
                        system_status=acfly_mav.MAV_STATE_ACTIVE,
                        mavlink_version=3,
                    )
                    self._send_msg(hb)
                except Exception:
                    pass
            self._stop_event.wait(1.0)

    # ---------- 遥测解析 ----------
    def _update_from_heartbeat(self, msg) -> None:
        with self._state_lock:
            t = self.telemetry
            t.base_mode = int(msg.base_mode)
            t.custom_mode = int(msg.custom_mode)
            t.mavlink_version = int(getattr(msg, "mavlink_version", 3))
            t.armed = (t.base_mode & acfly_mav.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            t.last_heartbeat_mono = time.monotonic()
            t.heartbeat_count += 1

    def _handle_msg(self, msg) -> None:
        mtype = msg.get_type()
        now = time.monotonic()
        t = self.telemetry

        if mtype == "HEARTBEAT":
            if msg.get_srcSystem() == self.target_system:
                self._update_from_heartbeat(msg)
        elif mtype == "LOCAL_POSITION_NED":
            vals = (msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz)
            if all(math.isfinite(v) for v in vals):
                with self._state_lock:
                    t.pos_x = float(msg.x)
                    t.pos_y = float(msg.y)
                    t.pos_z = float(msg.z)
                    t.vx_mps = float(msg.vx)
                    t.vy_mps = float(msg.vy)
                    t.vz_mps = -float(msg.vz)
                    t.has_local_pos = True
                    t.last_local_pos_mono = now
                    t.local_pos_count += 1
        elif mtype == "ATTITUDE":
            vals = (msg.roll, msg.pitch, msg.yaw)
            if all(math.isfinite(v) for v in vals):
                with self._state_lock:
                    t.roll_rad = float(msg.roll)
                    t.pitch_rad = float(msg.pitch)
                    t.yaw_rad = float(msg.yaw)
                    t.has_attitude = True
                    t.last_attitude_mono = now
                    t.attitude_count += 1
        elif mtype == "SYS_STATUS":
            vb = getattr(msg, "voltage_battery", 65535)
            rem = getattr(msg, "battery_remaining", -1)
            with self._state_lock:
                if vb not in (0, 65535):
                    t.battery_voltage_v = float(vb) / 1000.0
                if rem >= 0:
                    t.battery_remaining_pct = int(rem)
        elif mtype == "EXTENDED_SYS_STATE":
            with self._state_lock:
                t.landed_state = int(getattr(msg, "landed_state", 0))
                t.vtol_state = int(getattr(msg, "vtol_state", 0))
        elif mtype == "SYS_STATUS_ACFLY":
            adc_v = getattr(msg, "adc_voltage", None)
            v0 = float(adc_v[0]) / 10.0 if (adc_v and len(adc_v) > 0 and adc_v[0] > 0) else None
            with self._state_lock:
                t.has_sys_status_acfly = True
                t.acfly_cpu_usage_pct = float(getattr(msg, "cpu_usage", 0)) / 10.0
                t.acfly_remaining_memory = int(getattr(msg, "remaining_memory", 0))
                if v0 is not None:
                    t.acfly_adc_voltage_v = v0
                t.acfly_sys_status_flag = int(getattr(msg, "sysStatusFlag", 0))
                t.acfly_sys_status_flag2 = int(getattr(msg, "sysStatusFlag2", 0))
                t.acfly_pos_cflags = int(getattr(msg, "pos_cflags", 0))
                t.acfly_pos_aflags = int(getattr(msg, "pos_aflags", 0))
                t.acfly_imu_cflags = int(getattr(msg, "imu_cflags", 0))
                t.acfly_imu_aflags = int(getattr(msg, "imu_aflags", 0))
                t.acfly_mode_code = int(getattr(msg, "mode_code", 0))
                t.acfly_mode_code_reason = int(getattr(msg, "mode_code_reason", 0))
                t.last_sys_status_acfly_mono = now
                t.sys_status_acfly_count += 1
        elif mtype == "BATTERY_STATUS_ACFLY":
            raw_v = int(getattr(msg, "voltage", 0))
            with self._state_lock:
                if raw_v > 0:
                    t.acfly_bat_voltage_v = float(raw_v) / 10.0  # acfly.xml: 100 mV 单位
                t.acfly_bat_remaining_pct = int(getattr(msg, "remaining_percentage", 0))
                t.acfly_bat_health = int(getattr(msg, "health", 0))
                t.acfly_bat_fault_bitmask = int(getattr(msg, "fault_bitmask", 0))
        elif mtype == "ACFLYPOSSENSOR_INFO":
            raw_name = getattr(msg, "sensor_name", "")
            if isinstance(raw_name, bytes):
                sname = raw_name.decode("utf-8", errors="ignore").strip("\x00 ")
            else:
                sname = str(raw_name).strip("\x00 ")
            ind = int(getattr(msg, "ind", 0))
            snap = PosSensorSnapshot(
                ind=ind,
                sensor_name=sname,
                sensor_type=int(getattr(msg, "type", 0)),
                data_frame=int(getattr(msg, "DataFrame", 0)),
                data_type=int(getattr(msg, "DataType", 0)),
                pos_e=float(getattr(msg, "posE", 0.0)),
                pos_n=float(getattr(msg, "posN", 0.0)),
                pos_u=float(getattr(msg, "posU", 0.0)),
                vel_e=float(getattr(msg, "velE", 0.0)),
                vel_n=float(getattr(msg, "velN", 0.0)),
                vel_u=float(getattr(msg, "velU", 0.0)),
                trust_xy=float(getattr(msg, "trustXY", 0.0)),
                trust_z=float(getattr(msg, "trustZ", 0.0)),
                delay=float(getattr(msg, "delay", 0.0)),
                last_mono=now,
            )
            with self._state_lock:
                t.pos_sensors[ind] = snap
        elif mtype == "ACFLY_MISSION_STATUS":
            with self._state_lock:
                t.mission_seq = int(getattr(msg, "seq", 0))
                t.mission_flag = int(getattr(msg, "flag", 0))
                t.mission_distance = float(getattr(msg, "distance", 0.0))
        elif mtype == "STATUSTEXT":
            text = str(getattr(msg, "text", "")).strip("\x00 \t\r\n")
            if text:
                t.last_statustext = text
                t.pending_log_statustext = text
                print(f"  [飞控消息] {text}")

    def poll_telemetry(
        self,
        duration: float = 0.05,
        watch_types: Sequence[str] = DEFAULT_WATCH_TYPES,
    ) -> None:
        if self.master is None:
            return
        deadline = time.monotonic() + duration
        type_list = list(watch_types)
        while time.monotonic() < deadline:
            remaining = max(0.005, deadline - time.monotonic())
            msg = self.master.recv_match(type=type_list, blocking=True, timeout=min(0.05, remaining))
            if msg is None:
                continue
            self._handle_msg(msg)

    # ---------- 数据流请求 ----------
    def request_message_interval(self, msg_id: int, rate_hz: float, label: str = "") -> None:
        interval_us = 1_000_000.0 / rate_hz if rate_hz > 0.0 else -1.0
        self.send_command_long(
            acfly_mav.MAV_CMD_SET_MESSAGE_INTERVAL,
            p1=float(msg_id),
            p2=float(interval_us),
            wait_ack=False,
            label=label or f"SET_MSG_INTERVAL({msg_id})",
        )

    def request_pos_sensor_info_stream(
        self,
        sensor_index: int = 0,
        rate_hz: float = 1.0,
        enable: bool = True,
    ) -> None:
        """发送 ACFly 专属命令 MAV_CMD_REQUEST_ACFLY_POSSENSOR_INFO_STREAM (CMD=14)。"""
        self.send_command_long(
            acfly_mav.MAV_CMD_REQUEST_ACFLY_POSSENSOR_INFO_STREAM,
            p1=float(sensor_index),
            p2=float(rate_hz),
            p3=1.0 if enable else 0.0,
            wait_ack=False,
            label=f"REQUEST_ACFLY_POSSENSOR_INFO(ind={sensor_index})",
        )

    def ensure_telemetry_streams(self) -> None:
        if self.master is None:
            return
        if self.telemetry.local_pos_count == 0:
            print("[遥测] 尚未收到 LOCAL_POSITION_NED (32)，尝试请求 20Hz 数据流...")
            self.request_message_interval(
                acfly_mav.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                20.0,
                label="SET_MSG_INTERVAL(LOCAL_POSITION_NED)",
            )
        if self.telemetry.attitude_count == 0:
            print("[遥测] 尚未收到 ATTITUDE (30)，尝试请求 20Hz 数据流...")
            self.request_message_interval(
                acfly_mav.MAVLINK_MSG_ID_ATTITUDE,
                20.0,
                label="SET_MSG_INTERVAL(ATTITUDE)",
            )
        if self.request_pos_sensor_info:
            self.request_pos_sensor_info_stream(sensor_index=1, rate_hz=2.0, enable=True)

    # ---------- 指令与设定值发送（全部通过 acfly 方言消息类构造） ----------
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
        assert self.master is not None
        tag = label or f"CMD({command})"
        cmd_msg = acfly_mav.MAVLink_command_long_message(
            target_system=self.target_system,
            target_component=self.target_component,
            command=int(command),
            confirmation=0,
            param1=float(p1),
            param2=float(p2),
            param3=float(p3),
            param4=float(p4),
            param5=float(p5),
            param6=float(p6),
            param7=float(p7),
        )
        self._send_msg(cmd_msg)
        if not wait_ack:
            return None

        deadline = time.monotonic() + ack_timeout
        watch_types = ["COMMAND_ACK", *DEFAULT_WATCH_TYPES]
        while time.monotonic() < deadline:
            remaining = max(0.02, deadline - time.monotonic())
            msg = self.master.recv_match(type=watch_types, blocking=True, timeout=min(0.05, remaining))
            if msg is None:
                continue
            if msg.get_type() == "COMMAND_ACK":
                if int(msg.command) == int(command):
                    code = int(msg.result)
                    res_text = MAV_RESULT_TEXT.get(code, f"{enum_name('MAV_RESULT', code)} ({code})")
                    print(f"[指令回执] {tag} -> {res_text}")
                    return code
            else:
                self._handle_msg(msg)

        print(f"[警告] {tag} 等待 COMMAND_ACK 超时（{ack_timeout:.1f}s）")
        return None

    def set_custom_mode(
        self,
        main_mode: int,
        sub_mode: int = 0,
        wait_ack: bool = True,
        ack_timeout: float = 3.0,
        label: str = "",
    ) -> Optional[int]:
        return self.send_command_long(
            acfly_mav.MAV_CMD_DO_SET_MODE,
            p1=float(acfly_mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
            p2=float(main_mode),
            p3=float(sub_mode),
            wait_ack=wait_ack,
            ack_timeout=ack_timeout,
            label=label or f"DO_SET_MODE(m={main_mode},s={sub_mode})",
        )

    def set_offboard_mode(self, wait_ack: bool = True) -> Optional[int]:
        return self.set_custom_mode(ACFLY_MAIN_MODE_OFFBOARD, 0, wait_ack=wait_ack, label="SET_MODE(OFFBOARD)")

    def arm_disarm(
        self,
        arm: bool = True,
        force: bool = False,
        wait_ack: bool = True,
        ack_timeout: float = 3.0,
    ) -> Optional[int]:
        magic_force = 21196.0 if force else 0.0
        return self.send_command_long(
            acfly_mav.MAV_CMD_COMPONENT_ARM_DISARM,
            p1=1.0 if arm else 0.0,
            p2=magic_force,
            wait_ack=wait_ack,
            ack_timeout=ack_timeout,
            label="ARM" if arm else "DISARM",
        )

    def send_nav_takeoff(self, altitude_m: float, wait_ack: bool = True, ack_timeout: float = 3.0) -> Optional[int]:
        return self.send_command_long(
            acfly_mav.MAV_CMD_NAV_TAKEOFF,
            p7=float(altitude_m),
            wait_ack=wait_ack,
            ack_timeout=ack_timeout,
            label=f"NAV_TAKEOFF({altitude_m:.2f}m)",
        )

    def send_nav_land(
        self,
        set_auto_land_mode: bool = False,
        wait_ack: bool = True,
        ack_timeout: float = 3.0,
    ) -> Optional[int]:
        if set_auto_land_mode:
            self.set_custom_mode(
                ACFLY_MAIN_MODE_AUTO,
                ACFLY_SUB_MODE_AUTO_LAND,
                wait_ack=False,
                label="SET_MODE(AUTO.LAND)",
            )
        return self.send_command_long(
            acfly_mav.MAV_CMD_NAV_LAND,
            wait_ack=wait_ack,
            ack_timeout=ack_timeout,
            label="NAV_LAND",
        )

    def set_acfly_function(
        self,
        function_id: int,
        setting: float,
        replay_dir: float = 0.0,
        wait_ack: bool = True,
    ) -> Optional[int]:
        """发送 ACFly 专属功能开关命令 MAV_CMD_SET_ACFLY_FUNCTION (CMD=248)。"""
        return self.send_command_long(
            acfly_mav.MAV_CMD_SET_ACFLY_FUNCTION,
            p1=float(function_id),
            p2=float(setting),
            p3=float(replay_dir),
            wait_ack=wait_ack,
            label=f"SET_ACFLY_FUNCTION({enum_name('ACFLY_FUNCTION', function_id)}={setting})",
        )

    def send_local_position_ned(self, x: float, y: float, z: float) -> None:
        msg = acfly_mav.MAVLink_set_position_target_local_ned_message(
            time_boot_ms=self._time_boot_ms(),
            target_system=self.target_system,
            target_component=self.target_component,
            coordinate_frame=acfly_mav.MAV_FRAME_LOCAL_NED,
            type_mask=TYPE_MASK_POS_ONLY,
            x=float(x),
            y=float(y),
            z=float(z),
            vx=0.0,
            vy=0.0,
            vz=0.0,
            afx=0.0,
            afy=0.0,
            afz=0.0,
            yaw=0.0,
            yaw_rate=0.0,
        )
        self._send_msg(msg)

    def send_local_position_ned_yaw(self, x: float, y: float, z: float, yaw_rad_target: float) -> None:
        msg = acfly_mav.MAVLink_set_position_target_local_ned_message(
            time_boot_ms=self._time_boot_ms(),
            target_system=self.target_system,
            target_component=self.target_component,
            coordinate_frame=acfly_mav.MAV_FRAME_LOCAL_NED,
            type_mask=TYPE_MASK_POS_YAW,
            x=float(x),
            y=float(y),
            z=float(z),
            vx=0.0,
            vy=0.0,
            vz=0.0,
            afx=0.0,
            afy=0.0,
            afz=0.0,
            yaw=float(wrap_pi(yaw_rad_target)),
            yaw_rate=0.0,
        )
        self._send_msg(msg)

    def send_local_position_ned_yawrate(self, x: float, y: float, z: float, yaw_rate_radps: float) -> None:
        """发送局部 NED 位置 + 偏航角速度设定值 (0x05F8：锁点原地平滑转向，正值=右转/顺时针)。"""
        msg = acfly_mav.MAVLink_set_position_target_local_ned_message(
            time_boot_ms=self._time_boot_ms(),
            target_system=self.target_system,
            target_component=self.target_component,
            coordinate_frame=acfly_mav.MAV_FRAME_LOCAL_NED,
            type_mask=TYPE_MASK_POS_YAWRATE,
            x=float(x),
            y=float(y),
            z=float(z),
            vx=0.0,
            vy=0.0,
            vz=0.0,
            afx=0.0,
            afy=0.0,
            afz=0.0,
            yaw=0.0,
            yaw_rate=float(yaw_rate_radps),
        )
        self._send_msg(msg)

    def send_body_velocity_frd(
        self,
        vx_fwd: float,
        vy_right: float,
        vz_down: float,
        yaw_rate: float = 0.0,
    ) -> None:
        """发送 ACFly 机体坐标系 (MAV_FRAME_BODY_NED / FRD) 速度设定值（0 速触发飞控原地锁死）。"""
        msg = acfly_mav.MAVLink_set_position_target_local_ned_message(
            time_boot_ms=self._time_boot_ms(),
            target_system=self.target_system,
            target_component=self.target_component,
            coordinate_frame=acfly_mav.MAV_FRAME_BODY_NED,
            type_mask=TYPE_MASK_VEL_YAWRATE,
            x=0.0,
            y=0.0,
            z=0.0,
            vx=float(vx_fwd),
            vy=float(vy_right),
            vz=float(vz_down),
            afx=0.0,
            afy=0.0,
            afz=0.0,
            yaw=0.0,
            yaw_rate=float(yaw_rate),
        )
        self._send_msg(msg)

    def send_local_velocity_ned(
        self,
        vx_n: float,
        vy_e: float,
        vz_d: float,
        yaw_rate: float = 0.0,
    ) -> None:
        """发送局部 NED 速度设定值（带 yaw_rate）。"""
        msg = acfly_mav.MAVLink_set_position_target_local_ned_message(
            time_boot_ms=self._time_boot_ms(),
            target_system=self.target_system,
            target_component=self.target_component,
            coordinate_frame=acfly_mav.MAV_FRAME_LOCAL_NED,
            type_mask=TYPE_MASK_VEL_YAWRATE,
            x=0.0,
            y=0.0,
            z=0.0,
            vx=float(vx_n),
            vy=float(vy_e),
            vz=float(vz_d),
            afx=0.0,
            afy=0.0,
            afz=0.0,
            yaw=0.0,
            yaw_rate=float(yaw_rate),
        )
        self._send_msg(msg)

    def send_local_velocity_ned_lock_yaw(self, vx_n: float, vy_e: float, vz_d: float) -> None:
        """发送局部 NED 三维速度（0x0DC7：IGNORE_YAW | IGNORE_YAW_RATE，飞控原生锁航向）。"""
        msg = acfly_mav.MAVLink_set_position_target_local_ned_message(
            time_boot_ms=self._time_boot_ms(),
            target_system=self.target_system,
            target_component=self.target_component,
            coordinate_frame=acfly_mav.MAV_FRAME_LOCAL_NED,
            type_mask=TYPE_MASK_VEL_ONLY,
            x=0.0,
            y=0.0,
            z=0.0,
            vx=float(vx_n),
            vy=float(vy_e),
            vz=float(vz_d),
            afx=0.0,
            afy=0.0,
            afz=0.0,
            yaw=0.0,
            yaw_rate=0.0,
        )
        self._send_msg(msg)

    def send_local_posvel_ned(
        self,
        x: float,
        y: float,
        z: float,
        vx: float = 0.0,
        vy: float = 0.0,
        vz: float = 0.0,
        yaw_rad_target: Optional[float] = None,
    ) -> None:
        """发送局部 NED 位置+速度设定值；yaw_rad_target 为 None 时由 ACFly 飞控原生锁航向 (0x0DC0)。"""
        if yaw_rad_target is None or not math.isfinite(yaw_rad_target):
            tmask = TYPE_MASK_POSVEL_ONLY
            yaw_val = 0.0
        else:
            tmask = TYPE_MASK_POSVEL_YAW
            yaw_val = float(wrap_pi(yaw_rad_target))
        msg = acfly_mav.MAVLink_set_position_target_local_ned_message(
            time_boot_ms=self._time_boot_ms(),
            target_system=self.target_system,
            target_component=self.target_component,
            coordinate_frame=acfly_mav.MAV_FRAME_LOCAL_NED,
            type_mask=tmask,
            x=float(x),
            y=float(y),
            z=float(z),
            vx=float(vx),
            vy=float(vy),
            vz=float(vz),
            afx=0.0,
            afy=0.0,
            afz=0.0,
            yaw=yaw_val,
            yaw_rate=0.0,
        )
        self._send_msg(msg)

    def send_local_velxy_posz_ned(
        self,
        vx_n: float,
        vy_e: float,
        z_ned: float,
        vz_d: float = 0.0,
        yaw_rad_target: Optional[float] = None,
    ) -> None:
        """发送局部 NED 水平速度 + 垂直位置设定值；yaw_rad_target 为 None 时飞控原生锁航向 (0x0DC3)。"""
        if yaw_rad_target is None or not math.isfinite(yaw_rad_target):
            tmask = TYPE_MASK_VELXY_POSZ_ONLY
            yaw_val = 0.0
        else:
            tmask = TYPE_MASK_VELXY_POSZ_YAW
            yaw_val = float(wrap_pi(yaw_rad_target))
        msg = acfly_mav.MAVLink_set_position_target_local_ned_message(
            time_boot_ms=self._time_boot_ms(),
            target_system=self.target_system,
            target_component=self.target_component,
            coordinate_frame=acfly_mav.MAV_FRAME_LOCAL_NED,
            type_mask=tmask,
            x=0.0,
            y=0.0,
            z=float(z_ned),
            vx=float(vx_n),
            vy=float(vy_e),
            vz=float(vz_d),
            afx=0.0,
            afy=0.0,
            afz=0.0,
            yaw=yaw_val,
            yaw_rate=0.0,
        )
        self._send_msg(msg)

    def set_auto_land_mode(self, wait_ack: bool = False) -> Optional[int]:
        """发送 DO_SET_MODE(AUTO.LAND)，与 acfly_ws 的 SetMode('AUTO.LAND') 对应。"""
        return self.set_custom_mode(
            ACFLY_MAIN_MODE_AUTO,
            ACFLY_SUB_MODE_AUTO_LAND,
            wait_ack=wait_ack,
            label="SET_MODE(AUTO.LAND)",
        )


class FlightCsvLogger:
    """CSV 飞行遥测记录器（含 ACFly 方言 mode_code / mode_code_reason 字段）。"""

    HEADER = [
        "t_sec",
        "phase",
        "armed",
        "custom_mode_hex",
        "acfly_mode_code",
        "acfly_mode_reason",
        "x",
        "y",
        "z",
        "rel_alt",
        "vx",
        "vy",
        "vz",
        "yaw_deg",
        "tgt_x",
        "tgt_y",
        "tgt_z",
        "tgt_yaw_deg",
        "bat_v",
        "statustext",
    ]

    def __init__(self, enabled: bool = True, log_dir: str = "logs") -> None:
        self.enabled = enabled
        self.log_dir = log_dir
        self._fp = None
        self._writer = None
        self._start_mono = 0.0
        self._last_flush_mono = 0.0

    def start(self, tag: str = "real_flight_1m") -> None:
        if not self.enabled:
            return
        try:
            os.makedirs(self.log_dir, exist_ok=True)
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            path = os.path.join(self.log_dir, f"{tag}_{ts}.csv")
            self._fp = open(path, "w", newline="", encoding="utf-8")
            self._writer = csv.writer(self._fp)
            self._writer.writerow(self.HEADER)
            self._fp.flush()
            self._start_mono = time.monotonic()
            self._last_flush_mono = self._start_mono
            print(f"[日志] 飞行遥测记录已开启: {path}")
        except Exception as exc:
            print(f"[警告] 无法创建飞行日志文件（不影响任务执行）: {exc}")

    def log_row(
        self,
        telemetry: AcflyTelemetry,
        phase: str,
        rel_alt: Optional[float],
        tgt_x: Optional[float] = None,
        tgt_y: Optional[float] = None,
        tgt_z: Optional[float] = None,
        tgt_yaw_rad: Optional[float] = None,
    ) -> None:
        if self._writer is None or self._fp is None:
            return
        now = time.monotonic()
        bat_v = telemetry.effective_battery_voltage_v()
        mc = enum_name("MODE_CODE", telemetry.acfly_mode_code) if telemetry.acfly_mode_code is not None else ""
        mr = (
            enum_name("MODE_CODE_REASON", telemetry.acfly_mode_code_reason)
            if telemetry.acfly_mode_code_reason is not None
            else ""
        )
        self._writer.writerow(
            [
                f"{now - self._start_mono:.3f}",
                phase,
                1 if telemetry.armed else 0,
                f"0x{telemetry.custom_mode:X}",
                mc,
                mr,
                f"{telemetry.pos_x:.4f}",
                f"{telemetry.pos_y:.4f}",
                f"{telemetry.pos_z:.4f}",
                f"{rel_alt:.4f}" if rel_alt is not None else "",
                f"{telemetry.vx_mps:.3f}",
                f"{telemetry.vy_mps:.3f}",
                f"{telemetry.vz_mps:.3f}",
                f"{math.degrees(telemetry.yaw_rad):.2f}" if telemetry.yaw_rad is not None else "",
                f"{tgt_x:.4f}" if tgt_x is not None else "",
                f"{tgt_y:.4f}" if tgt_y is not None else "",
                f"{tgt_z:.4f}" if tgt_z is not None else "",
                f"{math.degrees(tgt_yaw_rad):.2f}" if tgt_yaw_rad is not None else "",
                f"{bat_v:.2f}" if bat_v is not None else "",
                telemetry.consume_pending_statustext(),
            ]
        )
        if now - self._last_flush_mono >= 1.0:
            self._fp.flush()
            self._last_flush_mono = now

    def close(self) -> None:
        if self._fp is not None:
            try:
                self._fp.flush()
                self._fp.close()
            except Exception:
                pass
            self._fp = None
            self._writer = None


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="检查/下载 ACFly MAVLink 2.0 源码并验证 acfly 方言")
    parser.add_argument(
        "--download-local",
        action="store_true",
        help="即使系统其他位置已有源码，也强制下载一份到当前目录的 mavlink-gbp-release/",
    )
    cli_args = parser.parse_args()

    xml = _find_acfly_xml()
    if cli_args.download_local or xml is None:
        xml = _download_acfly_mavlink_source(_LOCAL_MAVLINK_DIR)

    print(f"[协议] ACFly MAVLink 源码: {xml}")
    print(f"[协议] 已加载方言模块: {getattr(acfly_mav, '__file__', acfly_mav)}")
