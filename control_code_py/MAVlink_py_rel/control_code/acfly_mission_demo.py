from __future__ import annotations

import argparse
import sys

from acfly_flight_base import (
    AcflyFlightController,
    FlightAbortError,
    FlightSafeLanded,
    load_flight_config,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="ACFly 教学版主控：读取 flight_config.yaml 完成 1m×1m 方框飞行")
    parser.add_argument("--config", default=None, help="YAML 配置文件路径（默认读取同目录 flight_config.yaml）")
    parser.add_argument("--connect", default=None, help="覆盖串口/地址")
    parser.add_argument("--baud", type=int, default=None, help="覆盖串口波特率")
    parser.add_argument("--alt", type=float, default=None, help="覆盖起飞高度（m）")
    parser.add_argument("--side", type=float, default=None, help="覆盖方框边长（m）")
    parser.add_argument("--speed", type=float, default=None, help="覆盖航点巡航速度（m/s）")
    parser.add_argument("--no-log", action="store_true", help="关闭 CSV 飞行日志")
    parser.add_argument("--verbose", action="store_true", help="打印每秒实时进度")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    cfg = load_flight_config(args.config)
    mission_cfg = cfg.get("mission") or {}

    alt = float(mission_cfg.get("alt_m", 1.0)) if args.alt is None else args.alt
    side = float(mission_cfg.get("side_m", 1.0)) if args.side is None else args.side

    overrides = {
        "connect": args.connect,
        "baud": args.baud,
        "speed_mps": args.speed,
        "verbose": True if args.verbose else None,
    }
    if args.no_log:
        overrides["log_dir"] = None

    try:
        with AcflyFlightController.from_config(
            config_path=args.config,
            overrides=overrides,
            log_prefix="acfly_mission_demo",
        ) as drone:
            # 1. 地面预热，等待遥控器切入 OFFBOARD 并自动解锁
            drone.wait_offboard_and_arm()

            # 2. 原地锁 XY 平滑起飞
            drone.takeoff(alt=alt)

            # 3. 沿起飞坐标系飞方框（四边无累积漂移）
            drone.fly_to(forward=side, left=0.0)    # 边1：原点 P0 -> P1
            drone.turn_to(90)                       # 顶点1：右转至 +90°

            drone.fly_to(forward=side, left=-side)  # 边2：P1 -> P2
            drone.turn_to(180)                      # 顶点2：右转至 +180°

            drone.fly_to(forward=0.0, left=-side)   # 边3：P2 -> P3
            drone.turn_to(270)                      # 顶点3：右转至 +270°

            drone.fly_to(forward=0.0, left=0.0)     # 边4：P3 -> 回到原点 P0
            drone.turn_to(0)                        # 顶点4：回正初始航向 0°

            # 4. 切换 AUTO.LAND 自动降落并等待触地上锁
            drone.land()

    except FlightSafeLanded as e:
        print(f"[结束] 已触发安全保护并完成原地降落：{e}")
        sys.exit(0)
    except FlightAbortError as e:
        print(f"[中止] {e}")
        sys.exit(1)
    except KeyboardInterrupt:
        sys.exit(130)


if __name__ == "__main__":
    main()
