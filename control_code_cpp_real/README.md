# ACFly MAVLink C++17 室内实机控制工程（RK3566 + MicoVio）

本工程用于 **ACFly 室内实机飞行控制**（RK3566 Linux + MicoVio + MAVLink 2.0）。

## 硬件与运行环境预设

| 项目 | 默认配置 |
| --- | --- |
| 机载上位机 | RK3566（Linux，本机原生 C++17 编译） |
| 通信串口 | UART0 (`/dev/ttyS0`)，波特率 `921600`（8N1，无流控，独占锁） |
| 室内定位 | MicoVio 视觉惯性里程计（直连 ACFly 飞控融合输出 `LOCAL_POSITION_NED`） |
| 切入方式 | 地面未解锁状态下启动程序 -> 预发 `0x0DC7` 零速 -> 遥控器拨杆手动切入 `OFFBOARD` -> 程序自动解锁起飞 |
| 室内默认参数 | 高度 `1.0 m`，正方形边长 `1.0 m`，巡航 `0.30 m/s`，转向 `0.45 rad/s`（`0x05F8` 闭环角速度）；软电子围栏上限：高度 `<= 2.5 m`、半径 `<= 3.0 m` |

## 模块化架构

工程采用 **3 个核心模块 + 1 个主控入口**（编译为静态库 `libacfly_flight_core.a`），示例入口位于 `example/` 目录：

| 模块 | 头文件 (`include/`) | 源文件 (`src/` / `example/`) | 职责说明 |
| --- | --- | --- | --- |
| 通信与遥测层 | `mavlink_link.hpp` | `src/mavlink_link.cpp` | 跨平台 UART(921600)/TCP/UDP 传输 + `AcflyMavlinkController`（心跳、遥测缓存、指令发送、CSV 日志） |
| 飞行功能函数库 | `acfly_flight.hpp` | `src/acfly_flight.cpp` | `ControlAcflyCpp`（固定系 `R(-yaw_ref)` 逆补偿、`0x0DC7`/`0x0DF8`/`0x05F8` 发送）、`SmoothLineTrajectory`（梯形轨迹 + 0.35m Leash）、`FunctionAcflyCpp` 以及 `FlightActionRunner`（50Hz 安全守卫引擎，对外提供 `wait_offboard_and_arm`、`takeoff`、`hover_*`、`rotate_*`、`fly_to_rel`、`land` 等函数） |
| 任务与参数层 | `acfly_missions.hpp` | `src/acfly_missions.cpp` | 组合飞行动作函数实现全部任务（`run_telemetry_check`、`run_takeoff_land_mission`、`run_forward_1m_mission`、`run_square_mission`）、会话包装与公共 CLI 参数解析 |
| 统一主控 | — | `src/main_controller.cpp` | 生成 `build/acfly_main`，通过 `--task <任务名>` 统一调用任务/飞行函数 |
| 独立示例入口 | — | `example/acfly_telemetry_check.cpp`、`example/acfly_takeoff_land.cpp`、`example/acfly_forward_1m.cpp`、`example/acfly_square_flight.cpp`、`example/acfly_square_flight_yaw.cpp` | 5 个独立可执行程序入口，直接调用 `acfly_missions` 中的对应任务 |

## 核心实机安全机制（50Hz 状态机）

1. **ACFly 固定参考系逆补偿 `R(-yaw_ref)`**：锁存起飞瞬间参考航向零点，整次飞行位置指令统一乘以固定逆矩阵 `R(-yaw_ref)`，确保任意原点与初始机头朝向下精准锁点、直飞与原地转向。
2. **`0x05F8` 闭环角速度原地转向 + `0x0DF8` 原生锁航向直飞**：拐点转向采用 `0x05F8`（锁点 XYZ + 基于 `ATTITUDE.yaw` 的 P 闭环 `yaw_rate`，默认限速 `0.45 rad/s`），4 项收敛稳态 `0.50s` 后当拍补发 `0x0DF8` 锁死新航向，4 条直飞边全程采用 `0x0DF8` 飞控原生锁航向。
3. **地面预热与意外解锁保护**：待命阶段持续以 50Hz 发送 `0x0DC7` 零速 setpoint；若待命期间检测到意外解锁，自动触发 `z + 0.25m` 下压保护防止带桨窜起。
4. **飞手接管零抢控**：飞行全程 50Hz 监测 `custom_mode`，一旦飞手拨杆切出 `OFFBOARD`，程序立即停止发控并安全退出。
5. **室内软电子围栏、漂移与跳变保护**：实时监测定位跳变（位移 `> 0.5m` 或偏航 `> 45°`）、软围栏（高度 `<= 2.5m`、水平半径 `<= 3.0m`）、水平/航段偏离 `0.80m`（`0.3s` 防抖）以及各阶段超时保护（起飞 `30s` / 航点 `25s` / 转向 `15s`）。
6. **严格多收敛与 `AUTO.LAND` 自动降落**：起飞、航点与转向均要求位置/高度/速度（转向含航向角）多项收敛并稳态确认 `0.50s`（带迟滞防抖）；降落采用 `DO_SET_MODE(AUTO.LAND)` 并准确识别 ACFly 触地上锁切回 `0x60000` 状态；默认在 `logs/` 下记录完整 CSV 遥测日志。

## 快速开始（RK3566 Linux）

- **完整教学与实机使用手册**（接口速查、航线模板、底层原理说明、安全清单与日志解读）：[docs/ACFly_MAVLink_CPP实机教学使用手册.md](docs/ACFly_MAVLink_CPP实机教学使用手册.md)

```bash
# 1. 确认已存在 ACFly MAVLink 2.0 C 头文件 generated/mavlink（详见教学手册）
# 2. 编译全部程序（包含统一主控 acfly_main 及 5 个独立示例程序）
chmod +x build.sh
./build.sh

# 3. 使用统一主控 acfly_main 调用各个任务函数
./build/acfly_main --task telemetry
./build/acfly_main --task takeoff_land --alt 1.0 --hover 3.0
./build/acfly_main --task forward_1m   --alt 1.0 --forward 1.0
./build/acfly_main --task square       --alt 1.0 --side 1.0
./build/acfly_main --task square_yaw   --alt 1.0 --side 1.0 --yaw-rate 0.45

# 4. 也可直接运行 5 个独立示例程序（行为与参数完全一致）
./build/acfly_telemetry_check
./build/acfly_takeoff_land
./build/acfly_forward_1m
./build/acfly_square_flight
./build/acfly_square_flight_yaw
```
