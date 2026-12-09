# ACFly MAVLink C++ 实机控制使用说明

这套代码用于在 RK3566 等 Linux 机载端通过串口直连 ACFly 飞控，基于 C++17 和 MAVLink 2.0 实现室内自主飞行控制。

## 一、目录与文件说明

`control_code_cpp_real` 工程包含 3 个核心模块（编译为静态库 `libacfly_flight_core.a`）及主控/示例入口：

| 文件 | 作用 | 修改频率 |
| :--- | :--- | :--- |
| `include/mavlink_link.hpp`<br>`src/mavlink_link.cpp` | 跨平台串口（`/dev/ttyS0`，`921600`）/ TCP / UDP 收发、1Hz 心跳线程、遥测解码、控制帧发送和 CSV 日志写入 | 通常不改 |
| `include/acfly_flight.hpp`<br>`src/acfly_flight.cpp` | 固定参考系 `R(-frame_yaw)` 坐标逆补偿、平滑轨迹规划、起飞/航点/转向/悬停/降落执行器和 50Hz 安全守卫引擎（`FlightActionRunner`） | 调默认容差或围栏时修改 |
| `include/acfly_missions.hpp`<br>`src/acfly_missions.cpp` | 组合基础动作实现内置任务（遥测诊断、自动起降、前飞 1m、平移方框、转向方框）、会话管理与命令行参数解析 | 改航线或新增任务时修改 |
| `src/main_controller.cpp` | 统一主控入口（编译为 `build/acfly_main`），通过 `--task <任务名>` 调度各任务 | 新增任务时加一行分发 |
| `example/acfly_*.cpp` | 5 个独立可执行程序入口，直接调用对应任务 | 通常不改 |

调用关系：

```text
src/main_controller.cpp / example/acfly_*.cpp    解析命令行参数，调度目标任务
                     |
                     v
acfly_missions.hpp / .cpp                        按顺序调用飞行动作编排航线
                     |
                     v
acfly_flight.hpp / .cpp                          50Hz 控制循环、R(-frame_yaw) 坐标补偿、轨迹平滑、安全保护
                     |
                     v
mavlink_link.hpp / .cpp                          MAVLink 2.0 acfly 方言编解码、串口收发（/dev/ttyS0, 921600）
```

## 二、环境配置与运行

### 1. 硬件与编译环境

1. 串口连接：机载端串口（默认 `/dev/ttyS0`）交叉接 ACFly 飞控对应串口（`TX-RX`、`RX-TX`、`GND` 共地，3.3V TTL），波特率 `921600`，与地面站串口配置保持一致。
2. 定位模块：室内飞行前确认光流或视觉定位（如 MicoVio / SLAM）已正常输出 `LOCAL_POSITION_NED`。MicoVio 的安装正方向在机头左侧，光流朝向因厂商而异，先手飞定点模式确认定位稳定，再运行程序。
3. 串口权限与编译依赖（RK3566 Linux）：

```bash
# 将当前用户加入 dialout 组获取 /dev/ttyS0 权限（重新登录生效）
sudo usermod -aG dialout "$USER"

# 检查是否有其他进程或串口终端占用 /dev/ttyS0
sudo fuser -v /dev/ttyS0 || true

# 安装 C++17 编译工具链
sudo apt update
sudo apt install -y build-essential cmake ninja-build
```

编译前确认工程目录下存在 MAVLink 2.0 C 头文件 `generated/mavlink/acfly/mavlink.h`，也可以在 CMake 配置时通过 `-DMAVLINK_DIR=...` 指定头文件路径。

### 2. 编译与启动程序

进入 `control_code_cpp_real` 目录执行编译脚本：

```bash
cd ~/control_code_cpp_real
chmod +x build.sh
./build.sh
```

编译完成后会在 `build/` 下生成 `acfly_main` 和 5 个独立可执行程序：

```bash
# 拆桨只读遥测诊断（不解锁、不发控制指令）
./build/acfly_telemetry_check

# 自动起降（起飞 1.0m，悬停 3.0s 后自动降落）
./build/acfly_takeoff_land

# 沿初始机头前飞 1.0m 后降落
./build/acfly_forward_1m

# 1m × 1m 平移方框（机头全程保持初始朝向）
./build/acfly_square_flight

# 1m × 1m 转向方框（0x05F8 闭环角速度原地转向 + 0x0DF8 锁航向直飞）
./build/acfly_square_flight_yaw
```

统一主控 `acfly_main` 与独立程序支持相同的命令行选项：

```bash
# 运行默认 1m × 1m 顺时针转向方框
./build/acfly_main --task square_yaw

# 自定义高度、边长、巡航速度和逆时针绕行方向
./build/acfly_square_flight_yaw --alt 1.0 --side 1.2 --speed 0.30 --square-dir left

# 回到原点 P0 后直接降落，不执行第 4 次回正转向
./build/acfly_square_flight_yaw --no-final-turn

# 指定串口和波特率，或关闭 CSV 日志
./build/acfly_square_flight_yaw --connect /dev/ttyUSB0 --baud 921600 --no-log

# 查看任意任务的全部可用参数
./build/acfly_square_flight_yaw --help
```

### 3. 遥控器操作步骤

1. 飞机平放于空旷地面，保持上锁，遥控器切到非 OFFBOARD 模式（如定点模式），再运行程序。
2. 看终端输出 `[STAGE] 进入阶段: WAIT | 等待遥控器切入 OFFBOARD` 和 `[STATE] phase=WAIT ... odom=OK`，确认坐标稳定、没有跳变。
3. 将遥控器模式开关切到 OFFBOARD。程序确认进入 OFFBOARD 且定位有效后，会自动锁存初始航向、请求解锁，并按顺序起飞、执行航线和降落上锁。
4. 飞行中发现异常，直接把模式开关拨离 OFFBOARD，或者拨动遥控器任意摇杆切出任务模式。程序会在 20ms 内检测到模式变化并立即停止发指令。

## 三、任务编写示例

自定义任务通过 `execute_flight_session()` 管理连接、日志和中断降落，并在任务函数内按顺序调用 `FlightActionRunner` 的飞行动作。

### 1. 默认任务（1m × 1m 转向方框）

默认 1m × 1m 顺时针转向方框任务的核心代码如下：

```cpp
#include "acfly_missions.hpp"

int my_square_yaw_mission(FlightActionRunner& flight) {
    // 地面预热 0x0DC7，等待切入 OFFBOARD 并解锁
    if (auto st = flight.wait_offboard_and_arm(); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 原地锁 XY 起飞 1.0m，到位后锁存相对系原点 (0, 0, 0)
    if (auto st = flight.takeoff(1.0, 30.0, true); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 沿起飞坐标系顺时针飞方框，回原点后回正航向
    const double speed = 0.30;
    const double yaw_tol = 5.0;
    const double yaw_rate = 0.45;  // rad/s (约 25.8°/s)

    if (auto st = flight.fly_to_rel(1.0,  0.0, 0.0, speed, 25.0, "边1"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(1.0,  0.0, 0.0,  90.0, yaw_tol, yaw_rate, 0.0, 15.0, "转向1"); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    if (auto st = flight.fly_to_rel(1.0, -1.0, 0.0, speed, 25.0, "边2"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(1.0, -1.0, 0.0, 180.0, yaw_tol, yaw_rate, 0.0, 15.0, "转向2"); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    if (auto st = flight.fly_to_rel(0.0, -1.0, 0.0, speed, 25.0, "边3"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(0.0, -1.0, 0.0, 270.0, yaw_tol, yaw_rate, 0.0, 15.0, "转向3"); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    if (auto st = flight.fly_to_rel(0.0,  0.0, 0.0, speed, 25.0, "边4"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(0.0,  0.0, 0.0,   0.0, yaw_tol, yaw_rate, 0.0, 15.0, "转向4回正"); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 切入 AUTO.LAND 并等待触地上锁
    return flight.land("请求 AUTO.LAND 原地降落", "已触地并自动上锁，任务完成");
}
```

### 2. 其他航线写法

起飞后前飞 1m、悬停 2 秒并降落（替换上面中间的航段代码）：

```cpp
if (auto st = flight.fly_to_rel(1.0, 0.0, 0.0, 0.30, 25.0, "前飞1m"); st != ActionStatus::OK)
    return flight.finish_on_status(st);
if (auto st = flight.hover_rel(1.0, 0.0, 0.0, 2.0, "悬停2秒"); st != ActionStatus::OK)
    return flight.finish_on_status(st);
```

起飞 1m 后前飞 1m、原地右转 90°、沿新机头方向再前飞 1m 后降落：

```cpp
if (auto st = flight.fly_to_rel(1.0, 0.0, 0.0, 0.30, 25.0, "第一段"); st != ActionStatus::OK)
    return flight.finish_on_status(st);
if (auto st = flight.rotate_at_rel(1.0, 0.0, 0.0, 90.0, 5.0, 0.45, 0.0, 15.0, "右转90度"); st != ActionStatus::OK)
    return flight.finish_on_status(st);
if (auto st = flight.fly_to_rel(1.0, -1.0, 0.0, 0.30, 25.0, "第二段"); st != ActionStatus::OK)
    return flight.finish_on_status(st);
```

不转向平移走方框（全程保持起飞时的机头朝向）：

```cpp
if (auto st = flight.fly_to_rel(1.0,  0.0, 0.0, 0.30, 25.0, "前飞1m"); st != ActionStatus::OK) return flight.finish_on_status(st);
if (auto st = flight.fly_to_rel(1.0, -1.0, 0.0, 0.30, 25.0, "右移1m"); st != ActionStatus::OK) return flight.finish_on_status(st);
if (auto st = flight.fly_to_rel(0.0, -1.0, 0.0, 0.30, 25.0, "后退1m"); st != ActionStatus::OK) return flight.finish_on_status(st);
if (auto st = flight.fly_to_rel(0.0,  0.0, 0.0, 0.30, 25.0, "回原点"); st != ActionStatus::OK) return flight.finish_on_status(st);
```

新增独立可执行程序时，在 `example/` 下新建 `.cpp` 文件并用 `execute_flight_session()` 包装任务函数，在 `CMakeLists.txt` 末尾添加对应的 `add_executable` 与 `target_link_libraries(... PRIVATE acfly_flight_core)`，然后执行 `./build.sh` 编译即可。

## 四、参数配置与控制接口

### 1. 常用参数（命令行选项与配置结构体）

下表列出 `FlightControlConfig` 和 `SquareMissionParams` 的常用字段及对应命令行参数：

| 结构体字段 | 命令行选项 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- |
| `connect` | `--connect` | `"/dev/ttyS0"` | 串口路径或网络地址（如 `tcp:127.0.0.1:9010`） |
| `baud` | `--baud` | `921600` | 串口波特率 |
| `alt_m` | `--alt` | `1.0` | 起飞相对高度（m） |
| `side_m` | `--side` | `1.0` | 正方形边长（m） |
| `square_dir` | `--square-dir` | `"right"` | 方框绕行方向：`right`（顺时针右转）或 `left`（逆时针左转） |
| `speed_mps` | `--speed` | `0.30` | 水平巡航速度上限（m/s），室内建议 `0.25 ~ 0.40` |
| `climb_speed_mps` | `--climb-speed` | `0.35` | 起飞锁 XY 爬升速度（m/s） |
| `max_yaw_rate_radps` | `--yaw-rate` | `0.45` | 原地转向最大角速度（rad/s，约 `25.8°/s`） |
| `yaw_tol_deg` | `--yaw-tol` | `5.0` | 转向到位角度容差（度） |
| `final_turn` | `--no-final-turn` | `true` | 回到原点 P0 后是否执行第 4 次回正转向 |
| `pos_tol_m` / `alt_tol_m` | `--pos-tol` / `--alt-tol` | `0.20` / `0.20` | 水平和高度到达容差（m） |
| `arrive_vel_mps` | `--arrive-vel` | `0.20` | 到达判定最大三维融合速度（m/s） |
| `settle_s` | `--settle-sec` | `0.50` | 到位稳态确认时长（s） |
| `max_xy_drift_m` | `--max-xy-drift` | `0.80` | 水平偏离或航段偏线自动降落阈值（m，`<=0` 关闭） |
| `max_alt_m` | `--max-alt` | `2.50` | 室内高度上限（m），超限自动降落 |
| `max_radius_m` | `--max-radius` | `3.00` | 距起飞点水平半径上限（m），超限自动降落 |
| `compensate_acfly_yaw` | `--cmd-frame` | `true` (`acfly-yaw-comp`) | 是否启用 ACFly 固定参考系 `R(-frame_yaw)` 逆补偿，实机保持开启 |
| `log_dir` / `enable_log` | `--log-dir` / `--no-log` | `"logs"` / `true` | CSV 飞行日志目录和开关 |

### 2. `FlightActionRunner` 常用接口

| 方法 | 参数 | 说明 |
| :--- | :--- | :--- |
| `wait_offboard_and_arm()` | 可选启动横幅 | 发 `0x0DC7` 零速预热帧，等待进入 OFFBOARD 且定位有效后自动解锁，并锁存初始航向 |
| `takeoff(alt_m, timeout_s=30.0, latch_rel_frame=true)` | 目标相对高度（m） | 锁 XY 平滑爬升至目标高度，到位后将 Home 正上方设为起飞系原点 `(0, 0, 0)` |
| `fly_to_rel(forward, left, up, speed, timeout, label)` | 相对起飞原点与初始机头的坐标（m） | 发 `0x0DF8` 沿平滑直线飞往起飞系目标点，多段闭合航线不会累积位移误差 |
| `rotate_at_rel(forward, left, up, yaw_offset_deg, yaw_tol, max_yaw_rate, ...)` | 相对起飞初始航向的目标角（度，正为右转） | 发 `0x05F8` 在指定相对点闭环角速度转向，到位稳定 `0.50s` 后补发 `0x0DF8` 锁住新航向 |
| `hover_rel(forward, left, up, duration_s, label)` | 相对坐标（m）与悬停秒数 | 发 `0x0DF8` 在指定相对点原地悬停，另有 `hover_home(alt_m, duration_s)` |
| `land(enter_msg, done_msg)` | 终端提示文案 | 保持当前位置并请求 `AUTO.LAND`，等待触地自动上锁后返回 |
| `finish_on_status(st)` | 前置动作返回的 `ActionStatus` | `SAFE_LAND` 时转入 `land()` 降落，`ABORT` 时直接返回 `1` |
| `mav()` | 无 | 返回底层遥测对象，可读取 `pos_x / pos_y / pos_z`、`relative_alt_m()`、`yaw_rad` 和 `battery_voltage_v` |

每个动作调用后检查返回值 `st != ActionStatus::OK` 并直接交给 `finish_on_status(st)` 处理。`fly_to_rel` 和 `rotate_at_rel` 都以起飞原点和初始航向为基准，多段闭合航线不会叠加误差；转向完成时底层已发送 `0x0DF8` 锁住新航向，后续直接调用 `fly_to_rel` 即可沿新朝向飞行。

## 五、保护机制

`FlightActionRunner` 在 50Hz 循环中执行以下检查，任务函数无需单独处理：

| 保护项 | 触发条件 | 执行动作 |
| :--- | :--- | :--- |
| 飞手接管检测 | 飞行中飞控退出 OFFBOARD 或意外上锁 | 立即停止下发指令并返回 `ABORT` 退出 |
| 地面意外解锁保护 | 地面 `WAIT` 待命阶段检测到飞机已解锁 | 下发 `z + 0.25m` 压住机身直至上锁，返回 `ABORT` |
| 心跳断流检测 | 超过 `2.0s` 未收到飞控心跳 | 中止任务并退出 |
| 定位断流与跳变检测 | 飞行中超过 `0.5s` 无位置/姿态数据，或单帧位移突变 `> 0.5m` / 偏航突变 `> 45°` | 断流时切换 `AUTO.LAND` 原地降落；跳变时返回 `ABORT` 交由人工接管 |
| 室内软围栏 | 相对高度超过 `max_alt_m + 0.35m`，或水平半径超过 `max_radius_m + 0.35m` | 切换 `AUTO.LAND` 原地降落 |
| 漂移与偏线防抖 | 起飞/悬停/转向偏离锁点，或直飞偏离航段线段 `> 0.80m` 持续 `0.3s` | 切换 `AUTO.LAND` 原地降落 |
| 超时与中断保护 | 起飞（30s）、航点（25s）、转向（15s）超时，或终端按 `Ctrl+C` / `SIGTERM` | 已解锁且仍在 OFFBOARD 时，自动请求 `AUTO.LAND` |

## 六、坐标系与控制逻辑说明

### 1. 方向定义

- 接口参数按前、左、上定义：`forward > 0` 向前，`left > 0` 向左（向右传负值），`up > 0` 向上。
- 转向角度沿用 NED 习惯：俯视顺时针（右转）为正，逆时针（左转）为负。
- 飞控底层与 CSV 日志使用 NED 坐标系：`x` 向北、`y` 向东、`z` 向下，起飞 1m 时日志中的 `z` 约为 `-1.0`，同时日志中另有一列向上为正的 `rel_alt`。

### 2. 控制帧掩码选择

`SET_POSITION_TARGET_LOCAL_NED` 在各阶段使用的 `type_mask` 如下：

- `0x0DC7`：用于地面 `WAIT` 和 `ARM` 阶段预热。发送零速度指令，屏蔽 `yaw` 和 `yaw_rate`，满足飞控切入 OFFBOARD 前的持续控制流要求。
- `0x0DF8`：用于起飞、航点、悬停和降落前保持。只发目标位置 `(x, y, z)`，屏蔽 `yaw` 和 `yaw_rate`，航向交给飞控自行保持，避免外部偏航指令与飞控冲突。
- `0x05F8`：用于原地转向。锁定位置 `(x, y, z)`，只发 `yaw_rate` 并屏蔽绝对 `yaw`，按实时姿态角做角速度闭环（`Kp = 1.2`，死区 `min(2.5°, yaw_tol * 0.5)`，最小蠕动 `0.12 rad/s`），转到位后切回 `0x0DF8` 锁住新航向。角速度闭环可以避开绝对偏航零偏问题，限速也能防止室内视觉定位因转得太快丢帧。

### 3. 固定起飞航向坐标补偿

ACFly 飞控接收 `MAV_FRAME_LOCAL_NED` 位置指令时，内部会按初始航向做一次旋转（实际位置 `= R(+frame_yaw) * 下发坐标`）。开机机头不朝正北时，直接发地球 NED 坐标会导致航线整体偏转。

程序进入 OFFBOARD 后锁存一次 `frame_yaw = takeoff_yaw`，整次飞行下发水平坐标前都乘以 `R(-frame_yaw)` 做逆补偿。这个角度在原地转向时不更新，否则悬停点会跟着实时偏航角摆动。

### 4. 平滑轨迹与到达判定

航点移动时通过梯形加减速（默认巡航 `0.30 m/s`，加减速 `0.40 m/s²`）逐步推进参考点。如果机身落后参考点超过 `leash_m`（默认 `0.35m`），参考点暂停推进，等机身跟上后再继续，避免直接给终点造成过冲。

起飞和航点阶段要求水平误差（`<= 0.20m`）、高度误差（`<= 0.20m`）和飞控三维融合速度（起飞 `<= 0.25 m/s`，航点 `<= 0.20 m/s`）同时满足容差并持续 `0.50s`；转向阶段要求偏航误差（`<= 5.0°`）、水平偏移（`<= 0.25m`）、高度偏移（`<= 0.25m`）和融合速度（`<= 0.25 m/s`）同时满足并持续 `0.50s`，退出计时采用放宽的迟滞阈值防止边界抖动。

## 七、飞行前检查

- 首次部署先拆桨运行 `./build/acfly_telemetry_check`，确认通信与坐标方向正常。
- 起飞点周围水平半径至少 `2.5m`、上方至少 `2.5m` 内无障碍物。
- 电池电压充足，避免飞行中触发低电保护或动力不足。
- 定位模块工作正常，待命界面打印的 `pos` 和 `yaw` 稳定、频率 `>= 10Hz`，没有明显跳变。
- 串口设备与权限正常，没有其他进程占用同一串口。
- 运行程序前飞机处于上锁状态，遥控器不在 OFFBOARD 模式。
- 飞行过程中手持遥控器，出现异常直接切出 OFFBOARD 或拨动摇杆接管。

## 八、飞行日志说明

每次运行默认在 `logs/` 下以 50Hz 生成带时间戳的 CSV 文件（如 `logs/square_flight_yaw_20261209_151000.csv`），排查问题时主要看以下字段：

| 列名 | 含义 | 用途 |
| :--- | :--- | :--- |
| `t_sec` | 任务运行时间戳（秒） | 查看起飞、各航段和每次转向的耗时 |
| `phase` | 当前阶段（`TAKEOFF / HOLD / WAYPOINT / ROTATE / LAND`） | 定位异常发生的阶段 |
| `armed` / `custom_mode_hex` | 解锁状态（`0/1`）与飞控模式码（`0x60000` 为 OFFBOARD，`0x6040000` 为 AUTO.LAND） | 检查是否发生人工接管或正常切入降落 |
| `x / y / z`、`rel_alt` | 飞控回传的实际 NED 位置（m）及相对起飞点高度（向上为正，m） | 查看实际轨迹是否跑偏、掉高或漂移 |
| `tgt_x / tgt_y / tgt_z` | 程序下发的目标 NED 位置（m） | 核对目标点计算和轨迹推进是否正常 |
| `yaw_deg` / `tgt_yaw_deg` | 实际航向角与目标航向角（度，`0x0DF8` 直飞段目标偏航为空） | 排查转向方向、角速度和收敛情况 |
| `vx / vy / vz` | 飞控融合速度（m/s，`vz` 向上为正） | 检查起飞爬升与到位停稳时的速度收敛 |
| `bat_v` / `statustext` | 电池电压（V）与飞控回传文本消息 | 排查低电告警或飞控状态提示 |
