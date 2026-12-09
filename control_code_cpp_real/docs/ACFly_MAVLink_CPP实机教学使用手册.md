# ACFly 无人机 MAVLink C++ 实机控制教学与使用手册

> **文档说明**：本手册面向机载电脑（如 RK3566 / 树莓派等 Linux 开发板）通过串口直连 ACFly 飞控的 **C++17 实机二次开发与教学使用**（对应本地工程目录 `control_code_cpp_real`）。核心代码已按「底层通信层 → 飞行功能与保护层 → 任务与主控层」拆分为 **3 个核心模块**（编译为静态库 `libacfly_flight_core.a`），写新航线只需按顺序调用几个原子飞行动作函数，不需要关心底层 MAVLink 字节流与安全守卫细节。

---

## 一、项目文件结构

整个 C++ 实机控制工程采用清晰的分层结构，日常开发只需关注核心 3 层 + 入口文件：

| 文件路径 | 所属层级 | 作用说明 | 日常是否需要修改 |
| :--- | :--- | :--- | :--- |
| `include/mavlink_link.hpp`<br>`src/mavlink_link.cpp` | 底层通信层 | 负责跨平台串口 (`/dev/ttyS0 @ 921600`) / TCP / UDP 收发、1Hz 心跳线程、遥测解码、控制帧发送与 CSV 飞行日志记录 | **不需要**（硬件配置勿动） |
| `include/acfly_flight.hpp`<br>`src/acfly_flight.cpp` | 飞行功能与保护层 | 封装固定参考系 `R(-frame_yaw)` 逆补偿、平滑直线轨迹、起飞/航点/原地转向/悬停/降落动作，以及 50Hz 核心安全保护引擎 (`FlightActionRunner`) | **一般不需要**（调默认容差或围栏时改） |
| `include/acfly_missions.hpp`<br>`src/acfly_missions.cpp` | 任务与参数层 | 组合基础飞行动作实现内置任务（遥测诊断、自动起降、前飞 1m、平移方框、转向方框）与命令行参数解析 | **新增/修改飞行任务主要改这里** |
| `src/main_controller.cpp` | 统一主控入口 | 编译为 `build/acfly_main`，通过 `--task <任务名>` 统一调度各个任务 | 新增任务时加一行分发即可 |
| `example/acfly_*.cpp` | 独立示例入口（5 个） | 5 个独立可执行程序入口，直接调用对应任务 | **不需要**（可直接作为新程序模板） |

### 模块调用关系

```text
+-------------------------------------------------------------------+
|  src/main_controller.cpp  或  example/acfly_square_flight_yaw.cpp |
|    （统一主控 / 独立任务入口：按顺序组合飞行任务）                  |
+---------------------------------+---------------------------------+
                                  |
                                  v
+-------------------------------------------------------------------+
|  acfly_missions.hpp / .cpp     （任务层：只写“先飞哪、再转哪”）     |
|    调用：wait_offboard_and_arm / takeoff / fly_to_rel /           |
|          rotate_at_rel / hover_rel / land / finish_on_status      |
+---------------------------------+---------------------------------+
                                  |
                                  v
+-------------------------------------------------------------------+
|  acfly_flight.hpp / .cpp       （飞行功能 + 50Hz 核心安全保护）     |
|    内部自动完成：50Hz 控制循环、R(-frame_yaw) 固定坐标补偿、       |
|    0.35m 牵引绳平滑轨迹、0x05F8 闭环转向、多收敛到位判断、         |
|    飞手接管零抢控 / 软围栏 / 偏线防抖 / 跳变与超时保护             |
+---------------------------------+---------------------------------+
                                  |
                                  v
+-------------------------------------------------------------------+
|  mavlink_link.hpp / .cpp       （MAVLink 2.0 acfly 方言通信）      |
|    通过串口 /dev/ttyS0 (921600) 与 ACFly 飞控收发指令和遥测        |
+-------------------------------------------------------------------+
```

---

## 二、快速上手（5 分钟编译跑通）

### 1. 环境准备

- **硬件连接**：机载开发板串口（默认 `/dev/ttyS0`）交叉连接 ACFly 飞控数传/板载串口（`TX↔RX`、`RX↔TX`、`GND↔GND` 共地，确认均为 3.3V TTL），波特率 `921600`（需与飞控地面站参数一致）。
- **定位就绪**：室内飞行确保光流/视觉定位（如 MicoVio / SLAM）已正常输出 `LOCAL_POSITION_NED`，飞控状态指示灯正常。
- **注意事项**：MicoVio 安装正方向是机头方向的左边，光流每家厂商安装方向可能不一致，**务必先确保遥控器手飞定点稳定无漂移，再尝试程序飞行**。
- **串口权限与编译依赖（RK3566 Linux）**：

```bash
# 1. 将当前用户加入 dialout 组获取 /dev/ttyS0 权限（重新登录生效）
sudo usermod -aG dialout "$USER"
# 确认无串口终端占用 /dev/ttyS0（如有占用则停用 serial-getty@ttyS0.service）
sudo fuser -v /dev/ttyS0 || true

# 2. 安装 C++17 编译工具链
sudo apt update
sudo apt install -y build-essential cmake ninja-build
```

> **提示**：首次编译需确保工程目录下存在 MAVLink 2.0 C 头文件 `generated/mavlink/acfly/mavlink.h`，也可通过 `-DMAVLINK_DIR=...` 指定头文件路径。

### 2. 一键编译与运行内置任务

进入 `control_code_cpp_real` 目录执行一键编译脚本：

```bash
cd ~/control_code_cpp_real
chmod +x build.sh
./build.sh
```

编译完成后会在 `build/` 目录生成 **1 个统一主控 + 5 个独立可执行程序**：

```bash
# 0. 首次上机强烈建议先【拆桨】跑只读遥测诊断（不解锁、不发控制指令）
./build/acfly_telemetry_check

# 1. 自动起降（起飞 1.0m -> 悬停 3.0s -> AUTO.LAND 降落）
./build/acfly_takeoff_land

# 2. 沿初始机头前飞 1.0m 后降落
./build/acfly_forward_1m

# 3. 1m × 1m 平移方框（机头全程朝前不转向）
./build/acfly_square_flight

# 4. 1m × 1m 机头转向方框（默认推荐：0x05F8 闭环角速度原地转向 + 0x0DF8 锁航向直飞）
./build/acfly_square_flight_yaw
```

也可以全部通过统一主控 `acfly_main --task <任务名>` 调用，效果完全一致：

```bash
# 默认 1m × 1m 向右顺时针转向方框（起飞 1.0m，速度 0.30m/s，转向 0.45rad/s）
./build/acfly_main --task square_yaw

# 自定义高度 1.0m、边长 1.2m、巡航速度 0.30m/s、向左逆时针绕行
./build/acfly_square_flight_yaw --alt 1.0 --side 1.2 --speed 0.30 --square-dir left

# 回到原点 P0 后不执行第 4 次回正转向，直接降落
./build/acfly_square_flight_yaw --no-final-turn

# 指定串口或波特率，或关闭 CSV 日志
./build/acfly_square_flight_yaw --connect /dev/ttyUSB0 --baud 921600 --no-log

# 查看任意任务的全部可用参数
./build/acfly_square_flight_yaw --help
```

### 3. 遥控器实操流程（4 步）

1. **地面上电待命**：飞机放在平整空旷地面，**不要手动解锁**，遥控器拨在非 OFFBOARD 模式（如定点模式），先运行 C++ 程序。
2. **等待终端提示**：终端出现 `[STAGE] 进入阶段: WAIT | 等待遥控器切入 OFFBOARD` 以及 `[STATE] phase=WAIT ... odom=OK`，确认坐标数值稳定不乱跳。
3. **拨动遥控器切入 OFFBOARD**：程序检测到进入 `OFFBOARD` 且定位有效后，自动锁存初始参考航向、请求解锁并按顺序执行任务（起飞 → 走航线 → `AUTO.LAND` 自动降落上锁）。
4. **随时人工接管**：飞行过程中如发现任何异常，**直接将遥控器模式开关拨离 OFFBOARD**（或直接拨动遥控器任意摇杆切出任务模式），程序会在 20ms 内立刻停止下发一切指令并退出，**绝不和遥控器抢控**。

---

## 三、主控代码实战与航线模板

在 C++ 工程中，所有自定义任务都可以直接复用 `execute_flight_session()`（自动管理连接、CSV 日志、`Ctrl+C` 紧急降落与安全退出）和 `FlightActionRunner` 的原子动作函数。

### 1. 默认 1m × 1m 转向方框核心代码全貌

下面这段代码直接体现了 `acfly_missions.cpp` 中转向方框任务的完整写法（**4 段直飞全程使用 `0x0DF8` 原生锁航向，每个顶点用 `0x05F8` 闭环角速度原地转向 90°**）：

```cpp
#include "acfly_missions.hpp"

int my_square_yaw_mission(FlightActionRunner& flight) {
    // 1. 地面预热 0x0DC7，等待遥控器切入 OFFBOARD 并自动解锁
    if (auto st = flight.wait_offboard_and_arm(); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 2. 原地锁 XY 平滑起飞 1.0m，到位后自动锁存起飞原点 (0, 0, 0) 为全局相对系
    if (auto st = flight.takeoff(1.0, 30.0, true); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 3. 沿起飞坐标系飞 1m × 1m 向右顺时针方框（四边共用唯一原点，无累积漂移）
    //    直飞 fly_to_rel    -> 0x0DF8 飞控原生锁航向
    //    转向 rotate_at_rel -> 0x05F8 闭环角速度，到位瞬间自动补发 0x0DF8 锁新航向
    const double speed = 0.30;
    const double yaw_tol = 5.0;
    const double yaw_rate = 0.45;  // rad/s (≈ 25.8°/s)

    // 边 1：P0 -> P1(前1m)，到位后原地右转至 +90°
    if (auto st = flight.fly_to_rel(1.0,  0.0, 0.0, speed, 25.0, "边1"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(1.0,  0.0, 0.0,  90.0, yaw_tol, yaw_rate, 0.0, 15.0, "转向1"); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 边 2：P1 -> P2(前1m, 右1m)，到位后原地右转至 +180°
    if (auto st = flight.fly_to_rel(1.0, -1.0, 0.0, speed, 25.0, "边2"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(1.0, -1.0, 0.0, 180.0, yaw_tol, yaw_rate, 0.0, 15.0, "转向2"); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 边 3：P2 -> P3(右1m)，到位后原地右转至 +270°
    if (auto st = flight.fly_to_rel(0.0, -1.0, 0.0, speed, 25.0, "边3"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(0.0, -1.0, 0.0, 270.0, yaw_tol, yaw_rate, 0.0, 15.0, "转向3"); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 边 4：P3 -> 回到原点 P0(0, 0)，到位后原地右转回正初始航向 0°
    if (auto st = flight.fly_to_rel(0.0,  0.0, 0.0, speed, 25.0, "边4"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(0.0,  0.0, 0.0,   0.0, yaw_tol, yaw_rate, 0.0, 15.0, "转向4回正"); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 4. 切入 AUTO.LAND 自动降落并等待触地上锁
    return flight.land("请求 AUTO.LAND 原地降落", "已触地并自动上锁，任务完成");
}
```

### 2. 常见航线写法（直接替换上面第 3 步即可）

#### 模板 A：简单直线（起飞 1m → 前飞 1m → 悬停 2s → 降落）

```cpp
if (auto st = flight.fly_to_rel(1.0, 0.0, 0.0, 0.30, 25.0, "前飞1m"); st != ActionStatus::OK)
    return flight.finish_on_status(st);
if (auto st = flight.hover_rel(1.0, 0.0, 0.0, 2.0, "悬停2秒"); st != ActionStatus::OK)
    return flight.finish_on_status(st);
```

#### 模板 B：L 型折线（起飞 1m → 前飞 1m → 原地右转 90° → 沿新机头前飞 1m → 降落）

```cpp
// 边 1：沿初始机头向前 1m
if (auto st = flight.fly_to_rel(1.0, 0.0, 0.0, 0.30, 25.0, "第一段"); st != ActionStatus::OK)
    return flight.finish_on_status(st);
// 原地右转 90°（左转填 -90.0）
if (auto st = flight.rotate_at_rel(1.0, 0.0, 0.0, 90.0, 5.0, 0.45, 0.0, 15.0, "右转90度"); st != ActionStatus::OK)
    return flight.finish_on_status(st);
// 边 2：在起飞坐标系中“前1m、右1m”即沿新机头继续前飞 1m（left=-1.0 表示向右 1m）
if (auto st = flight.fly_to_rel(1.0, -1.0, 0.0, 0.30, 25.0, "第二段"); st != ActionStatus::OK)
    return flight.finish_on_status(st);
```

#### 模板 C：不转向平移方框（机头全程朝前，横移走方框）

```cpp
if (auto st = flight.fly_to_rel(1.0,  0.0, 0.0, 0.30, 25.0, "前飞1m"); st != ActionStatus::OK) return flight.finish_on_status(st);
if (auto st = flight.fly_to_rel(1.0, -1.0, 0.0, 0.30, 25.0, "右移1m"); st != ActionStatus::OK) return flight.finish_on_status(st);
if (auto st = flight.fly_to_rel(0.0, -1.0, 0.0, 0.30, 25.0, "后退1m"); st != ActionStatus::OK) return flight.finish_on_status(st);
if (auto st = flight.fly_to_rel(0.0,  0.0, 0.0, 0.30, 25.0, "回原点"); st != ActionStatus::OK) return flight.finish_on_status(st);
```

> **如何编译自己的新任务？**
> 1. 在 `example/` 新建一个 `.cpp` 文件（调用 `execute_flight_session(...)` 包装上面的任务函数）；
> 2. 在 `CMakeLists.txt` 末尾仿照 `acfly_square_flight_yaw` 加两行 `add_executable(...)` 和 `target_link_libraries(... PRIVATE acfly_flight_core)`；
> 3. 运行 `./build.sh` 即可生成新的可执行程序。

---

## 四、基础控制接口速查表

### 1. 底层控制与安全配置：`FlightControlConfig` / `SquareMissionParams`

| 参数字段 | 对应命令行选项 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- |
| `connect` | `--connect` | `"/dev/ttyS0"` | 串口路径或网络地址（如 `tcp:127.0.0.1:9010`） |
| `baud` | `--baud` | `921600` | 串口波特率 |
| `alt_m` | `--alt` | `1.0` | 目标相对起飞高度（m） |
| `side_m` | `--side` | `1.0` | 正方形边长（m） |
| `square_dir` | `--square-dir` | `"right"` | 方框绕行方向：`right`（顺时针右转）\| `left`（逆时针左转） |
| `speed_mps` | `--speed` | `0.30` | 水平飞往航点的最大速度（m/s），室内建议 `0.25 ~ 0.40` |
| `climb_speed_mps` | `--climb-speed` | `0.35` | 锁 XY 起飞爬升速度（m/s） |
| `max_yaw_rate_radps` | `--yaw-rate` | `0.45` | `0x05F8` 闭环原地转向最大角速度（**rad/s**，`0.45 ≈ 25.8°/s`） |
| `yaw_tol_deg` | `--yaw-tol` | `5.0` | 转向到位角度容差（度） |
| `final_turn` | `--no-final-turn` | `true` | 回到原点 P0 后是否执行第 4 次转向回正初始航向 |
| `pos_tol_m` | `--pos-tol` | `0.20` | 水平到达容差（m） |
| `alt_tol_m` | `--alt-tol` | `0.20` | 高度到达容差（m） |
| `arrive_vel_mps` | `--arrive-vel` | `0.20` | 到达判定最大三维融合速度（m/s） |
| `settle_s` | `--settle-sec` | `0.50` | 到位稳态确认持续时长（s） |
| `max_xy_drift_m` | `--max-xy-drift` | `0.80` | 水平偏线/漂移自动降落阈值（m，`<=0` 关闭） |
| `max_alt_m` | `--max-alt` | `2.50` | 室内高度软围栏上限（m），超限自动降落 |
| `max_radius_m` | `--max-radius` | `3.00` | 室内水平半径软围栏上限（m），超限自动降落 |
| `compensate_acfly_yaw` | `--cmd-frame` | `true` (`acfly-yaw-comp`) | 是否启用 ACFly 固定参考系 `R(-frame_yaw)` 逆补偿（实机必须开启） |
| `log_dir` / `enable_log` | `--log-dir` / `--no-log` | `"logs"` / `true` | CSV 飞行日志保存目录与开关 |

### 2. 飞行动作接口一览（`FlightActionRunner`）

| 接口方法 | 关键参数说明 | 功能说明 |
| :--- | :--- | :--- |
| `wait_offboard_and_arm()` | 无（可选启动提示） | 地面预发 `0x0DC7` 零速帧，等待切入 `OFFBOARD` + 定位有效后自动解锁，并锁存固定参考航向 `frame_yaw` |
| `takeoff(alt_m, timeout_s=30.0, latch_rel_frame=true)` | `alt_m`：相对地面起飞高度（m） | 原地锁 XY 平滑爬升至目标高度，双收敛到位后将 Home 正上方设为全局相对系原点 `(0, 0, 0)` |
| `fly_to_rel(forward, left, up, speed, timeout)` | 相对**起飞原点和初始机头**的坐标（m） | 沿 3D 平滑直线轨迹飞往指定全局相对点，全程发 `0x0DF8` 原生锁航向。**多段闭合航线不会累积漂移** |
| `rotate_at_rel(forward, left, up, yaw_offset_deg, yaw_tol, max_yaw_rate, ...)` | `yaw_offset_deg`：相对**起飞初始航向**的目标角（度，正=右转） | 在指定相对点原地锁点以 **`0x05F8` 闭环角速度**转向至目标角；4 项收敛稳定 `0.5s` 后自动补发 `0x0DF8` 锁死新航向 |
| `hover_rel(forward, left, up, duration_s)` | `duration_s`：悬停秒数 | 在指定相对点原地锁点悬停（`0x0DF8` 锁航向）；也有 `hover_home(alt_m, duration_s)` |
| `land(enter_msg, done_msg)` | 终端提示文案 | 锁点悬停并请求 `AUTO.LAND`，等待飞控触地并自动上锁（兼容 ACFly 上锁同帧切回 `0x60000`） |
| `finish_on_status(st)` | 前置动作返回的 `ActionStatus` | 统一收尾：`SAFE_LAND` 无缝转入 `land()` 安全降落；`ABORT` 立刻返回 `1` 不抢控 |
| `mav()` | 只读/查询 | 可读取当前 `pos_x / pos_y / pos_z`、`relative_alt_m()`、`yaw_rad`、`battery_voltage_v` 等遥测状态 |

> **使用小口诀**：
> - 每个动作调用后都统一写 `if (auto st = flight.xxx(...); st != ActionStatus::OK) return flight.finish_on_status(st);`，这样任何安全守卫触发都能自动无缝收尾。
> - `fly_to_rel()` 与 `rotate_at_rel()` 全部以**起飞原点与初始机头**为唯一基准，连续飞方框或绕多圈都不会累积误差。
> - 转向完成后底层已自动补发 `0x0DF8` 锁定新航向，后续直飞直接调用 `fly_to_rel()` 即可沿新机头方向前进。

---

## 五、内置核心安全保护说明

全部 **7 项保命级安全保护** 均封装在 `FlightActionRunner` 的 50Hz 主循环内部自动运行，业务任务代码无需手动编写：

| 保护项 | 触发条件 | 自动处理动作 |
| :--- | :--- | :--- |
| **飞手接管零抢控** | 飞行中遥控器切出 `OFFBOARD`，或飞控意外上锁 | 立刻停止下发一切指令，返回 `ABORT` 安全退出 |
| **地面意外解锁下压保护** | 地面 `WAIT` 待命期间检测到飞机意外解锁 | 立刻下发当前位置下方 `z + 0.25m` 压住飞机直至安全上锁，防止带桨窜起 |
| **心跳断流保护** | 超过 `2.0s` 未收到飞控 `HEARTBEAT` | 立即中止任务并退出 |
| **定位断流与单帧跳变保护** | 飞行中超过 `0.5s` 无位置/姿态流；或相邻帧位移突变 `> 0.5m` / 偏航突变 `> 45°` | 断流触发 `AUTO.LAND` 原地降落；严重跳变立刻 `ABORT` 交由人工接管 |
| **室内软电子围栏** | 相对高度 `> max_alt_m + 0.35m`，或距起飞点水平距离 `> max_radius_m + 0.35m` | 立刻无缝切入 `AUTO.LAND` 原地降落 |
| **水平漂移 / 航段偏线防抖** | 起飞/悬停/转向偏离锁点，或直飞偏离航段线段 `> 0.80m` 且持续 `0.3s` | 确认非传感器毛刺后立刻切入 `AUTO.LAND` 原地降落 |
| **阶段超时与 `Ctrl+C` 保护** | 起飞（30s）/ 航点（25s）/ 转向（15s）超时，或终端按 `Ctrl+C` / `SIGTERM` | 若飞机仍在解锁且处于 `OFFBOARD`，自动请求 `AUTO.LAND` 原地降落 |

---

## 六、必须了解的 4 个底层小常识（大白话版）

### 1. 方向正负怎么记？

- **接口参数（给你写代码用的）**：采用最符合直觉的 **前 / 左 / 上** 规则：
  - `forward > 0`：向前飞；`forward < 0`：向后退
  - `left > 0`：向左移；`left < 0`：向右移
  - `up > 0`：向上升；`up < 0`：向下降
- **转向角度（遵循飞控 NED 惯例）**：从飞机正上方往下看，**顺时针（向右转）为正 `+`**，**逆时针（向左转）为负 `-`**。
- **飞控底层日志（NED 坐标系）**：`x` 朝北、`y` 朝东、`z` 朝**下**（所以起飞 1m 时日志里的 `z` 会从 `0.0` 变成 `-1.0`，同时日志也单独记录了向上为正的 `rel_alt`）。

### 2. 为什么主要用 `0x0DC7`、`0x0DF8` 和 `0x05F8` 三种控制帧？

MAVLink 的 `SET_POSITION_TARGET_LOCAL_NED` 消息里有一个 `type_mask`（位掩码），用来告诉飞控「哪些字段生效、哪些忽略」：

- **地面待命预热 → `0x0DC7`**：纯零速帧，忽略偏航与偏航角速率，用于满足飞控切入 `OFFBOARD` 前的持续流要求。
- **起飞 / 直飞 / 悬停 / 降落前锁点 → `0x0DF8`**：只发目标位置 `(x, y, z)`，**同时忽略 `yaw` 和 `yaw_rate`**，把机头朝向完全交给 ACFly 飞控原生锁定，最稳不抖。
- **原地转向 → `0x05F8`**：锁死目标位置 `(x, y, z)` + **只发偏航角速度 `yaw_rate`**（忽略绝对 `yaw`），程序根据实测 `ATTITUDE.yaw` 做闭环 P 控制（`Kp=1.2`，带死区与 `0.12 rad/s` 最小爬行速度）；到位稳态确认的同一拍立即补发一帧 `0x0DF8` 锁死新航向。

### 3. 为什么起飞时要锁存 `frame_yaw` 做坐标逆补偿？

ACFly 飞控在 `MAV_FRAME_LOCAL_NED` 下收到位置指令时，内部会按初始参考航向将坐标旋转一次（`实际位置 = R(+frame_yaw) × 下发坐标`）。
如果不做补偿，飞机想沿机头向前飞却会斜着飞；如果在转向期间改用实时航向补偿，悬停点则会跟着机头画弧摆动。
因此底层只在任务启动瞬间锁存一次固定参考角 `frame_yaw = takeoff_yaw`，整次飞行下发位置前都统一乘以固定逆矩阵 `R(-frame_yaw)`，刚好把飞控内部旋转完全抵消。

### 4. 什么是「牵引绳平滑轨迹」与「严格多收敛到位」？

- **平滑轨迹 + 牵引绳（Leash = 0.35m）**：不会一口气把 1m 外的终点直接甩给飞控（否则飞机猛抬头急冲过冲），而是按 `0.30m/s`（加减速上限 `0.40m/s²`）像遛狗一样把参考点一步步往前推；如果机身落后参考点超过 `0.35m`，参考点会停下来等飞机跟上。
- **严格多收敛 + 迟滞防抖**：
  - 起飞与直飞航点：必须同时满足「水平误差 ≤ `0.20m` + 高度误差 ≤ `0.20m` + 飞控三维融合速度 ≤ `0.20m/s`（起飞 `0.25m/s`）」并**持续稳定 `0.50s`**；
  - 原地转向：必须同时满足「偏航误差 ≤ `5.0°` + 水平偏移 ≤ `0.25m` + 高度偏移 ≤ `0.25m` + 融合速度 ≤ `0.25m/s`」并**持续稳定 `0.50s`**，且退出计时采用放宽的迟滞阈值防止边界反复重置。

---

## 七、实飞前 6 项检查清单（Checklist）

每次通电起飞前，建议花 30 秒逐条核对（首次部署请先**拆桨**跑一遍 `./build/acfly_telemetry_check`）：

- [ ] **场地安全**：飞机周围半径至少 `2.5m`、上方至少 `2.5m` 无障碍物，人员站在安全距离外。
- [ ] **电池电量**：电压充足，避免低电触发飞控保护或起飞无力。
- [ ] **定位正常**：光流/视觉模块状态正常，`acfly_telemetry_check` 或 `[STATE] phase=WAIT` 打印的 `pos` 与 `yaw` 稳定不乱跳、频率 `>= 10Hz`。
- [ ] **串口通畅**：确认串口号（默认 `/dev/ttyS0`）权限正常，无其他进程占用同一串口。
- [ ] **上锁状态**：运行程序前确保飞机处于**上锁状态**且遥控器在**非 OFFBOARD 模式**（如定点模式），确认无误后再手动拨开关切入 `OFFBOARD`。
- [ ] **接管准备**：飞手全程手握遥控器，手指放在模式切换开关上；一旦航线异常，第一时间拨离 `OFFBOARD` 人工接管。

---

## 八、C++ 程序的飞行日志怎么看？

每次运行默认会在 `logs/` 目录下生成一份 CSV 文件（例如 `logs/square_flight_yaw_20261209_151000.csv`），可直接用表格工具或数据分析脚本打开，重点看以下几列：

| 列名 | 含义 | 排查重点 |
| :--- | :--- | :--- |
| `t_sec` | 任务运行时间戳（秒） | 查看起飞、每条边、每次转向的耗时 |
| `phase` | 当前执行阶段（`TAKEOFF / HOLD / WAYPOINT / ROTATE / LAND`） | 确认是在哪个阶段触发异常或切换 |
| `armed` / `custom_mode_hex` | 解锁状态（`0/1`）/ 飞控模式码（`0x60000`=OFFBOARD，`0x6040000`=AUTO.LAND） | 确认是否被飞手接管或成功切入自动降落 |
| `x / y / z`、`rel_alt` | 飞控回传的实际 NED 位置（m）及相对起飞点高度（向上为正，m） | 查看实际轨迹是否跑偏、掉高或漂移 |
| `tgt_x / tgt_y / tgt_z` | 程序下发的目标 NED 位置（m） | 核对下发轨迹参考点是否平滑、坐标是否正确 |
| `yaw_deg` / `tgt_yaw_deg` | 实际机头航向角 / 目标航向角（度；`0x0DF8` 直飞段目标偏航为空） | 排查转向方向、到位精度与是否存在过冲 |
| `vx / vy / vz` | 飞控融合速度（m/s，`vz` 向上为正） | 看起飞爬升和停稳收敛时速度是否平稳 |
| `bat_v` / `statustext` | 电池电压（V）/ 飞控回传文本消息 | 排查低电压告警或飞控内部拒控提示 |
