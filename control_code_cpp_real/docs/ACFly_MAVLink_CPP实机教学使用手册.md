# ACFly MAVLink C++ 实机控制使用说明

本代码基于 RK3566 通过串口直连 ACFly 飞控，实现室内自主飞行控制。

## 一、文件说明

`control_code_cpp_real` 目录：

| 文件 | 可修改的配置内容 | 何时修改 |
| :--- | :--- | :--- |
| `include/acfly_flight.hpp`<br>`src/acfly_flight.cpp` | 围栏、到位容差、轨迹加减速等默认控制配置 | 调默认参数时修改 |
| `include/acfly_missions.hpp`<br>`src/acfly_missions.cpp` | 无人机飞行航线与任务默认参数 | 改航线或新增任务时修改 |
| `src/main_controller.cpp` | 统一主控任务分发入口（`acfly_main`） | 新增任务名时修改 |

## 二、环境配置与运行

### 1. 硬件与依赖检查

1. 串口连接：将机载板串口接 ACFly 飞控对应串口，波特率与地面站串口配置保持一致。
2. 定位模块：室内飞行前确认光流或视觉定位输出正常。
   MicoVio 的安装正方向在机头左侧，光流朝向因厂商而异，可以先手飞定点模式确认定位稳定，再运行程序。
3. 串口权限与编译依赖：
```bash
sudo usermod -aG dialout "$USER"
sudo apt update
sudo apt install -y build-essential cmake ninja-build
```
4. 准备 MAVLink 2.0 头文件（`generated/mavlink/acfly/mavlink.h`）并编译：
```bash
cd ~/control_code_cpp_real
chmod +x build.sh
./build.sh
```

### 2. 启动程序

2.1：运行程序
进入 `control_code_cpp_real` 目录执行：

```bash
./build/acfly_square_flight_yaw
```

其余内置程序也可直接运行（或通过 `./build/acfly_main --task <任务名>` 调用）：

```bash
./build/acfly_telemetry_check       # 拆桨遥测诊断
./build/acfly_takeoff_land          # 自动起降
./build/acfly_forward_1m            # 前飞 1m 降落
./build/acfly_square_flight         # 1m × 1m 平移方框
```

2.2：临时调整参数
```bash
# 1. 修改起飞高度、航线长度、巡航速度
./build/acfly_square_flight_yaw --alt 1.0 --side 1.2 --speed 0.30

# 2. 更改串口和波特率
./build/acfly_square_flight_yaw --connect /dev/ttyUSB0 --baud 921600

# 3. 更改绕行方向或关闭最后一次回正转向
./build/acfly_square_flight_yaw --square-dir left --no-final-turn
```

### 3. 遥控器操作步骤

1. 飞机平放于空旷地面，保持上锁，遥控器切到定点模式，运行
```bash
./build/acfly_square_flight_yaw
```
2. 终端输出 `[STAGE] 进入阶段: WAIT | 等待遥控器切入 OFFBOARD` 和 `[STATE] phase=WAIT ... odom=OK`，确认坐标稳定、没有跳变。
3. 将遥控器模式开关切到 OFFBOARD。程序确认进入 OFFBOARD 且定位有效后，会自动请求解锁，并完成设定程序。
4. 飞行中发现异常，直接把模式开关拨离 OFFBOARD，或者拨动遥控器任意摇杆切出任务模式接管飞机。

## 三、任务编写示例

### 1. 矩形任务（1m × 1m 方框）

```cpp
#include "acfly_missions.hpp"

int my_square_yaw_mission(FlightActionRunner& flight) {
    // 地面预热，等待切入 OFFBOARD 并解锁
    if (auto st = flight.wait_offboard_and_arm(); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 原地锁 XY 起飞
    if (auto st = flight.takeoff(1.0, 30.0, true); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 沿起飞坐标系顺时针飞方框，回原点后回正航向
    const double speed = 0.30;
    const double yaw_tol = 5.0;
    const double yaw_rate = 0.45;

    if (auto st = flight.fly_to_rel(1.0,  0.0, 0.0, speed, 25.0, "边1"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(1.0,  0.0, 0.0,  90.0, yaw_tol, yaw_rate); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    if (auto st = flight.fly_to_rel(1.0, -1.0, 0.0, speed, 25.0, "边2"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(1.0, -1.0, 0.0, 180.0, yaw_tol, yaw_rate); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    if (auto st = flight.fly_to_rel(0.0, -1.0, 0.0, speed, 25.0, "边3"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(0.0, -1.0, 0.0, 270.0, yaw_tol, yaw_rate); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    if (auto st = flight.fly_to_rel(0.0,  0.0, 0.0, speed, 25.0, "边4"); st != ActionStatus::OK)
        return flight.finish_on_status(st);
    if (auto st = flight.rotate_at_rel(0.0,  0.0, 0.0,   0.0, yaw_tol, yaw_rate); st != ActionStatus::OK)
        return flight.finish_on_status(st);

    // 切入 AUTO.LAND 并等待触地上锁
    return flight.land();
}
```

### 2. 航线写法解释

起飞 1m
```cpp
flight.takeoff(1.0);
```
前进 1m
```cpp
flight.fly_to_rel(1.0, 0.0, 0.0, 0.30, 25.0);
```
起飞系下移动到指定点（以 `(1, -1)` 为例）
```cpp
flight.fly_to_rel(1.0, -1.0, 0.0, 0.30, 25.0);
```
悬停 2s
```cpp
flight.hover_rel(1.0, 0.0, 0.0, 2.0);
```
右转至相对初始航向 90°
```cpp
flight.rotate_at_rel(1.0, 0.0, 0.0, 90.0, 5.0, 0.45);
```

## 四、参数配置与控制接口

### 1. 可配置项（命令行参数与默认配置）

| 配置项 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `--connect` | `"/dev/ttyS0"` | 串口路径 |
| `--baud` | `921600` | 串口波特率 |
| `--alt` | `1.0` | 起飞相对高度（m） |
| `--side` | `1.0` | 航线长度（m） |
| `--speed` | `0.30` | 水平巡航速度上限（m/s） |
| `--climb-speed` | `0.35` | 起飞爬升速度（m/s） |
| `--yaw-rate` | `0.45` | 原地转向最大角速度（rad/s） |
| `--max-alt` | `2.50` | 室内高度上限（m） |
| `--max-radius` | `3.00` | 距起飞点水平半径上限（m） |
| `--pos-tol` / `--alt-tol` | `0.20` | 水平和高度到达容差（m） |
| `--yaw-tol` | `5.0` | 转向到位角度容差（度） |

### 2. 控制接口（`FlightActionRunner`）

| 方法 | 参数 | 说明 |
| :--- | :--- | :--- |
| `takeoff(alt_m, timeout_s=30.0, latch_rel_frame=true)` | 目标相对高度（m） | 锁 XY 平滑爬升至目标高度，到位后将此处设为起飞系原点 `(0, 0, 0)` |
| `fly_to_rel(forward, left, up, speed, timeout)` | 相对起飞原点移动到指定坐标（m） | 飞往起飞参考系下的目标点 |
| `rotate_at_rel(forward, left, up, yaw_offset_deg, yaw_tol, max_yaw_rate)` | 相对起飞初始航向的角度，正为右转 | 在指定点原地转到固定目标角（如 `90 / 180 / 270 / 0`） |
| `hover_rel(forward, left, up, duration_s)` | 悬停坐标（m）与时间（秒） | 在指定点原地悬停 |
| `land()` | 无 | 保持当前位置并请求 `AUTO.LAND`，等待触地自动上锁后返回 |
| `finish_on_status(st)` | 动作返回状态 `ActionStatus` | `SAFE_LAND` 时转入降落，`ABORT` 时直接退出 |
| `mav()` | 无 | 返回遥测对象，可读取当前位置、相对高度与航向角 |

## 五、保护机制

| 保护项 | 触发条件 | 执行动作 |
| :--- | :--- | :--- |
| 飞手接管检测 | 飞行中飞控退出 OFFBOARD 或意外上锁 | 立即停止下发指令并返回 `ABORT` 退出 |
| 心跳断流检测 | 超过 `2.0s` 未收到飞控信息 | 中止任务并退出 |
| 定位断流检测 | 飞行中超过 `0.5s` 未收到位置或姿态数据 | 请求切换 `AUTO.LAND` 原地降落 |
| 室内软围栏 | 相对高度超过 `max_alt_m + 0.35m`，或水平半径超过 `max_radius_m + 0.35m` | 请求切换 `AUTO.LAND` 原地降落 |
| 漂移与跳变保护 | 偏离锁点/航段 `> 0.80m` 持续 `0.3s`，或单帧位移 `> 0.5m` / 偏航 `> 45°` | 漂移触发 `AUTO.LAND` 原地降落，跳变返回 `ABORT` |
| 超时与中断保护 | 起飞（30s）、航点（25s）、转向（15s）超时，或终端按 `Ctrl+C` | 已解锁且仍在 OFFBOARD 时，自动请求 `AUTO.LAND` |

## 六、坐标系与控制逻辑说明

### 1. 方向定义

- `forward > 0` 向前，`left > 0` 向左（向右传负值），`up > 0` 向上。
- 转向角度沿用 NED 习惯：俯视顺时针（右转）为正，逆时针（左转）为负。

### 2. 控制帧掩码选择

`SET_POSITION_TARGET_LOCAL_NED` 在飞行阶段只使用两种 `type_mask`：

- `0x0DF8`：用于起飞、航点、悬停和降落前保持。只发目标位置 `(x, y, z)`，屏蔽 `yaw` 和 `yaw_rate`，航向交给飞控自行保持。
- `0x05F8`：用于原地转向。锁定位置 `(x, y, z)`，只发 `yaw_rate`，按实时姿态角做角速度闭环，转到位后切回 `0x0DF8` 锁住新航向。

### 3. 平滑轨迹与到达判定

航点移动时不直接把终点一次发给飞控，而是通过梯形加减速按巡航速度逐步推进参考点。如果机身落后参考点超过 `leash_m`（默认 `0.35m`），参考点暂停推进，等机身跟上后再继续，避免直接给终点造成过冲。

起飞、航点和转向阶段，均要求位置误差、高度误差（转向阶段含航向误差）和飞控融合速度同时满足容差，并保持 `settle_s`（默认 `0.5s`）后才判定到位。

## 七、飞行前检查

- 起飞点周围水平半径至少 `2.5m`、上方至少 `2.5m` 内无障碍物。
- 电池电压充足，避免飞行中触发低电保护或动力不足。
- 定位模块工作正常，待命界面打印的 `pos` 与 `yaw` 稳定，没有明显跳变。
- 串口设备与权限正常，没有其他进程占用同一串口。
- 运行程序前飞机处于上锁状态，遥控器不在 OFFBOARD 模式。
- 飞行过程中手持遥控器，出现异常直接切出 OFFBOARD 或拨动摇杆接管。

## 八、飞行日志说明

| 列名 | 含义 |
| :--- | :--- |
| `phase` | 当前阶段（`TAKEOFF / HOLD / WAYPOINT / ROTATE / LAND`） |
| `armed` / `custom_mode_hex` | 解锁状态与飞控模式码（`0x60000` 为 OFFBOARD，`0x6040000` 为 AUTO.LAND） |
| `x / y / z` | 飞控回传的实际 NED 位置（m） |
| `tgt_x / tgt_y / tgt_z` | 程序下发的目标 NED 位置（m） |
| `yaw_deg` / `tgt_yaw_deg` | 实际航向角与目标航向角（度） |
| `vx / vy / vz` | 飞控融合速度（m/s） |
