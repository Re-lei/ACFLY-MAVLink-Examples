# ACFly MAVLink Python 实机控制使用说明

本代码基于 RK3566 通过串口直连 ACFly 飞控，实现室内自主飞行控制。

## 一、文件说明

`control_code` 目录下共有 4 个文件：

| 文件 | 可修改的配置内容 | 何时修改 |
| :--- | :--- | :--- |
| `flight_config.yaml` | 串口、速度、围栏、到位容差、超时等常用配置 | 调参时修改 |
| `acfly_mission_demo.py` | 无人机飞行航线 | 改航线时修改 |


## 二、环境配置与运行

### 1. 硬件与依赖检查

1. 串口连接：将机载板串口接 ACFly 飞控对应串口，波特率与地面站串口配置保持一致。
2. 定位模块：室内飞行前确认光流或视觉定位输出正常。
   MicoVio 的安装正方向在机头左侧，光流朝向因厂商而异，可以先手飞定点模式确认定位稳定，再运行程序。
3. 安装Python 依赖：
```bash
pip3 install pymavlink pyserial
```

4.拉取acfly_mavlink源码
```bash
python3 acfly_mavlink.py
```
### 2. 启动程序
2.1：运行程序
进入 `control_code` 目录执行：

```bash
python3 acfly_mission_demo.py
```

2.2：临时调整参数
```bash
第一步：指定配置文件
python3 acfly_mission_demo.py --config my_config.yaml

第二步：临时修改配置
1.修改起飞高度、航线长度、巡航速度
python3 acfly_mission_demo.py --alt 1.0 --side 1.2 --speed 0.30

2.更改串口和波特率
python3 acfly_mission_demo.py --connect /dev/ttyUSB0 --baud 921600

```

### 3. 遥控器操作步骤

1. 飞机平放于空旷地面，保持上锁，遥控器切到定点模式，运行
```
python3 acfly_mission_demo.py
```
2. 终端输出 `[待命] 请切入 OFFBOARD | NED=(...)`，确认坐标稳定、没有跳变。
3. 将遥控器模式开关切到 OFFBOARD。程序确认进入 OFFBOARD 且定位有效后，会自动请求解锁，并完成设定程序。
4. 飞行中发现异常，直接把模式开关拨离 OFFBOARD，或者拨动遥控器任意摇杆切出任务模式接管飞机。

## 三、任务编写示例

### 1. 矩形任务（1m × 1m 方框）

```python
from acfly_flight_base import AcflyFlightController, load_flight_config

cfg = load_flight_config()
mission_cfg = cfg.get("mission") or {}
alt = float(mission_cfg.get("alt_m", 1.0))
side = float(mission_cfg.get("side_m", 1.0))

with AcflyFlightController.from_config(log_prefix="acfly_mission_demo") as drone:
    # 地面预热，等待切入 OFFBOARD 并解锁
    drone.wait_offboard_and_arm()

    # 原地锁 XY 起飞
    drone.takeoff(alt=alt)

    # 沿起飞坐标系顺时针飞方框，回原点后回正航向
    drone.fly_to(forward=side, left=0.0)
    drone.turn_to(90)

    drone.fly_to(forward=side, left=-side)
    drone.turn_to(180)

    drone.fly_to(forward=0.0, left=-side)
    drone.turn_to(270)

    drone.fly_to(forward=0.0, left=0.0)
    drone.turn_to(0)

    # 切入 AUTO.LAND 并等待触地上锁
    drone.land()
```

### 2. 航线写法解释

起飞1m
```python
drone.takeoff(alt=1.0)
```
前进1m
```python
drone.fly_to(forward=1.0)
```
slam系下移动到指定点（以(1,-1)为例）
```python
drone.fly_to(forward=1.0, left=-1.0)
```
悬停2s
```python
drone.hover(2.0)
```
右转90°
```python
drone.turn_by(90)
```



## 四、参数配置与控制接口

### 1. 可配置项（`flight_config.yaml`）

| 配置项 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `connection.connect` | `"/dev/ttyS0"` | 串口路径 |
| `connection.baud` | `921600` | 串口波特率 |
| `mission.alt_m` | `1.0` | 起飞相对高度（m） |
| `mission.side_m` | `1.0` |航线长度（m） |
| `speed.cruise_mps` | `0.30` | 水平巡航速度上限（m/s）|
| `speed.climb_mps` | `0.35` | 起飞爬升速度（m/s） |
| `speed.max_yaw_rate_radps` | `0.45` | 原地转向最大角速度（rad/s） |
| `safety.max_alt_m` | `2.50` | 室内高度上限（m）|
| `safety.max_radius_m` | `3.00` | 距起飞点水平半径上限（m）|
| `arrival.pos_tol_m` / `alt_tol_m` | `0.20` | 水平和高度到达容差（m） |
| `arrival.yaw_tol_deg` | `5.0` | 转向到位角度容差（度） |

### 2. 控制接口`AcflyFlightController` 

| 方法 | 参数 | 说明 |
| :--- | :--- | :--- |
| `takeoff(alt=1.0, climb_speed=None, timeout=None)` | 目标相对高度（m） | 锁 XY 平滑爬升至目标高度，到位后将此处设为起飞系原点 `(0, 0, 0)` |
| `fly_to(forward=0, left=0, up=0, speed=None, timeout=None)` | 相对起飞原点移动到指定坐标（m） | 飞往起飞参考系下的目标点 |
| `fly_relative(forward=0, left=0, up=0, speed=None, timeout=None)` | 相对当位置移动指定距离（m） | 按当前机头朝向移动一段距离 |
| `turn_to(yaw_offset_deg, max_yaw_rate=None, timeout=None)` | 相对起飞初始航向的角，正为右转 | 原地转到固定目标角（如 `90 / 180 / 270 / 0`） |
| `turn_by(delta_deg, max_yaw_rate=None, timeout=None)` | 相对当前机头的转角，正为右转） | 原地相对旋转指定角度 |
| `hover(duration_s)` | 悬停时间（秒） | 在当前锁定点原地悬停 |
| `land()` | 无 | 保持当前位置并请求 `AUTO.LAND`，等待触地自动上锁后返回 |
| `get_pose()` | 无 | 返回当前 `(x_ned, y_ned, 相对高度m, 当前航向度)` |


## 五、保护机制
| 保护项 | 触发条件 | 执行动作 |
| :--- | :--- | :--- |
| 飞手接管检测 | 飞行中飞控退出 OFFBOARD 或意外上锁 | 立即停止下发指令并抛出 `FlightAbortError` 退出 |
| 心跳断流检测 | 超过 `2.0s` 未收到飞控信息 | 中止任务并退出 |
| 定位断流检测 | 飞行中超过 `0.5s` 未收到位置或姿态数据 | 请求切换 `AUTO.LAND` 原地降落 |
| 室内软围栏 | 相对高度超过 `max_alt_m + 0.35m`，或水平半径超过 `max_radius_m + 0.35m` | 请求切换 `AUTO.LAND` 原地降落 |
| 超时与中断保护 | 起飞（30s）、航点（25s）、转向（15s）超时，或终端按 `Ctrl+C` | 已解锁且仍在 OFFBOARD 时，自动请求 `AUTO.LAND` |

## 六、坐标系与控制逻辑说明

### 1. 方向定义

- `forward > 0` 向前，`left > 0` 向左（向右传负值），`up > 0` 向上。
- 转向角度沿用 NED 习惯：俯视顺时针（右转）为正，逆时针（左转）为负。

### 2. 控制帧掩码选择

`SET_POSITION_TARGET_LOCAL_NED` 只使用两种 `type_mask`：

- `0x0DF8`：用于起飞、航点、悬停和降落前保持。只发目标位置 `(x, y, z)`，屏蔽 `yaw` 和 `yaw_rate`，航向交给飞控自行保持。
- `0x05F8`：用于原地转向。锁定位置 `(x, y, z)`，只发 `yaw_rate` ，按实时姿态角做角速度闭环，转到位后切回 `0x0DF8` 锁住新航向。

### 3. 平滑轨迹与到达判定

航点移动时不直接把终点一次发给飞控，而是通过梯形加减速按巡航速度逐步推进参考点。如果机身落后参考点超过 `leash_m`（默认 `0.35m`），参考点暂停推进，等机身跟上后再继续，避免直接给终点造成过冲。

起飞、航点和转向阶段，均要求位置误差、高度误差（转向阶段为航向误差）和飞控融合速度同时满足容差，并保持 `settle_s`（默认 `0.5s`）后才判定到位。

## 七、飞行前检查

- 起飞点周围水平半径至少 `2.5m`、上方至少 `2.5m` 内无障碍物。
- 电池电压充足，避免飞行中触发低电保护或动力不足。
- 定位模块工作正常，待命界面打印的 `NED` 坐标稳定，没有明显跳变。
- 串口设备与权限正常，没有其他进程占用同一串口。
- 运行脚本前飞机处于上锁状态，遥控器不在 OFFBOARD 模式。
- 飞行过程中手持遥控器，出现异常直接切出 OFFBOARD 或拨动摇杆接管。

## 八、飞行日志说明

每次运行默认在 `logs/` 下生成带时间戳的 CSV 文件（如 `logs/acfly_mission_demo_20261209_125500.csv`），排查问题时主要看以下字段：

| 列名 | 含义 | 
| :--- | :--- | 
| `phase` | 当前阶段（`WAIT / ARMING / TAKEOFF / WAYPOINT / TURN / HOVER / LAND / DONE`） |
| `armed` / `custom_mode` | 解锁状态与飞控模式码（`0x60000` 为 OFFBOARD，`0x6040000` 为 AUTO.LAND） | 
| `pos_x / pos_y / pos_z` | 飞控回传的实际 NED 位置（m） | 
| `tgt_x / tgt_y / tgt_z` | 程序下发的目标 NED 位置（m） | 
| `yaw_deg` / `tgt_yaw_deg` | 实际航向角与目标航向角（度） | 
| `vx / vy / vz` | 飞控融合速度（m/s） |
