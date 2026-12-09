# ACFly MAVLink Python 实机控制使用说明

这套代码用于在 RK3566、树莓派等 Linux 机载端通过串口直连 ACFly 飞控，基于 Python 和 MAVLink 2.0 实现室内自主飞行控制。

## 一、目录与文件说明

`control_code` 目录下共有 4 个文件：

| 文件 | 作用 | 修改频率 |
| :--- | :--- | :--- |
| `acfly_mavlink.py` | MAVLink 2.0 `acfly` 方言加载、串口收发、心跳维护、遥测解码和 CSV 日志写入 | 通常不改 |
| `acfly_flight_base.py` | 坐标系逆补偿、平滑轨迹规划、起飞/航点/转向/降落执行逻辑和基础安全保护 | 通常不改 |
| `flight_config.yaml` | 串口、速度、围栏、到位容差、超时等常用和进阶参数配置 | 调参时修改 |
| `acfly_mission_demo.py` | 主控任务脚本，调用基础层接口编排航线 | 改航线时修改 |

调用关系：

```text
acfly_mission_demo.py        读取 flight_config.yaml，按顺序调用飞行接口
         |
         v
acfly_flight_base.py         50Hz 控制循环、R(-frame_yaw) 坐标补偿、轨迹平滑、安全保护
         |
         v
acfly_mavlink.py             MAVLink 2.0 acfly 方言编解码、串口收发（/dev/ttyS0, 921600）
```

## 二、环境配置与运行

### 1. 硬件与依赖检查

1. 串口连接：机载端串口（默认 `/dev/ttyS0`）接 ACFly 飞控对应串口，波特率 `921600`，与地面站串口配置保持一致。
2. 定位模块：室内飞行前确认光流或视觉定位（如 MicoVio / SLAM）输出正常。MicoVio 的安装正方向在机头左侧，光流朝向因厂商而异，先手飞定点模式确认定位稳定，再运行程序。
3. Python 依赖：

```bash
pip3 install pymavlink pyserial
```

`acfly_mavlink.py` 启动时优先导入环境中已有的 `pymavlink.dialects.v20.acfly`。找不到时会自动搜索本地 `acfly.xml` 并编译；如果本地没有源码，会自动从 `acfly-tech/mavlink-gbp-release`（分支 `acfly/release/humble/mavlink`）下载到当前目录的 `mavlink-gbp-release/` 下再编译。也可以先单独运行一次检查或拉取源码：

```bash
python3 acfly_mavlink.py
```

### 2. 启动程序

进入 `control_code` 目录执行：

```bash
python3 acfly_mission_demo.py
```

脚本默认读取同目录的 `flight_config.yaml`，需要临时改参数时可直接通过命令行覆盖：

```bash
# 指定配置文件
python3 acfly_mission_demo.py --config my_config.yaml

# 临时覆盖起飞高度、方框边长和巡航速度
python3 acfly_mission_demo.py --alt 1.0 --side 1.2 --speed 0.30

# 指定串口和波特率
python3 acfly_mission_demo.py --connect /dev/ttyUSB0 --baud 921600

# 开启每秒进度打印 / 关闭 CSV 日志
python3 acfly_mission_demo.py --verbose
python3 acfly_mission_demo.py --no-log
```

参数优先级：命令行参数 > `flight_config.yaml` > 代码默认值。

### 3. 遥控器操作步骤

1. 飞机平放于空旷地面，保持上锁，遥控器切到非 OFFBOARD 模式（如定点模式），再运行 `acfly_mission_demo.py`。
2. 看终端输出 `[待命] 请切入 OFFBOARD | NED=(...)`，确认坐标稳定、没有乱跳。
3. 将遥控器模式开关切到 OFFBOARD。程序确认进入 OFFBOARD 且定位有效后，会自动请求解锁，并按顺序起飞、执行航线、降落上锁。
4. 飞行中发现异常，直接把模式开关拨离 OFFBOARD，或者拨动遥控器任意摇杆切出任务模式。程序会在 20ms 内检测到模式变化并立即停止发指令。

## 三、任务编写示例

### 1. 默认任务（1m × 1m 方框）

默认 1m × 1m 方框任务的核心代码如下：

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

### 2. 其他航线写法参考

起飞后前飞 1m、悬停 2 秒并降落：

```python
drone.wait_offboard_and_arm()
drone.takeoff(alt=1.0)
drone.fly_to(forward=1.0)
drone.hover(2.0)
drone.land()
```

起飞 1m 后前飞 1m、右转 90°、沿新机头方向再前飞 1m 后降落：

```python
drone.wait_offboard_and_arm()
drone.takeoff(alt=1.0)
drone.fly_relative(forward=1.0)
drone.turn_by(90)
drone.fly_relative(forward=1.0)
drone.land()
```

不转向平移走方框（全程保持起飞时的机头朝向）：

```python
drone.wait_offboard_and_arm()
drone.takeoff(alt=1.0)
drone.fly_to(forward=1.0, left=0.0)
drone.fly_to(forward=1.0, left=-1.0)
drone.fly_to(forward=0.0, left=-1.0)
drone.fly_to(forward=0.0, left=0.0)
drone.land()
```

## 四、参数配置与控制接口

### 1. 常用配置项（`flight_config.yaml`）

下表列出常用配置项，其余收敛容差、轨迹加减速和超时参数也在同一文件内分组给出。环境未安装 `PyYAML` 时，程序会改用内置解析器读取。

| 配置项 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `connection.connect` | `"/dev/ttyS0"` | 串口路径或仿真地址（如 `tcp:127.0.0.1:9010`） |
| `connection.baud` | `921600` | 串口波特率 |
| `mission.alt_m` | `1.0` | 起飞相对高度（m） |
| `mission.side_m` | `1.0` | 方框边长或默认航段长度（m） |
| `speed.cruise_mps` | `0.30` | 水平巡航速度上限（m/s），室内建议 `0.25 ~ 0.45` |
| `speed.climb_mps` | `0.35` | 起飞爬升速度（m/s） |
| `speed.max_yaw_rate_radps` | `0.45` | 原地转向最大角速度（rad/s，约 `25.8°/s`） |
| `safety.max_alt_m` | `2.50` | 室内高度上限（m），超限自动降落 |
| `safety.max_radius_m` | `3.00` | 距起飞点水平半径上限（m），超限自动降落 |
| `arrival.pos_tol_m` / `alt_tol_m` | `0.20` / `0.20` | 水平和高度到达容差（m） |
| `arrival.yaw_tol_deg` | `5.0` | 转向到位角度容差（度） |
| `advanced.compensate_acfly_yaw` | `true` | 是否启用 ACFly 实机坐标逆补偿，实机保持 `true` |
| `logging.enabled` / `verbose` | `true` / `false` | 是否记录 CSV 日志 / 是否每秒打印终端进度 |

### 2. `AcflyFlightController` 常用接口

| 方法 | 参数 | 说明 |
| :--- | :--- | :--- |
| `from_config(config_path, overrides, log_prefix)` | 配置文件路径与覆盖字典 | 从 `flight_config.yaml` 创建控制器实例 |
| `wait_offboard_and_arm()` | 无 | 发零速预热帧，等待进入 OFFBOARD 且定位有效后自动解锁，并锁存初始航向 |
| `takeoff(alt=1.0, climb_speed=None, timeout=None)` | 目标相对高度（m） | 锁 XY 平滑爬升至目标高度，到位后将此处设为起飞系原点 `(0, 0, 0)` |
| `fly_to(forward=0, left=0, up=0, speed=None, timeout=None)` | 相对起飞原点与初始机头的坐标（m） | 飞往起飞参考系下的目标点，多段闭合航线不会累积位移误差 |
| `fly_relative(forward=0, left=0, up=0, speed=None, timeout=None)` | 相对当前点与当前机头的增量（m） | 按当前机头朝向移动一段距离，适合连续折线任务 |
| `turn_to(yaw_offset_deg, max_yaw_rate=None, timeout=None)` | 相对起飞初始航向的角度（度，正为右转） | 原地转到固定目标角（如 `90 / 180 / 270 / 0`），多次转向不叠加角度误差 |
| `turn_by(delta_deg, max_yaw_rate=None, timeout=None)` | 相对当前机头的转角（度，正为右转） | 原地相对旋转指定角度 |
| `hover(duration_s)` | 悬停时间（秒） | 在当前锁定点原地悬停，期间保持 50Hz 控制帧与安全检测 |
| `land()` | 无 | 保持当前位置并请求 `AUTO.LAND`，等待触地自动上锁后返回 |
| `get_pose()` | 无 | 返回当前 `(x_ned, y_ned, 相对高度m, 当前航向度)` |

闭合航线（方框、矩形返航等）建议用 `fly_to` 配 `turn_to`，坐标和航向都以起飞点为基准，不会因为单段误差叠加偏离原点；单步相对移动用 `fly_relative` 和 `turn_by`。

## 五、保护机制

`acfly_flight_base.py` 在 50Hz 循环中执行以下检查，主控脚本无需单独处理：

| 保护项 | 触发条件 | 执行动作 |
| :--- | :--- | :--- |
| 飞手接管检测 | 飞行中飞控退出 OFFBOARD 或意外上锁 | 立即停止下发指令并抛出 `FlightAbortError` 退出 |
| 心跳断流检测 | 超过 `2.0s` 未收到飞控心跳 | 中止任务并退出 |
| 定位断流检测 | 飞行中超过 `0.5s` 未收到位置或姿态数据 | 请求切换 `AUTO.LAND` 原地降落 |
| 室内软围栏 | 相对高度超过 `max_alt_m + 0.35m`，或水平半径超过 `max_radius_m + 0.35m` | 请求切换 `AUTO.LAND` 原地降落 |
| 超时与中断保护 | 起飞（30s）、航点（25s）、转向（15s）超时，或终端按 `Ctrl+C` | 已解锁且仍在 OFFBOARD 时，自动请求 `AUTO.LAND` |

## 六、坐标系与控制逻辑说明

### 1. 方向定义

- 接口参数按前、左、上定义：`forward > 0` 向前，`left > 0` 向左（向右传负值），`up > 0` 向上。
- 转向角度沿用 NED 习惯：俯视顺时针（右转）为正，逆时针（左转）为负。
- 飞控底层与 CSV 日志使用 NED 坐标系：`X` 向北、`Y` 向东、`Z` 向下，起飞 1m 时日志中的 `pos_z` 约为 `-1.0`。

### 2. 控制帧掩码选择

`SET_POSITION_TARGET_LOCAL_NED` 只使用两种 `type_mask`：

- `0x0DF8`：用于起飞、航点、悬停和降落前保持。只发目标位置 `(x, y, z)`，屏蔽 `yaw` 和 `yaw_rate`，航向交给飞控自行保持，避免外部偏航指令与飞控冲突。
- `0x05F8`：用于原地转向。锁定位置 `(x, y, z)`，只发 `yaw_rate` 并屏蔽绝对 `yaw`，按实时姿态角做角速度闭环，转到位后切回 `0x0DF8` 锁住新航向。用角速度闭环可以避开绝对偏航零偏问题，限速也能防止室内视觉定位因转得太快丢帧。

### 3. 固定起飞航向坐标补偿

实机 ACFly 接收 `MAV_FRAME_LOCAL_NED` 位置指令时，内部会按初始航向做一次旋转（实际位置 `= R(+frame_yaw) * 下发坐标`）。开机机头不朝正北时，直接发地球 NED 坐标会导致航线整体偏转。

程序进入 OFFBOARD 后锁存一次 `frame_yaw = takeoff_yaw`，整次飞行下发水平坐标前都乘以 `R(-frame_yaw)` 做逆补偿。这个角度在原地转向时不更新，否则悬停点会跟着实时偏航角摆动。

### 4. 平滑轨迹与到达判定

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

| 列名 | 含义 | 用途 |
| :--- | :--- | :--- |
| `phase` | 当前阶段（`WAIT / ARMING / TAKEOFF / WAYPOINT / TURN / HOVER / LAND / DONE`） | 定位异常发生的阶段 |
| `armed` / `custom_mode` | 解锁状态与飞控模式码（`0x60000` 为 OFFBOARD，`0x6040000` 为 AUTO.LAND） | 检查是否发生人工接管或正常切入降落 |
| `pos_x / pos_y / pos_z` | 飞控回传的实际 NED 位置（m） | 对比实际轨迹与目标轨迹 |
| `tgt_x / tgt_y / tgt_z` | 程序下发的目标 NED 位置（m） | 核对目标点计算是否正常 |
| `yaw_deg` / `tgt_yaw_deg` | 实际航向角与目标航向角（度） | 排查转向方向、角速度和收敛情况 |
| `vx / vy / vz` | 飞控融合速度（m/s） | 检查起飞爬升与到位停稳时的速度收敛 |
