# ACFly MAVLink Python 实机控制使用说明

本文档说明基于 Python 与 MAVLink 2.0 协议控制 ACFly 飞控的程序结构、运行步骤、接口用法及调试注意事项，适用于 RK3566、树莓派等 Linux 机载端通过串口直连飞控的室内自主飞行开发。

## 一、目录与文件说明

`control_code` 目录下共 4 个文件，按功能分为通信层、基础控制层、任务脚本和配置文件：

| 文件 | 作用 | 修改频率 |
| :--- | :--- | :--- |
| `acfly_mavlink.py` | 封装 MAVLink 2.0 `acfly` 方言加载、串口通信、心跳发送、遥测解析和 CSV 日志写入 | 通常不改 |
| `acfly_flight_base.py` | 封装坐标系补偿、平滑轨迹规划、起飞/航点/转向/降落执行逻辑和基础安全保护 | 通常不改 |
| `flight_config.yaml` | 集中存放串口、速度、围栏、到位容差、超时等常用和进阶参数 | 调参时修改 |
| `acfly_mission_demo.py` | 主控任务脚本，通过调用基础层接口编排具体航线 | 改航线时修改 |

模块之间的调用关系如下：

```text
acfly_mission_demo.py        任务编排（读取 flight_config.yaml，顺序调用飞行接口）
         |
         v
acfly_flight_base.py         50Hz 控制循环、R(-frame_yaw) 坐标补偿、轨迹平滑、安全保护
         |
         v
acfly_mavlink.py             MAVLink 2.0 acfly 方言编解码、串口收发（/dev/ttyS0, 921600）
```

## 二、环境配置与运行

### 1. 硬件与依赖检查

1. 串口接线：机载端串口（默认 `/dev/ttyS0`）接 ACFly 飞控对应串口，波特率 `921600`，需与地面站中的串口配置一致。
2. 定位模块：室内飞行前先确认光流或视觉定位（如 MicoVio / SLAM）输出正常。注意 MicoVio 安装正方向位于机头左侧，不同厂商光流的安装朝向定义可能不一致，务必先手动飞定点模式确认定位稳定，再运行外部控制程序。
3. 安装 Python 依赖：

```bash
pip3 install pymavlink pyserial
```

`acfly_mavlink.py` 启动时会优先导入当前环境已安装的 `pymavlink.dialects.v20.acfly`。若环境缺少该方言，程序会自动查找本地 `acfly.xml` 并编译；若本地未找到源码，会自动从 `acfly-tech/mavlink-gbp-release`（分支 `acfly/release/humble/mavlink`）下载到当前目录的 `mavlink-gbp-release/` 下再编译。也可以直接执行一次以下命令单独检查或拉取协议源码：

```bash
python3 acfly_mavlink.py
```

### 2. 启动程序

进入 `control_code` 目录运行：

```bash
python3 acfly_mission_demo.py
```

默认参数来自同目录的 `flight_config.yaml`，也可以通过命令行参数临时覆盖：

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

参数生效优先级为：命令行参数 > `flight_config.yaml` > 代码默认值。

### 3. 遥控器操作步骤

1. 飞机平放于空旷地面，保持上锁状态，遥控器置于非 OFFBOARD 模式（如定点模式），运行 `acfly_mission_demo.py`。
2. 观察终端输出 `[待命] 请切入 OFFBOARD | NED=(...)`，确认定位坐标数值稳定，无明显跳变。
3. 拨动遥控器模式开关切入 OFFBOARD。程序检测到进入 OFFBOARD 且定位有效后，会自动请求解锁并依次执行起飞、航线飞行和自动降落上锁。
4. 飞行过程中若出现异常，直接将模式开关拨离 OFFBOARD，或拨动遥控器任意摇杆切出任务模式。程序会在 20ms 内检测到模式变化并停止发送控制指令，不会与遥控器争夺控制权。

## 三、任务编写示例

### 1. 默认任务（1m × 1m 方框）

`acfly_mission_demo.py` 中核心控制流程如下：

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

起飞 1m 后前飞 1m、右转 90°、再沿新机头方向前飞 1m 后降落：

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

日常调试主要涉及前几组参数，其余收敛容差、轨迹加减速与超时参数也在同一文件中分段列出，未安装 `PyYAML` 时程序会使用内置解析器读取，不依赖额外库。

| 配置项 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `connection.connect` | `"/dev/ttyS0"` | 串口路径或仿真地址（如 `tcp:127.0.0.1:9010`） |
| `connection.baud` | `921600` | 串口波特率 |
| `mission.alt_m` | `1.0` | 起飞相对高度（m） |
| `mission.side_m` | `1.0` | 方框边长或默认航段长度（m） |
| `speed.cruise_mps` | `0.30` | 水平巡航速度上限（m/s），室内建议 `0.25 ~ 0.45` |
| `speed.climb_mps` | `0.35` | 起飞爬升速度（m/s） |
| `speed.max_yaw_rate_radps` | `0.45` | 原地转向最大角速度（rad/s，约 `25.8°/s`） |
| `safety.max_alt_m` | `2.50` | 室内高度上限（m），超限触发自动降落 |
| `safety.max_radius_m` | `3.00` | 距起飞点水平半径上限（m），超限触发自动降落 |
| `arrival.pos_tol_m` / `alt_tol_m` | `0.20` / `0.20` | 水平和高度到达容差（m） |
| `arrival.yaw_tol_deg` | `5.0` | 转向到位角度容差（度） |
| `advanced.compensate_acfly_yaw` | `true` | 是否启用 ACFly 实机坐标逆补偿，实机保持 `true` |
| `logging.enabled` / `verbose` | `true` / `false` | 是否记录 CSV 日志 / 是否每秒打印终端进度 |

### 2. `AcflyFlightController` 常用接口

| 方法 | 参数 | 说明 |
| :--- | :--- | :--- |
| `from_config(config_path, overrides, log_prefix)` | 配置文件路径与覆盖字典 | 从 `flight_config.yaml` 创建控制器实例 |
| `wait_offboard_and_arm()` | 无 | 发送零速预热帧，等待进入 OFFBOARD 且定位有效后自动解锁，并锁存初始航向 |
| `takeoff(alt=1.0, climb_speed=None, timeout=None)` | 目标相对高度（m） | 锁 XY 平滑爬升至目标高度，完成后将当前点设为起飞坐标系原点 `(0, 0, 0)` |
| `fly_to(forward=0, left=0, up=0, speed=None, timeout=None)` | 相对起飞原点与初始机头的坐标（m） | 飞往固定参考系下的目标点，多段闭合航线使用该接口不会累积位移误差 |
| `fly_relative(forward=0, left=0, up=0, speed=None, timeout=None)` | 相对当前点与当前机头的增量（m） | 按当前机头朝向移动一段距离，适合连续折线任务 |
| `turn_to(yaw_offset_deg, max_yaw_rate=None, timeout=None)` | 相对起飞初始航向的角度（度，正为右转） | 原地转到固定目标角（如 `90 / 180 / 270 / 0`），多次转向不叠加角度误差 |
| `turn_by(delta_deg, max_yaw_rate=None, timeout=None)` | 相对当前机头的转角（度，正为右转） | 原地相对旋转指定角度 |
| `hover(duration_s)` | 悬停时间（秒） | 在当前锁定点原地悬停，期间保持 50Hz 控制帧与安全检测 |
| `land()` | 无 | 保持当前位置并请求 `AUTO.LAND`，等待触地自动上锁后返回 |
| `get_pose()` | 无 | 返回当前 `(x_ned, y_ned, 相对高度m, 当前航向度)` |

闭合航线（如方框、矩形返航）建议使用 `fly_to` 配合 `turn_to`，所有坐标和航向都以起飞点为基准，不会因单段误差叠加导致回不到原点；单步相对移动用 `fly_relative` 和 `turn_by` 即可。

## 五、保护机制

基础控制层 `acfly_flight_base.py` 在 50Hz 循环中持续执行以下检查，主控脚本不需要重复编写：

| 保护项 | 触发条件 | 执行动作 |
| :--- | :--- | :--- |
| 飞手接管检测 | 飞行中飞控退出 OFFBOARD 或意外上锁 | 立即停止下发指令并抛出 `FlightAbortError` 退出 |
| 心跳断流检测 | 超过 `2.0s` 未收到飞控心跳 | 中止任务并退出 |
| 定位断流检测 | 飞行中超过 `0.5s` 未收到位置或姿态数据 | 请求切换 `AUTO.LAND` 原地降落 |
| 室内软围栏 | 相对高度超过 `max_alt_m + 0.35m` 或水平半径超过 `max_radius_m + 0.35m` | 请求切换 `AUTO.LAND` 原地降落 |
| 超时与中断保护 | 起飞（30s）、航点（25s）、转向（15s）超时，或终端按下 `Ctrl+C` | 若处于已解锁且仍在 OFFBOARD 状态，自动请求 `AUTO.LAND` |

## 六、坐标系与控制逻辑说明

### 1. 方向定义

- 接口参数采用前、左、上约定：`forward > 0` 向前，`left > 0` 向左（向右传负值），`up > 0` 向上。
- 转向角度遵循 NED 习惯：俯视顺时针（向右转）为正，逆时针（向左转）为负。
- 飞控底层与 CSV 日志使用 NED 坐标系：`X` 向北、`Y` 向东、`Z` 向下，因此起飞 1m 时日志中的 `pos_z` 约为 `-1.0`。

### 2. 控制帧掩码选择

本工程在 `SET_POSITION_TARGET_LOCAL_NED` 中只使用两种 `type_mask`：

- `0x0DF8`（起飞、航点、悬停、降落前保持）：仅下发目标位置 `(x, y, z)`，同时屏蔽 `yaw` 和 `yaw_rate`，航向保持交由飞控内部处理，避免外部偏航指令与飞控冲突。
- `0x05F8`（原地转向）：锁定目标位置 `(x, y, z)`，仅下发 `yaw_rate` 并屏蔽绝对 `yaw`，结合实时姿态角做闭环角速度控制；转向收敛后立即切回 `0x0DF8` 锁住新航向。使用角速度闭环可以避开绝对偏航零偏问题，同时通过限速防止室内视觉定位因旋转过快丢帧。

### 3. 固定起飞航向坐标补偿

实机 ACFly 飞控在接收 `MAV_FRAME_LOCAL_NED` 位置指令时，内部会按初始航向做一次旋转映射（实际位置 `= R(+frame_yaw) * 下发坐标`）。若直接下发地球 NED 坐标，当开机朝向不为正北时航线会整体偏转。

程序在进入 OFFBOARD 启动任务时锁存一次 `frame_yaw = takeoff_yaw`，整次飞行下发水平坐标前统一乘以固定逆矩阵 `R(-frame_yaw)`。该角度在原地转向过程中保持不变，避免悬停目标点随实时偏航角摆动。

### 4. 平滑轨迹与到达判定

航点移动时不直接将终点坐标一次下发给飞控，而是通过梯形加减速生成器按设定巡航速度逐步推进参考点；当机身实际位置落后参考点超过 `leash_m`（默认 `0.35m`）时，参考点暂停推进等待机身跟上，减少起停过冲。

每个起飞、航点或转向阶段都要求位置误差、高度误差（或航向误差）以及飞控融合速度同时落入容差范围内，并持续保持 `settle_s`（默认 `0.5s`）才判定到位。

## 七、飞行前检查

- 确认起飞点周围水平半径至少 `2.5m`、上方高度至少 `2.5m` 内无障碍物。
- 检查电池电压，避免低电保护或动力不足。
- 确认定位模块工作正常，程序待命打印的 `NED` 坐标稳定。
- 确认串口号和权限正常，无其他进程同时占用同一串口。
- 运行脚本前确保飞机处于上锁状态且遥控器不在 OFFBOARD 模式。
- 飞行全程手持遥控器，出现异常立即切出 OFFBOARD 或拨动摇杆接管。

## 八、飞行日志说明

每次运行默认在 `logs/` 目录下生成带时间戳的 CSV 文件（如 `logs/acfly_mission_demo_20261209_125500.csv`），排查问题时主要关注以下字段：

| 列名 | 含义 | 用途 |
| :--- | :--- | :--- |
| `phase` | 当前阶段（`WAIT / ARMING / TAKEOFF / WAYPOINT / TURN / HOVER / LAND / DONE`） | 定位异常发生的阶段 |
| `armed` / `custom_mode` | 解锁状态与飞控模式码（`0x60000` 为 OFFBOARD，`0x6040000` 为 AUTO.LAND） | 检查是否发生人工接管或正常切入降落 |
| `pos_x / pos_y / pos_z` | 飞控回传的实际 NED 位置（m） | 对比实际轨迹与目标轨迹 |
| `tgt_x / tgt_y / tgt_z` | 程序下发的目标 NED 位置（m） | 核对目标点计算是否正常 |
| `yaw_deg` / `tgt_yaw_deg` | 实际航向角与目标航向角（度） | 排查转向方向、角速度和收敛情况 |
| `vx / vy / vz` | 飞控融合速度（m/s） | 检查起飞爬升与到位停稳时的速度收敛 |
