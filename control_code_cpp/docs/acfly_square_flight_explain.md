# 正方形航线双任务 C++ 代码详解

对应源码：
- 任务 1（锁定机头平移）：`include/acfly_square_flight.hpp` / `src/acfly_square_flight.cpp`
- 任务 2（机头朝向航线方向）：`include/acfly_square_flight_yaw.hpp` / `src/acfly_square_flight_yaw.cpp`
- 基础控制器依赖：`include/acfly_takeoff_land.hpp`

## 一、任务 1 与任务 2 的区别

两条任务的航线路径相同：起飞 5 米，依次向前、向右、向后、向左各飞 5 米回到起飞点正上方，最后自动降落。区别在于飞行过程中机头的朝向控制：

| 项目 | 任务 1：`acfly_square_flight.exe` | 任务 2：`acfly_square_flight_yaw.exe` |
| :--- | :--- | :--- |
| 飞行方式 | 机头始终保持起飞时的初始朝向，机身沿前后左右平移 | 到达拐点后先原地转向，使机头对准下一条边，再向前直飞 |
| 适用场景 | 机载相机需要始终朝向同一方向 | 前视避障或巡检相机需要始终朝向前进方向 |
| 控制掩码 `type_mask` | `0x0DF8`（只控 `x, y, z` 位置，忽略 `yaw`） | `0x09F8`（同时控 `x, y, z` 位置与偏航角 `yaw`） |
| 拐点动作 | 到达拐点，悬停稳机 1 秒后飞向下一点 | 到达拐点，先原地转向对准下一条边，再锁定航向直飞 |

俯视航线示意（假设起飞时机头朝正北 `0°`）：

```mermaid
flowchart LR
    P0["起飞/降落点 P0<br/>NED=(0, 0, -5)<br/>起飞 5m 后出发"]
    P1["拐点 P1（前 5m）<br/>NED=(+5, 0, -5)"]
    P2["拐点 P2（右 5m）<br/>NED=(+5, +5, -5)"]
    P3["拐点 P3（后 5m）<br/>NED=(0, +5, -5)"]

    P0 -->|"第1段：向前 5m<br/>任务1机头: 0°<br/>任务2机头: 0°(北)"| P1
    P1 -->|"第2段：向右 5m<br/>任务1机头: 0°<br/>任务2机头: +90°(东)"| P2
    P2 -->|"第3段：向后 5m<br/>任务1机头: 0°<br/>任务2机头: +180°(南)"| P3
    P3 -->|"第4段：向左 5m<br/>任务1机头: 0°<br/>任务2机头: -90°(西)"| P0
```

## 二、类继承与复用结构

两份航线代码通过 Header-Only 头文件和 C++ 公有继承逐层复用，不重复编写连接、1 Hz 心跳、切模式、解锁和降落逻辑：

```mermaid
flowchart TD
    A["include/acfly_takeoff_land.hpp<br/>class AcflyMavlinkController<br/>连接、1Hz 心跳、切 OFFBOARD、解锁、起飞、降落、纯位置推流"]
    B["include/acfly_square_flight.hpp<br/>class SquareFlightController<br/>新增：读取 ATTITUDE 偏航角、生成正方形航点、航点飞行与到达判定"]
    C["include/acfly_square_flight_yaw.hpp<br/>class HeadingSquareFlightController<br/>新增：带 Yaw 的位置推流、原地转向、锁航向沿航线飞行"]

    A -->|"公有继承"| B
    B -->|"公有继承"| C
```

## 三、任务 1 源码详解（`acfly_square_flight`）

### 1. 代码结构地图

| 文件与代码块 | 所在行号 | 作用 |
| :--- | :---: | :--- |
| `acfly_square_flight.hpp`：`class SquareFlightController` | L23 ~ L235 | 继承基础控制器，实现航点飞行 |
| `yaw_rad` (`std::optional<double>`) | L33 | 缓存实时机头偏航角（弧度） |
| `poll_telemetry()` (`override`) | L36 ~ L102 | 重写遥测接收，增加监听 `ATTITUDE`（30 号消息）读取 `yaw_rad` |
| `hold_position()` | L105 ~ L153 | 以 10 Hz 发送位置指令定点悬停并喂狗 |
| `fly_to_waypoint()` | L156 ~ L234 | 飞向单个目标航点并做防抖到达判定 |
| `build_square_waypoints()` | L239 ~ L271 | 根据起飞点 `(home_x, home_y)` 和初始航向 `home_yaw` 计算 4 个顶点坐标 |
| `run_square_mission()` | L274 ~ L386 | 串联起飞 5m、稳机、4 段正方形飞行、稳机与降落 |
| `acfly_square_flight.cpp`：`parse_args()` / `main()` | L63 ~ L138 | 命令行参数解析与 `Ctrl+C` 紧急降落处理 |

### 2. 按初始机头朝向计算航点（`build_square_waypoints`）

如果把航点直接写死为 `x + 5` 和 `y + 5`，只有在飞机初始朝正北（`yaw = 0°`）时才对应“前”和“右”；如果初始朝正东（`yaw = +90°`），`x + 5` 实际会往机身左侧飞。

为了让前、右、后、左始终相对起飞时的机头方向，程序先通过 `ATTITUDE`（30 号消息）读取起飞前偏航角 `home_yaw`（弧度），再算出两个单位方向向量：
- 机头正前方：`(fwd_x, fwd_y) = (std::cos(home_yaw), std::sin(home_yaw))`
- 机身正右方（顺时针 90°）：`(right_x, right_y) = (-std::sin(home_yaw), std::cos(home_yaw))`

以 `home_yaw = 0°`、`side_m = 5.0` 为例，前方向量为 `(1, 0)`，右方向量为 `(0, 1)`，4 个顶点坐标依次为：
- 第 1 点（向前 5m）：`home + 5 * (1, 0)` = `(home_x + 5, home_y)`
- 第 2 点（向右 5m）：`p1 + 5 * (0, 1)` = `(home_x + 5, home_y + 5)`
- 第 3 点（向后 5m）：`p2 - 5 * (1, 0)` = `(home_x, home_y + 5)`
- 第 4 点（向左 5m）：直接填 `(home_x, home_y)`，回到起飞点正上方。

### 3. 航点到达判定（`fly_to_waypoint`）

循环中每 `0.1 秒`（10 Hz）执行三步：
1. 发送 `send_local_position_ned(target_x, target_y, target_z_ned)` 引导飞机并重置看门狗；
2. 用 `std::hypot(target_x - pos_x, target_y - pos_y)` 计算剩余水平距离；
3. 要求水平误差 `<= 0.35 m` 且高度误差 `<= 0.35 m` 连续保持 `0.8 秒`，确认机身停稳后再切到下一段。

## 四、任务 2 源码详解（`acfly_square_flight_yaw`）

任务 2 复用任务 1 的 `build_square_waypoints()` 航点坐标，并增加偏航控制使机头始终对准当前航段方向。

### 1. 代码结构地图

| 文件与代码块 | 所在行号 | 作用 |
| :--- | :---: | :--- |
| `acfly_square_flight_yaw.hpp`：`wrap_pi()` / `angle_diff()` | L23 ~ L30 | 将角度归一化到 `-180° ~ +180°`，计算两个朝向的最短有符号角差 |
| `TYPE_MASK_POS_YAW` | L34 ~ L41 | 掩码 `0x09F8`：启用 `x, y, z` 位置和 `yaw` 偏航角 |
| `class HeadingSquareFlightController` | L47 ~ L307 | 继承自任务 1 控制器，扩展偏航控制方法 |
| `send_local_position_ned_yaw()` | L57 ~ L76 | 发送目标位置 `(x, y, z)` 与目标偏航角 `yaw` |
| `hold_position_with_yaw()` | L79 ~ L129 | 按指定位置和航向悬停 |
| `rotate_to_yaw()` | L132 ~ L214 | 在当前拐点悬停并原地转机头对准下一段航线 |
| `fly_to_waypoint_with_yaw()` | L217 ~ L306 | 锁定航段偏航角直飞下一拐点 |
| `run_heading_square_mission()` | L310 ~ L438 | 串联起飞、每段先转向再直飞与降落 |
| `acfly_square_flight_yaw.cpp`：`parse_args()` / `main()` | L65 ~ L148 | 增加 `--yaw-tol`（默认 `8.0°`）解析及 `Ctrl+C` 降落处理 |

### 2. `type_mask` 掩码变化（`0x0DF8` 与 `0x09F8`）

在 `SET_POSITION_TARGET_LOCAL_NED` 的 16 位掩码中，`0` 表示启用、`1` 表示忽略。任务 2 只把 bit 10（`yaw`）从 `1` 改为 `0`：

| 模式 | bit 11 (`yaw_rate`) | bit 10 (`yaw`) | bit 9 (`force`) | bit 8~6 (加速度) | bit 5~3 (速度) | bit 2~0 (位置 `x,y,z`) | 十六进制值 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 任务 1（锁定机头） | `1` (忽略) | `1` (忽略) | `0` | `111` (忽略) | `111` (忽略) | `000` (启用) | `0x0DF8` |
| 任务 2（控制机头） | `1` (忽略) | `0` (启用) | `0` | `111` (忽略) | `111` (忽略) | `000` (启用) | `0x09F8` |

代码用头文件中的位常量组合出 `constexpr uint16_t TYPE_MASK_POS_YAW`（不包含 `POSITION_TARGET_TYPEMASK_YAW_IGNORE`），值为 `0x09F8`。

### 3. 用 `std::atan2(dy, dx)` 计算每段航向

从上一拐点 `(prev_x, prev_y)` 飞向下一拐点 `(wx, wy)` 时，航段在 NED 坐标系中的偏航角为：

```cpp
const double leg_yaw = std::atan2(wy - prev_y, wx - prev_x);
```

对应 4 条边的角度：
- 向北（`dx = +5, dy = 0`）：`atan2(0, 5) = 0°`
- 向东（`dx = 0, dy = +5`）：`atan2(5, 0) = +90°`
- 向南（`dx = -5, dy = 0`）：`atan2(0, -5) = +180°`
- 向西（`dx = 0, dy = -5`）：`atan2(-5, 0) = -90°`

### 4. 先原地转向再直飞

```mermaid
sequenceDiagram
    participant CPP as C++ 程序 (任务 2)
    participant FC as ACFly 飞控

    Note over CPP,FC: 到达拐点 (sx, sy) 后，准备飞往下一段（方向 leg_yaw）
    loop 步骤 1：rotate_to_yaw() 原地转向（10 Hz）
        CPP->>FC: 发送 当前拐点(sx, sy, -5.0) + 目标朝向 leg_yaw
        FC-->>CPP: 回传 ATTITUDE (当前机头 yaw_rad)
    end
    Note over CPP: 当 |机头误差| <= 8° 并稳定 0.5s，转向完成

    loop 步骤 2：fly_to_waypoint_with_yaw() 沿航线直飞（10 Hz）
        CPP->>FC: 发送 下一拐点(wx, wy, -5.0) + 锁定朝向 leg_yaw
        FC-->>CPP: 回传 LOCAL_POSITION_NED + ATTITUDE
    end
    Note over CPP: 当距离目标 <= 0.35m 并稳定 0.8s，本段到达
```

如果到达拐点后同时改变目标位置和偏航角，飞机在刚起步的几米内会一边转弯一边侧移。拆成“先原地对准再直飞”两步后，每条边都能保持机头正对航线前进。

### 5. `wrap_pi()` 与 `angle_diff()` 处理 `±180°` 边界

第 3 段向南飞行时，机头角度位于 `+180°` 和 `-180°` 交界处。如果目标角为 `+180°` 而实测角为 `-179°`，两者实际只差 `1°`，直接相减取绝对值会得到 `359°`，导致程序一直等待超时。`angle_diff(target, current)` 先做差再用 `wrap_pi()`（`std::atan2(std::sin(a), std::cos(a))`）归一化，直接得出最短角差 `1°`。

## 五、编译与运行

1. 编译工程：`.\control_code_cpp\build.ps1`。
2. 连接真实 ACFly 飞控（HIL/HTL 模式，波特率 `115200`）。
3. 打开 `FlightSim.exe`，选好场景和机型，挂载 `Gps` 设备后点击“开始仿真”。
4. 在终端运行对应程序：

```powershell
# 任务 1：5m×5m 正方形航线（锁定机头）
.\control_code_cpp\build\acfly_square_flight.exe

# 任务 2：5m×5m 正方形航线（机头朝向前进方向）
.\control_code_cpp\build\acfly_square_flight_yaw.exe
```

常用命令行参数：

```powershell
# 自定义高度与边长
.\control_code_cpp\build\acfly_square_flight.exe --alt 8.0 --side 10.0

# 调整任务 2 的转向对准容差
.\control_code_cpp\build\acfly_square_flight_yaw.exe --alt 5.0 --side 5.0 --yaw-tol 5.0

# 直连串口（示例 COM6）
.\control_code_cpp\build\acfly_square_flight_yaw.exe --connect COM6 --baud 115200
```

飞行过程中在终端按 `Ctrl + C`，程序会捕获中断并发送 `MAV_CMD_NAV_LAND` 原地降落。

## 六、修改为其他航线图形

要改成三角形、长方形等其他航线，修改 `include/acfly_square_flight.hpp` 中 `build_square_waypoints()` 返回的航点列表，然后重新执行 `.\control_code_cpp\build.ps1` 编译即可。例如改为长 10 米、宽 4 米的长方形：
- 第 1 点：`home + 10.0 * fwd`
- 第 2 点：`p1 + 4.0 * right`
- 第 3 点：`p2 - 10.0 * fwd`
- 第 4 点：`home`

任务 2 每段的机头朝向由 `std::atan2(wy - prev_y, wx - prev_x)` 自动计算，修改航点列表后不需要手动计算各段偏航角。
