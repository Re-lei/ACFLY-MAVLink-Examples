# 正方形航线双任务 C++ 控制代码新手通俗详解

> 对应源码：
> - **控制任务 1（机头不转向平移）**：`include/acfly_square_flight.hpp` / `src/acfly_square_flight.cpp`
> - **控制任务 2（机头始终朝向航线方向）**：`include/acfly_square_flight_yaw.hpp` / `src/acfly_square_flight_yaw.cpp`
> - **基础依赖模块（底层控制器）**：`include/acfly_takeoff_land.hpp`

如果你已经读过 `acfly_takeoff_land_explain.md`，看懂这两份正方形航线 C++ 代码会非常轻松！
本文用**大白话 + 图解**带你搞懂：
1. 任务 1 和任务 2 飞出来的效果到底有什么区别？
2. 为什么这两份代码这么清爽、不用重写心跳和起降？（Header-Only + C++ 类继承搭积木）
3. 代码是怎么根据起飞时的机头朝向，算出“前/右/后/左 各 5 米”四个点的坐标？
4. 无人机怎么知道自己“已经飞到航点了”？
5. 任务 2 是怎么把“机头始终朝向航线方向”实现出来的？（`TYPE_MASK_POS_YAW`、`std::atan2`、先转向再直飞、`±180°` 防绕圈）

---

## 一、一句话对比：任务 1 和任务 2 有什么区别？

两条任务的**飞行路线完全一模一样**，都是：
**起飞 5 米 → 向前飞 5 米 → 向右飞 5 米 → 向后飞 5 米 → 向左飞 5 米（回到起飞点正上方）→ 自动降落**。

唯一区别在于**无人机飞的时候“机头（车头/镜头）”朝哪儿**：

| 对比维度 | 任务 1：`acfly_square_flight.exe` | 任务 2：`acfly_square_flight_yaw.exe` |
| :--- | :--- | :--- |
| **形象比喻** | 像**螃蟹横着走 / 倒着走**：机头一直死盯最初的方向，机身往前后左右平移 | 像**汽车沿路开**：每到拐角先转弯把车头对准下一条路，永远“车头朝前”直飞 |
| **适用场景** | 机载相机始终要拍同一个方向的目标（如始终盯着正面建筑） | 机载前视避障/巡检相机始终要看着前进方向 |
| **核心控制掩码 `type_mask`** | `0x0DF8`（只控 `x, y, z` 位置，**忽略**机头偏航 `yaw`） | `0x09F8`（同时控 `x, y, z` 位置 + **启用**机头偏航 `yaw`） |
| **每个拐角的动作** | 飞到拐点 → 稳机 1 秒 → 直接飞下一个点 | 飞到拐点 → **原地旋转机头对准下一条边** → 机头朝前直飞下一个点 |

### 俯视航线示意图（假设起飞时机头朝正北 `0°`）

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

---

## 二、先看架构：三份代码像“搭积木”一样层层复用

两份航线代码并没有把“连接、发 1 Hz 心跳、切模式、解锁、降落”又复制粘贴一遍，而是采用了 **Header-Only + C++ 类继承（搭积木）** 设计：

```mermaid
flowchart TD
    A["include/acfly_takeoff_land.hpp<br/>class AcflyMavlinkController（底座）<br/>负责：连接、1Hz心跳、切OFFBOARD、解锁、起飞、降落、纯位置推流"]
    B["include/acfly_square_flight.hpp<br/>class SquareFlightController（第 2 层）<br/>新增：读 ATTITUDE 机头角 + 算正方形航点 + 航点飞行与到达判定"]
    C["include/acfly_square_flight_yaw.hpp<br/>class HeadingSquareFlightController（第 3 层）<br/>新增：带 Yaw 的位置推流 + 原地转机头 + 锁定机头沿航线飞行"]

    A -->|"公有继承复用"| B
    B -->|"继续继承复用"| C
```

这样做有两大好处：
1. **代码极度清爽**：打开任务 1 或任务 2 的头文件时，看到的几乎全都是“航线飞行和机头转向”的新逻辑，不会被通信底层代码淹没；
2. **一改全生效**：以后如果通信协议或心跳逻辑需要调整，改一次底座，后面所有控制程序自动受益。

---

## 三、任务 1 源码逐块详解（`acfly_square_flight.hpp` & `acfly_square_flight.cpp`）

### 1. 代码结构地图

| 文件与代码块 | 所在行号 | 一句话作用 |
| :--- | :---: | :--- |
| `acfly_square_flight.hpp`：`class SquareFlightController` | L23 ~ L235 | 继承基础控制器，专门负责航线飞行 |
| ↳ `yaw_rad` (`std::optional<double>`) | L33 | 新增状态缓存：实时机头偏航角（弧度） |
| ↳ `poll_telemetry()` (`override`) | L36 ~ L102 | 重写遥测接收，**新增监听 `ATTITUDE`（30 号消息）**读取实时机头角 `yaw_rad` |
| ↳ `hold_position()` | L105 ~ L153 | 在某个点以 10 Hz 发位置指令悬停稳机，同时喂狗 |
| ↳ `fly_to_waypoint()` | L156 ~ L234 | 飞向单个目标航点，并判断是否稳稳到达 |
| `acfly_square_flight.hpp`：`build_square_waypoints()` | L239 ~ L271 | 根据起飞点 `(home_x, home_y)` 和初始机头角 `home_yaw`，算出“前/右/后/左”4 个点 |
| `acfly_square_flight.hpp`：`run_square_mission()` | L274 ~ L386 | 按顺序串起：起飞 5m → 稳机 → 依次飞完 4 段正方形 → 稳机 → 降落 |
| `acfly_square_flight.cpp`：`parse_args()` / `main()` | L63 ~ L138 | 命令行参数解析 + `Ctrl+C` 紧急降落安全兜底 |

### 2. 怎么把“前后左右 5 米”算成 NED 坐标？（`build_square_waypoints`）

新手最常犯的一个错是直接写死：`向前 = x + 5`、`向右 = y + 5`。
如果飞机出生时刚好面朝**正北（`yaw = 0°`）**，这样写没问题；但如果换了场景，飞机出生时面朝**正东（`yaw = +90°`）**，那么 `x + 5` 其实是往机身**左边**飞了！

为了让“前、右、后、左”**永远符合你肉眼看到的飞机朝向**，我们做了两步处理：
1. 在 `poll_telemetry()` 里额外监听飞控发来的 **`ATTITUDE`（30 号消息）**，拿到起飞前真实机头角度 `home_yaw`（单位：弧度）；
2. 用高中三角函数算出两个长度为 1 米的“方向箭头”（单位向量）：
   - **机头正前方箭头**：`(fwd_x, fwd_y) = (std::cos(home_yaw), std::sin(home_yaw))`
   - **机身正右方箭头**（机头顺时针转 90°）：`(right_x, right_y) = (-std::sin(home_yaw), std::cos(home_yaw))`

代入一个具体例子验证一下：假设 `home_yaw = 0°`（朝北），`side_m = 5.0`：
- `cos(0) = 1`, `sin(0) = 0` → 前方箭头 `(1, 0)`，右方箭头 `(0, 1)`
- **第 1 点（向前 5m）**：`home + 5 × (1, 0)` = `(home_x + 5, home_y)`
- **第 2 点（向右 5m）**：`p1 + 5 × (0, 1)` = `(home_x + 5, home_y + 5)`
- **第 3 点（向后 5m）**：`p2 - 5 × (1, 0)` = `(home_x, home_y + 5)`
- **第 4 点（向左 5m）**：直接填 `(home_x, home_y)`，保证零误差精准回到起飞点正上方！

### 3. 无人机怎么判断“我飞到目标点了”？（`fly_to_waypoint`）

在循环里，代码每 `0.1 秒`（10 Hz）做 3 件事：
1. 发一次目标点 `send_local_position_ned(target_x, target_y, target_z_ned)`（既引导飞控飞向目标，又喂狗防 2 秒超时）；
2. 用勾股定理 `std::hypot(target_x - pos_x, target_y - pos_y)` 算当前离目标还差几米；
3. **防抖到达判定**：不是一碰到目标边缘就立刻切下一点，而是要求**水平误差 ≤ `0.35 m` 且高度误差 ≤ `0.35 m` 连续保持 `0.8 秒`**，确认飞机刹住车、稳住了，才宣布“本段到达 ✓”！

---

## 四、任务 2 源码逐块详解（`acfly_square_flight_yaw.hpp` & `acfly_square_flight_yaw.cpp`）

任务 2 的航点坐标完全复用任务 1 的 `build_square_waypoints()`，但它巧妙地解决了**“怎么让机头始终朝向航线方向”**这件事。核心秘密只有下面 **4 个知识点**：

### 1. 代码结构地图

| 文件与代码块 | 所在行号 | 一句话作用 |
| :--- | :---: | :--- |
| `acfly_square_flight_yaw.hpp`：`wrap_pi()` / `angle_diff()` | L23 ~ L30 | 角度归一化到 `-180° ~ +180°` & 计算两个朝向之间的**最短旋转角** |
| `acfly_square_flight_yaw.hpp`：`TYPE_MASK_POS_YAW` | L34 ~ L41 | 关键开关 `0x09F8`：开启 `x, y, z` 位置 + **`yaw` 机头偏航角** |
| `acfly_square_flight_yaw.hpp`：`class HeadingSquareFlightController` | L47 ~ L307 | 继承自任务 1 的控制器，增加偏航控制能力 |
| ↳ `send_local_position_ned_yaw()` | L57 ~ L76 | 同时下发“目标位置 `(x,y,z)` + 目标机头朝向 `yaw`” |
| ↳ `hold_position_with_yaw()` | L79 ~ L129 | 保持指定位置和指定机头方向悬停 |
| ↳ `rotate_to_yaw()` | L132 ~ L214 | **核心动作 ①**：在拐点悬停不动，先把机头转对准下一段航线 |
| ↳ `fly_to_waypoint_with_yaw()` | L217 ~ L306 | **核心动作 ②**：机头锁定航线方向，直线飞往下一拐点 |
| `acfly_square_flight_yaw.hpp`：`run_heading_square_mission()` | L310 ~ L438 | 串联完整流程：起飞 → 每段“先原地转向，再机头朝前直飞” → 降落 |
| `acfly_square_flight_yaw.cpp`：`parse_args()` / `main()` | L65 ~ L148 | 额外支持 `--yaw-tol` 参数（默认 `8.0°`）+ `Ctrl+C` 紧急降落兜底 |

### 2. 秘密 ①：只改动 1 个二进制位，就唤醒了机头转向！

还记得 `SET_POSITION_TARGET_LOCAL_NED` 里的开关掩码 `type_mask`（**`0` = 启用，`1` = 忽略**）吗？
对比任务 1 和任务 2 的 `type_mask`：

| 参数位 | bit 11 (`yaw_rate`) | **bit 10 (`yaw` 偏航角)** | bit 9 (`force`) | bit 8~6 (加速度) | bit 5~3 (速度) | bit 2~0 (位置 `x,y,z`) | 十六进制值 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **任务 1（不转机头）** | `1` (忽略) | **`1` (忽略)** | `0` | `111` (忽略) | `111` (忽略) | `000` (启用) | `0x0DF8` |
| **任务 2（控制机头）** | `1` (忽略) | **`0` (启用！)** | `0` | `111` (忽略) | `111` (忽略) | `000` (启用) | **`0x09F8`** |

代码里直接用 MAVLink 头文件枚举常量拼出了 `constexpr uint16_t TYPE_MASK_POS_YAW`（不把 `POSITION_TARGET_TYPEMASK_YAW_IGNORE` 加进去），结果正好就是 `0x09F8`。从此飞控收到位置包时，就会同时把机头转到我们指定的 `yaw_rad` 角度！

### 3. 秘密 ②：一行公式 `std::atan2(dy, dx)` 自动算出航线方向

从起点 `(prev_x, prev_y)` 飞向终点 `(wx, wy)`，这段航线朝哪个方向？
在 NED 坐标系中（X=北对应 `0°`，Y=东对应 `+90°`）：

```cpp
const double leg_yaw = std::atan2(wy - prev_y, wx - prev_x);
```

代入 4 条边验算一下：
- 第 1 段向北飞（`dx = +5, dy = 0`） → `atan2(0, 5) = 0°`（正北）
- 第 2 段向东飞（`dx = 0, dy = +5`） → `atan2(5, 0) = +90°`（正东）
- 第 3 段向南飞（`dx = -5, dy = 0`） → `atan2(0, -5) = +180°`（正南）
- 第 4 段向西飞（`dx = 0, dy = -5`） → `atan2(-5, 0) = -90°`（正西）

### 4. 秘密 ③：为什么每段航线都设计成“先原地转向，再往前直飞”？

```mermaid
sequenceDiagram
    participant CPP as C++ 程序 (任务 2)
    participant FC as ACFly 飞控

    Note over CPP,FC: 到达某个拐点 (sx, sy) 后，准备飞下一段（方向 leg_yaw）
    loop 步骤 ①：rotate_to_yaw() 原地转向（10 Hz）
        CPP->>FC: 发送 当前拐点(sx, sy, -5.0) + 目标朝向 leg_yaw
        FC-->>CPP: 回传 ATTITUDE (当前机头 yaw_rad)
    end
    Note over CPP: 当 |机头误差| <= 8° 并稳定 0.5s，转向完成！

    loop 步骤 ②：fly_to_waypoint_with_yaw() 沿航线直飞（10 Hz）
        CPP->>FC: 发送 下一拐点(wx, wy, -5.0) + 锁定朝向 leg_yaw
        FC-->>CPP: 回传 LOCAL_POSITION_NED + ATTITUDE
    end
    Note over CPP: 当 距离目标 <= 0.35m 并稳定 0.8s，本段到达！
```

如果省略步骤 ①、一到拐点就同时改位置和改机头角，无人机会在还没转完 90° 的前 2~3 米里“斜着螃蟹走”，视觉上不像机头朝向航线。
加上 `rotate_to_yaw()` 原地把机头转到位之后，再出发直飞，整条正方形轨迹的每一米都是标准的**机头正对航线向前飞**！

### 5. 秘密 ④：`wrap_pi()` 和 `angle_diff()` 防止 ±180° 边界抽风

无人机飞到第 3 段向南飞时，机头角度正好在 `+180°` 和 `-180°` 的交界线上！
- 比如目标角度是 `+180°`，而传感器此刻测出来的真实角度是 `-179°`。
- 肉眼看，这两个角度只差 **1°**，明明已经对准了！
- 如果直接算 `std::fabs(180 - (-179))`，会得出 **359°**，程序就会误以为“还差一圈没转过来”而一直卡着等超时！
- `angle_diff(target, current)` 先相减再经过 `wrap_pi()`（`std::atan2(std::sin(a), std::cos(a))`），直接得出最短夹角 **1°**，彻底消灭跨 ±180° 跳变 Bug！

---

## 五、怎么编译运行这两个控制任务？

### 运行前准备（在 FlightSim 中）
1. 先编译工程：`.\control_code_cpp\build.ps1`；
2. 插上真实 ACFly 飞控（HIL/HTL 模式，波特率 `115200`）；
3. 打开 `FlightSim.exe`，选好场景和机型，**务必挂载/勾选 `Gps` 设备**；
4. 点击 **【开始仿真】** 进入 3D 场景（右上角 `FC Feedback` 出现 `[*]` 数据后即可运行程序）。

### 终端运行命令

```powershell
# ===== 控制任务 1：起飞 5m -> 前/右/后/左各 5m（机头不转向平移）-> 降落 =====
.\control_code_cpp\build\acfly_square_flight.exe

# ===== 控制任务 2：起飞 5m -> 前/右/后/左各 5m（机头始终朝向航线方向）-> 降落 =====
.\control_code_cpp\build\acfly_square_flight_yaw.exe
```

### 常用可选参数（不用改源码也能调参！）

```powershell
# 例如：把飞行高度改成 8 米，正方形边长改成 10 米
.\control_code_cpp\build\acfly_square_flight.exe --alt 8.0 --side 10.0

# 例如：任务 2 中把转向对准容差收紧到 5 度
.\control_code_cpp\build\acfly_square_flight_yaw.exe --alt 5.0 --side 5.0 --yaw-tol 5.0

# 直连真实飞控串口（示例 COM6）
.\control_code_cpp\build\acfly_square_flight_yaw.exe --connect COM6 --baud 115200
```

> **安全提示**：飞行过程中随时在终端按下 **`Ctrl + C`**，两个程序都会立即捕获中断并发送 `MAV_CMD_NAV_LAND` 自动原地降落，不用担心程序退出了飞机还挂在天上！

---

## 六、初学者小练手：想改成其他图形怎么改？

如果你想自己动手试着改一个**“飞三角形”**或**“飞长方形”**，只需要修改 `include/acfly_square_flight.hpp` 中 `build_square_waypoints()` 返回的航点列表，然后运行 `.\control_code_cpp\build.ps1` 重新编译即可！例如改成“长 10 米、宽 4 米的长方形”：
- 第 1 点：`home + 10.0 * fwd`
- 第 2 点：`p1 + 4.0 * right`
- 第 3 点：`p2 - 10.0 * fwd`
- 第 4 点：`home`

而在任务 2 里，因为每一段的机头方向都是通过 `std::atan2(wy - prev_y, wx - prev_x)` **自动算出来**的，不管你改成三角形、六边形还是任意折线航点，机头都会自动对准每一条新航线，完全不需要手动算角度！
