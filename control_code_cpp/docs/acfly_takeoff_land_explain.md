# `acfly_takeoff_land` C++ 代码详解

对应源码：
- 核心控制器与任务逻辑（Header-Only）：`include/acfly_takeoff_land.hpp`
- 程序命令行入口：`src/acfly_takeoff_land.cpp`
- 底层通信链路封装：`include/mavlink_link.hpp` / `src/mavlink_link.cpp`

适用环境：ACFly 飞控、`FlightSim` 硬件在环（HITL）仿真软件、Windows C++17（CMake + Ninja + `g++` + MAVLink 2.0 C 头文件）。

## 一、HITL 仿真系统连接方式

整套仿真系统由三个部分组成：

```mermaid
flowchart LR
    CPP["C++ 程序<br/>(acfly_takeoff_land.exe)"]
    SIM["FlightSim 仿真软件<br/>(FlightSim.exe)"]
    FC["真实 ACFly 飞控硬件<br/>(USB 连接电脑)"]

    CPP <-->|"TCP 127.0.0.1:9010<br/>发送起飞/位置/降落指令<br/>接收高度/模式/状态"| SIM
    SIM <-->|"串口 115200 bps<br/>注入虚拟传感器数据<br/>读取 PWM 电机输出"| FC
```

- 真实 ACFly 飞控：运行真实飞控固件算法。
- FlightSim 仿真软件：一方面通过串口把虚拟的 GPS、陀螺仪和气压计数据发给飞控，并把飞控输出的电机油门映射到 3D 场景中的飞机运动；另一方面在本机开启 TCP 转发端口（默认 `9010`），让 C++ 程序可以像地面站一样与飞控收发 MAVLink 消息。
- C++ 程序：通过 MAVLink 2.0 协议发送切模式、解锁、起飞、位置保持和降落指令，也支持直接通过串口或 UDP 连接飞控。

## 二、核心概念说明

### 1. MAVLink 2.0 与 `MavlinkConnection`

MAVLink 是地面站、机载电脑与飞控之间的标准通信协议。本工程引入由 `acfly.xml` 生成的 `<acfly/mavlink.h>`（MAVLink 2.0 C 头文件，帧头 `MAVLINK_STX = 253`）。底层的 TCP、UDP、Windows 串口收发与字节流分包解析都封装在 `mavlink_link.hpp` 的 `MavlinkConnection` 类中，上层飞行控制代码直接调用它的发送和接收接口即可。

### 2. OFFBOARD 模式

遥控器手飞时飞控处于定点等人工模式（如 `ACFLY_MAIN_MODE_POSCTL = 3`）。要让 C++ 程序接管控制权，需要把飞控切到 `OFFBOARD`（外部控制）模式。在 ACFly 中，OFFBOARD 的主模式号为 `ACFLY_MAIN_MODE_OFFBOARD = 6`（十六进制状态码显示为 `0x60000`）。

### 3. 心跳包（HEARTBEAT）与看门狗（Watchdog）

- 心跳包（1 Hz）：后台线程 `_heartbeat_loop`（`std::thread`）每秒向飞控发送一次心跳，表明上位机在线；飞控也以 1 Hz 回复心跳，携带当前的解锁状态和飞行模式。
- 位置推流喂狗（10 Hz）：ACFly 在 OFFBOARD 模式下有 2 秒超时看门狗。如果连续超过 2 秒收不到外部位置或速度目标帧，飞控会退出外部控制或自动上锁。因此在起飞预热、爬升和悬停阶段，程序以 10 Hz（每 0.1 秒一次）持续发送目标位置，维持链路有效。

### 4. NED 坐标系与负高度

MAVLink 的 `LOCAL_NED` 坐标系定义如下：
- X 轴（North）：指向正北为正。
- Y 轴（East）：指向正东为正。
- Z 轴（Down）：指向地面（向下）为正。

因此地面 0 米对应 `z = 0.0`，空中 5 米对应 `z = -5.0`。代码中读取高度和下发高度时都会取负号：
- 读取高度：`alt_m = -static_cast<double>(p.z);`
- 下发高度：`const double target_z_ned = -std::fabs(target_alt);`

### 5. `COMMAND_LONG` 与 `COMMAND_ACK`

- `COMMAND_LONG`（消息号 76）：通用命令消息，切模式（176）、解锁（400）、起飞（22）、降落（21）都通过它发送，附带 7 个参数 `p1 ~ p7`。
- `COMMAND_ACK`（消息号 77）：飞控返回的命令回执，包含结果码（如 `0` 表示 `ACCEPTED`，`2` 表示 `DENIED`），对应文字定义在 `MAV_RESULT_TEXT` 中。

## 三、代码结构地图

工程采用 Header-Only 头文件加独立入口 `.cpp` 的结构，方便后续航线程序直接 `#include` 复用。

### 1. `include/acfly_takeoff_land.hpp`

| 代码块 | 所在行号 | 作用 |
| :--- | :---: | :--- |
| 模式常量与回执表 | L33 ~ L45 | 定义 `ACFLY_MAIN_MODE_POSCTL`、`ACFLY_MAIN_MODE_OFFBOARD` 和 `MAV_RESULT_TEXT` |
| `class AcflyMavlinkController` | L51 ~ L490 | 核心控制器类，封装底层连接、遥测、指令发送和降落等待 |
| 构造函数 / 析构函数 | L53 ~ L65 | 初始化连接参数与状态缓存；析构时自动关闭连接 |
| `connect()` / `close()` | L91 ~ L161 | 建立连接并启动后台 1 Hz 心跳线程；退出时唤醒并回收线程与端口 |
| `poll_telemetry()` | L163 ~ L223 | 接收并解码位置、高度、模式与 `STATUSTEXT` 告警（`virtual`，供子类扩展） |
| `send_command_long()` | L225 ~ L306 | 发送 `COMMAND_LONG` 并等待匹配的 `COMMAND_ACK` 回执 |
| `set_mode()` / `arm()` / `takeoff_command()` / `land_command()` | L308 ~ L375 | 切模式、解锁、起飞、降落 4 个快捷封装（内部调用 `send_command_long()`） |
| `send_local_position_ned()` | L377 ~ L400 | 发送目标坐标 `(x, y, z)` 并重置 OFFBOARD 看门狗 |
| `wait_landed()` | L402 ~ L450 | 监测下降高度与解锁状态，直到确认着陆上锁 |
| `_heartbeat_loop()` / `_update_from_heartbeat()` | L460 ~ L489 | 后台 1 Hz 心跳线程循环与心跳解码 |
| `run_takeoff_and_land(...)` | L493 ~ L577 | 按顺序串联切模式、解锁、起飞、悬停和降落流程 |

### 2. `src/acfly_takeoff_land.cpp`

| 代码块 | 所在行号 | 作用 |
| :--- | :---: | :--- |
| `Args` 与 `parse_args()` | L16 ~ L84 | 解析命令行参数（如 `--alt 5.0 --hover 5`） |
| `main()` | L86 ~ L132 | 初始化控制台与 `Ctrl+C` 处理，连接飞控、运行任务并在异常中断时降落清理 |

## 四、执行流程

运行 `.\build\acfly_takeoff_land.exe` 后的通信时序如下：

```mermaid
sequenceDiagram
    participant CPP as C++ 程序 (acfly_takeoff_land.exe)
    participant FC as ACFly 飞控 (经由 FlightSim)

    Note over CPP,FC: 准备阶段：建立连接
    CPP->>FC: 后台线程启动：每 1 秒发 1 次 HEARTBEAT
    FC-->>CPP: 回复飞控 HEARTBEAT（确认连通）
    FC-->>CPP: 读取 0.5s 遥测，记录起飞点 (home_x, home_y)

    Note over CPP,FC: 阶段 1~3：切模式、解锁与起飞
    CPP->>FC: 1. DO_SET_MODE (切入 OFFBOARD 模式)
    FC-->>CPP: 回执 ACCEPTED
    CPP->>FC: 2. ARM (解锁电机)
    FC-->>CPP: 回执 ACCEPTED
    CPP->>FC: 3. NAV_TAKEOFF (p7 = 5.0m)
    FC-->>CPP: 回执 ACCEPTED

    Note over CPP,FC: 阶段 4：预热(~5s) 与爬升至 5 米
    loop 每 0.1 秒循环一次 (10 Hz)，最多 40 秒
        CPP->>FC: SET_POSITION_TARGET_LOCAL_NED (home_x, home_y, -5.0)
        FC-->>CPP: 回传 LOCAL_POSITION_NED (当前高度 alt_m)
    end
    Note over CPP: 当 *alt >= 4.70m 时，判定到达目标高度

    Note over CPP,FC: 阶段 5：空中悬停 5 秒
    loop 每 0.1 秒循环一次 (10 Hz)，持续 hover_sec 秒
        CPP->>FC: 持续发送目标位置 (home_x, home_y, -5.0)
        FC-->>CPP: 回传实时高度与垂直速度
    end

    Note over CPP,FC: 阶段 6：自动降落与上锁
    CPP->>FC: 停止发位置点，发送 NAV_LAND (自动降落)
    FC-->>CPP: 回执 ACCEPTED，飞控接管下降
    loop 每 0.1 秒监测遥测，最多 45 秒
        FC-->>CPP: 高度归零，着陆后自动上锁 (armed=False)
    end
    Note over CPP: 确认着陆上锁，关闭线程与连接
```

各阶段关键点：

1. 锁存起飞点 `(home_x, home_y)`：连接后先调用 `poll_telemetry(0.5)` 读取当前水平位置。飞机初始位置不一定正好在 `(0, 0)`，以当前水平位置作为目标 `(home_x, home_y, -5.0)` 可以让飞机垂直上升，不会偏飞到坐标原点。
2. 切模式、解锁、起飞顺序：每发一条命令后等待 `0.2s`（`interruptible_sleep(0.2)`），给飞控内部状态机切换留出时间。
3. 预热阶段同步 10 Hz 推流：ACFly 收到起飞指令后会先怠速预热约 5 秒再上升。此时飞机高度仍为 `0.00 m`，循环中的 `send_local_position_ned` 必须已经以 10 Hz 运行，否则超过 2 秒会触发看门狗自动上锁。
4. 到达高度容差 `*alt >= target_alt - 0.30`：受传感器噪声与 PID 稳态误差影响，实际悬停高度通常在目标值附近小幅波动，留出 `0.30 m` 容差可以避免一直等待超时。
5. 着陆判定（`wait_landed`）：发降落指令满 3 秒后，若飞控自动上锁（`!armed`）且高度小于 `0.5 m` 即判定着陆；若高度持续小于 `0.18 m`、`|vz| < 0.12 m/s` 保持 6 秒且已上锁，也判定着陆完成。

## 五、关键实现细节

### 1. `type_mask = 0x0DF8`（二进制 `0000_1101_1111_1000`）

`SET_POSITION_TARGET_LOCAL_NED` 同时包含位置 `(x, y, z)`、速度 `(vx, vy, vz)`、加速度 `(afx, afy, afz)`、`yaw` 和 `yaw_rate` 字段，通过 16 位掩码 `type_mask` 指定哪些字段生效。掩码规则为 `0` 启用、`1` 忽略：

| 位号 | 控制项 | 填入值 | 含义 |
| :---: | :--- | :---: | :--- |
| bit 0, 1, 2 | 位置 `x, y, z` | `0, 0, 0` | 启用位置控制 |
| bit 3, 4, 5 | 速度 `vx, vy, vz` | `1, 1, 1` | 忽略 |
| bit 6, 7, 8 | 加速度 `afx, afy, afz` | `1, 1, 1` | 忽略 |
| bit 9 | 是否为力控制 (`FORCE`) | `0` | 否 |
| bit 10 | 偏航角 `yaw` | `1` | 忽略（保持当前机头朝向） |
| bit 11 | 偏航角速度 `yaw_rate` | `1` | 忽略 |

如果需要改为速度控制，将 bit 0~2 置为 `1`（忽略位置）、bit 3~5 置为 `0`（启用速度），对应的掩码为 `0x0DC7`。

### 2. 解锁状态位与 `std::optional<double>`

飞控在 `HEARTBEAT.base_mode` 中按位打包状态标志，第 7 位（`MAV_MODE_FLAG_SAFETY_ARMED = 128`）表示解锁状态，通过 `(hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0` 判断。

高度 `alt_m` 使用 C++17 的 `std::optional<double>` 存储，未收到位置包时为空（`!alt_m.has_value()`），避免将未初始化数据误判为地面 `0.0 m`。

### 3. 命令参数不使用 `NaN`

ACFly 飞控对 MAVLink 参数校验较严格，不接受 `NaN`（传 `NaN` 会导致命令被拒绝或无效），因此 `takeoff_command` 和 `land_command` 中的未使用参数统一填 `0.0`。

### 4. 心跳线程、条件变量与互斥锁

- `_heartbeat_loop`：独立后台 `std::thread`，主线程在等待回执或爬升时不影响 1 Hz 心跳发送。
- `_stop_cv`：使用 `_stop_cv.wait_for(..., 1000ms)` 休眠，调用 `close()` 时可以立刻唤醒并结束线程。
- `_lock` 与 `tx_mutex`：`_lock` 保护遥测状态读写，`MavlinkConnection` 内部的 `tx_mutex` 串行化多线程发送，避免 MAVLink 帧序列号和底层写入冲突。

### 5. `Ctrl+C` 中断保护

`mavlink_link.cpp` 通过 `SetConsoleCtrlHandler` 拦截控制台 `Ctrl+C` 并设置原子标志，在轮询和延时中抛出 `KeyboardInterrupt` 异常。`main()` 捕获后调用 `ctrl.land_command()` 请求原地降落，再调用 `ctrl.close()` 释放线程与端口。

## 六、运行与复用示例

### 1. 编译与运行

在 FlightSim 中连接飞控（HIL/HTL 模式，波特率 `115200`）、挂载 `Gps` 设备并点击“开始仿真”后，在终端运行：

```powershell
# 编译
.\control_code_cpp\build.ps1

# 默认运行：连接 127.0.0.1:9010，起飞 5 米，悬停 5 秒后降落
.\control_code_cpp\build\acfly_takeoff_land.exe

# 自定义起飞高度与悬停时间
.\control_code_cpp\build\acfly_takeoff_land.exe --alt 8.0 --hover 10

# 直连串口（示例 COM6）
.\control_code_cpp\build\acfly_takeoff_land.exe --connect COM6 --baud 115200
```

### 2. 在新任务中复用

`include/acfly_takeoff_land.hpp` 为 Header-Only 实现，新程序直接 `#include "acfly_takeoff_land.hpp"` 即可复用连接、心跳与遥测能力：

```cpp
#include "acfly_takeoff_land.hpp"

int main() {
    acfly::init_console_utf8();
    AcflyMavlinkController ctrl("tcp:127.0.0.1:9010");
    ctrl.connect();

    // 完成切模式、解锁与起飞悬停后，向正北（X 方向）飞 5 米
    double target_x = ctrl.pos_x + 5.0;
    double target_y = ctrl.pos_y;
    double target_z = -5.0;

    double t_end = acfly::now_sec() + 8.0;
    while (acfly::now_sec() < t_end) {
        ctrl.send_local_position_ned(target_x, target_y, target_z);
        ctrl.poll_telemetry(0.1);  // 保持 10 Hz 推流并更新遥测
    }

    ctrl.land_command();
    ctrl.wait_landed();
    ctrl.close();
    return 0;
}
```

在 `CMakeLists.txt` 末尾添加两行即可编译：

```cmake
add_executable(my_mission src/my_mission.cpp)
target_link_libraries(my_mission PRIVATE acfly_mavlink)
```

### 3. 常见报错排查

| 现象 / 报错信息 | 常见原因 | 解决方法 |
| :--- | :--- | :--- |
| `在 15 秒内未收到飞控心跳包` | FlightSim 未点击“开始仿真”，或飞控串口未连通 | 先进入 3D 仿真界面，检查右上角 `FC Feedback` 是否有 `[*]` 实时数据 |
| `起飞过程中飞控意外上锁` | 无定位信号（常见为未挂载 GPS） | 返回 FlightSim 配置页，为飞机挂载 `Gps` 设备后重新开始仿真 |
| `未找到 MAVLink 头文件` | 尚未生成 `acfly/mavlink.h` | 按 `docs/ACFly仿真环境配置-cpp.md` 第三节生成头文件 |
| 飞机上升后高度不对或反向飞行 | NED 坐标系 Z 轴向下为正 | 高度 5 米对应 `z = -5.0` |
