# `acfly_takeoff_land` C++ 新手通俗代码详解

> 对应源码：
> - **核心控制器与任务实现（Header-Only）**：`include/acfly_takeoff_land.hpp`
> - **程序命令行入口**：`src/acfly_takeoff_land.cpp`
> - **底层通信链路封装**：`include/mavlink_link.hpp` / `src/mavlink_link.cpp`
>
> 适用环境：ACFLY 飞控 + `FlightSim` 硬件在环（HITL）仿真软件 + Windows C++17（CMake + Ninja + `g++` + MAVLink 2.0 C 头文件）

这份文档专门写给**刚接触无人机 C++ 二次开发 / MAVLink 的初学者**。我们不堆砌晦涩术语，用大白话带你从头到尾搞懂：
1. 电脑、仿真软件、真实飞控三者是怎么连起来的？
2. 无人机代码里最常见的 5 个核心概念是什么？
3. 这份“起飞 5 米再降落”的 C++ 代码，文件结构和每一步到底在干什么？
4. 代码里最让人犯迷糊的 5 个细节（负高度、二进制掩码、喂狗、多线程、Ctrl+C 保护）怎么理解？
5. 怎么编译运行，以及以后想写新的 C++ 控制任务（比如飞正方形、定点巡航）该怎么复用？

---

## 一、先看大局：这套 HITL 仿真系统是怎么工作的？

你可以把整个系统想象成**三个角色在通电话**：

```mermaid
flowchart LR
    CPP["你的 C++ 程序<br/>(acfly_takeoff_land.exe)<br/>【角色：自动飞行员】"]
    SIM["FlightSim 仿真软件<br/>(FlightSim.exe)<br/>【角色：3D虚拟世界 + 传话筒】"]
    FC["真实 ACFly 飞控硬件<br/>(插在电脑 USB 上)<br/>【角色：无人机大脑】"]

    CPP <-->|"TCP 127.0.0.1:9010<br/>发送起飞/位置/降落指令<br/>接收高度/模式/状态"| SIM
    SIM <-->|"串口 115200 bps<br/>注入虚拟传感器数据<br/>读取真实 PWM 电机输出"| FC
```

- **真实 ACFly 飞控**：它真的以为自己在天上飞！它运行着真实的飞控固件算法。
- **FlightSim 仿真软件**：
  1. 一边通过串口把“假装的 GPS、陀螺仪、气压计”喂给真实飞控，再把飞控算出来的电机油门变成 3D 画面里飞机的运动；
  2. 另一边在电脑本机开了个 **TCP 转发口（默认端口 `9010`）**，充当“传话筒”——你的 C++ 程序连上 `127.0.0.1:9010`，就能直接和真实飞控对话，就像地面站一样！
- **你的 C++ 程序**：代替你的双手拨动遥控器，用原生 MAVLink 2.0 协议发指令让飞控起飞、悬停、降落；同时也支持直接通过串口或 UDP 连接飞控。

---

## 二、读代码前，先搞懂这 5 个“无人机黑话”

只要明白下面 5 个概念，整份代码你看一眼就能懂八成！

### 1. 什么是 MAVLink 2.0（以及 `MavlinkConnection` 的作用）？
- **大白话**：MAVLink 就是**无人机界的普通话**。不管是地面站、仿真软件、机载电脑还是飞控，只要都说 MAVLink 协议，就能互相听懂“起飞”“降落”“我现在多高”。
- **C++ 中怎么用 MAVLink 2.0？**
  - 本工程引入由 `acfly.xml` 生成的 `<acfly/mavlink.h>`（MAVLink 2.0 C 头文件，帧头 `MAVLINK_STX = 253`）。
  - 底层 TCP / UDP / Windows 串口收发与字节流分包解析被统一封装在 `mavlink_link.hpp` 的 `MavlinkConnection` 类中，上层飞行控制代码无需关心套接字或串口细节。

### 2. 什么是 OFFBOARD 模式？
- **大白话**：平时飞无人机，是由遥控器控制（比如定点模式 `ACFLY_MAIN_MODE_POSCTL = 3`）。如果想让 **C++ 程序 / 机载电脑** 接管控制权，就必须把飞控切到 **OFFBOARD（外部控制）模式**。
- 在 ACFly 里，OFFBOARD 模式的主模式号是 `ACFLY_MAIN_MODE_OFFBOARD = 6`（对应的十六进制状态码显示为 `0x60000`）。

### 3. 什么是“心跳包（HEARTBEAT）”和“喂狗（看门狗 Watchdog）”？
这两个词听起来很玄乎，其实都是**安全防失联机制**：
- **心跳包（每秒 1 次，1 Hz）**：就像打电话时你每隔 1 秒说一句“喂，我还在”，飞控每隔 1 秒也回你一句“我也在，我现在已解锁/未解锁、处于什么模式”。
  - 代码里专门开了一个**后台线程 `_heartbeat_loop`**（`std::thread`），在后台默默每秒给飞控发一次心跳。
- **看门狗 & 喂狗（每秒 10 次，10 Hz）**：
  - 为了防止上位机卡死或断线后飞机失控，ACFly 在 OFFBOARD 模式下装了一个 **2 秒倒计时“看门狗”**：只要连续超过 2 秒收不到外部发来的位置/速度目标指令，飞控就会认为“电脑挂了”，立刻退出外部控制甚至自动上锁！
  - 所以在预热、爬升和悬停期间，代码必须**不停地循环发送目标位置**（每 0.1 秒发一次，即 10 Hz），每次发指令就会把 2 秒倒计时重置，这个动作行话叫**“喂狗”**。

### 4. 什么是 NED 坐标系？为什么起飞 5 米要传 `-5.0`？（头号新手坑！）
平时生活中，我们习惯说“往上飞 5 米就是 `+5`”。但在航空和 MAVLink 的 `LOCAL_NED` 坐标系里：
- **N (North)** = X 轴：指向**正北**为正
- **E (East)** = Y 轴：指向**正东**为正
- **D (Down)** = Z 轴：指向**地面（向下）**为正！

所以记住这个铁律：
- 地面高度 0 米 → `z = 0.0`
- **天上 5 米高** → **`z = -5.0`**（因为是在向下方向的反方向！）

正因如此，代码里反复出现取负号的操作：
- 读飞控高度时：`alt_m = -static_cast<double>(p.z);`（把飞控的 `-5.0` 变回人类习惯的 `+5.0` 米）
- 给飞控发目标高度时：`const double target_z_ned = -std::fabs(target_alt);`（把人类的 `+5.0` 米变回飞控要的 `-5.0`）

### 5. 什么是 `COMMAND_LONG` 和 `COMMAND_ACK`？
- **`COMMAND_LONG`（消息号 76）**：相当于一张**“万能指令申请表”**。不管你是想切模式（编号 176）、解锁（编号 400）、起飞（编号 22）还是降落（编号 21），都是填这张表发给飞控，表里固定有 7 个参数栏 `p1 ~ p7`。
- **`COMMAND_ACK`（消息号 77）**：相当于飞控盖章寄回来的**“回执单”**。里面带一个结果码，比如 `0` 表示 `ACCEPTED (已接受)`，`2` 表示 `DENIED (拒绝)`，翻译表定义在 `MAV_RESULT_TEXT` 中。

---

## 三、整份代码的结构地图（Header-Only + 入口 `.cpp`）

为了既能独立编译运行、又能被后续航线程序直接 `#include` 复用，工程采用 **Header-Only 头文件 + 独立入口 `.cpp`** 的组织方式：

### 1. `include/acfly_takeoff_land.hpp`（核心控制器与任务函数）

| 代码块 | 所在行号 | 一句话作用 |
| :--- | :---: | :--- |
| 顶部模式常量与回执表 | L33 ~ L45 | 定义 `ACFLY_MAIN_MODE_POSCTL`、`ACFLY_MAIN_MODE_OFFBOARD` 和 `MAV_RESULT_TEXT` |
| `class AcflyMavlinkController` | L51 ~ L490 | **核心控制器类**（工具箱）：把底层通信封装成一个个好用的方法 |
| ↳ 构造函数 / 析构函数 | L53 ~ L65 | 初始化连接参数、状态缓存（高度/位置/解锁状态）；析构时自动安全关闭连接 |
| ↳ `connect()` / `close()` | L91 ~ L161 | 建立连接、启动后台 1 Hz 心跳线程 / 程序结束时唤醒并回收线程与端口 |
| ↳ `poll_telemetry()` | L163 ~ L223 | 拆快递函数：持续读取飞控发来的位置、高度、模式和文字告警（`virtual` 供子类扩展） |
| ↳ `send_command_long()` | L225 ~ L306 | 填表发指令并等待飞控回执 (`COMMAND_ACK`) 的通用函数 |
| ↳ `set_mode()` / `arm()` / `takeoff_command()` / `land_command()` | L308 ~ L375 | 切模式、解锁、起飞、降落 4 个快捷指令方法（内部都调用 `send_command_long()`） |
| ↳ `send_local_position_ned()` | L377 ~ L400 | 发送目标坐标 `(x, y, z)`，同时完成 OFFBOARD 喂狗 |
| ↳ `wait_landed()` | L402 ~ L450 | 盯着飞机慢慢下降，直到确认落地且自动上锁 |
| ↳ `_heartbeat_loop()` / `_update_from_heartbeat()` | L460 ~ L489 | 保护成员函数：后台 1 Hz 心跳循环与飞控心跳解码 |
| `run_takeoff_and_land(...)` | L493 ~ L577 | **任务编排函数**：按顺序串起“切模式 → 解锁 → 起飞 → 悬停 → 降落” |

### 2. `src/acfly_takeoff_land.cpp`（命令行总入口）

| 代码块 | 所在行号 | 一句话作用 |
| :--- | :---: | :--- |
| `Args` 与 `parse_args()` | L16 ~ L84 | 解析终端输入的命令行参数（如 `--alt 5.0 --hover 5`） |
| `main()` | L86 ~ L132 | **总入口**：初始化控制台与 `Ctrl+C` 处理器、连接飞控、执行任务、紧急降落兜底、最后清理资源 |

---

## 四、一步步跟着无人机飞一遍（完整执行流程）

当你运行 `.\build\acfly_takeoff_land.exe` 时，程序按下面这张时序图一步步执行：

```mermaid
sequenceDiagram
    participant CPP as C++ 程序 (acfly_takeoff_land.exe)
    participant FC as ACFly 飞控 (经由 FlightSim)

    Note over CPP,FC: 【准备阶段】建立连接
    CPP->>FC: 后台线程启动：每 1 秒发 1 次 HEARTBEAT
    FC-->>CPP: 回复飞控 HEARTBEAT（确认连通）
    FC-->>CPP: 读取 0.5s 遥测，记下起飞点 (home_x, home_y)

    Note over CPP,FC: 【阶段 1~3】下达起飞三连击
    CPP->>FC: ① DO_SET_MODE (切入 OFFBOARD 模式)
    FC-->>CPP: 回执 ACCEPTED
    CPP->>FC: ② ARM (解锁电机)
    FC-->>CPP: 回执 ACCEPTED
    CPP->>FC: ③ NAV_TAKEOFF (p7 = 5.0m)
    FC-->>CPP: 回执 ACCEPTED

    Note over CPP,FC: 【阶段 4】预热(~5s) + 爬升至 5 米
    loop 每 0.1 秒循环一次 (10 Hz)，最多 40 秒
        CPP->>FC: SET_POSITION_TARGET_LOCAL_NED (home_x, home_y, -5.0)
        FC-->>CPP: 回传 LOCAL_POSITION_NED (当前高度 alt_m)
    end
    Note over CPP: 当 *alt >= 4.70m 时，判定已到达目标高度！

    Note over CPP,FC: 【阶段 5】空中悬停 5 秒
    loop 每 0.1 秒循环一次 (10 Hz)，持续 hover_sec 秒
        CPP->>FC: 持续发送目标位置 (home_x, home_y, -5.0) 稳住机身
        FC-->>CPP: 回传实时高度与垂直速度
    end

    Note over CPP,FC: 【阶段 6】自动降落与上锁
    CPP->>FC: 停止发位置点，发送 NAV_LAND (自动降落)
    FC-->>CPP: 回执 ACCEPTED，飞控接管平稳下降
    loop 每 0.1 秒监测遥测，最多 45 秒
        FC-->>CPP: 高度逐渐归零，着陆后自动上锁 (armed=False)
    end
    Note over CPP: 确认安全着陆，关闭线程和连接，任务圆满完成！
```

### 各阶段重点解读：

1. **连接并记住“家”在哪（`connect` + `home_x, home_y`）**
   - 刚连上飞控时，代码故意先调用了 `poll_telemetry(0.5)`，读了半秒钟的位置数据。
   - 为什么？因为无人机起飞前的位置不一定刚好是 `(0, 0)`！先记下当前水平坐标 `(home_x, home_y)`，后面发悬停点 `(home_x, home_y, -5.0)` 时，飞机就会**垂直往上飞**，不会起飞后莫名其妙斜着往原点冲！
2. **为什么要“先切模式 → 再解锁 → 再发起飞”？**
   - 这是 ACFly 实测验证过的标准安全顺序。每发一条命令后还通过 `interruptible_sleep(0.2)` 等 0.2 秒，给飞控内部状态机一点反应时间。
3. **爬升阶段为什么有“约 5 秒预热”？**
   - ACFly 收到起飞指令后，不会一瞬间把油门拉满，而是先让电机怠速旋转预热约 5 秒再平缓上升。
   - **关键细节**：哪怕在预热阶段飞机高度还是 `0.00 m`，循环里的 `send_local_position_ned` 也必须已经以 10 Hz 跑起来喂狗，否则还没等 5 秒预热完，2 秒看门狗就触发自动上锁了！
4. **到达判定为什么写 `*alt >= target_alt - 0.30`？**
   - 现实或高保真仿真中，因为气压/GPS 噪声和 PID 控制微调，让飞控停在 5.0 米时，实际高度可能稳定在 `4.92 m` 或 `4.85 m`，不一定严格等于 `5.000 m`。留出 `0.30 m` 容差（≥ 4.70 m 就认为到达），避免程序傻等超时。
5. **降落是怎么判断“真的落地了”？（`wait_landed`）**
   - 写了两道保险：
     - **主判定**：发降落指令满 3 秒后，如果飞控自己上锁了（`!armed`）且高度小于 `0.5 m`，立刻判定安全着陆；
     - **兜底判定**：如果高度持续小于 `0.18 m`、几乎没垂直速度（`|vz| < 0.12 m/s`）保持了 6 秒且已上锁，也判定着陆成功。

---

## 五、拆解代码里最难懂的 5 个“硬核细节”

如果你读源码时在下面这 5 处卡住了，看完这里就彻底豁然开朗：

### 细节 1：`type_mask = 0x0DF8`（二进制 `0000_1101_1111_1000`）是什么？
`SET_POSITION_TARGET_LOCAL_NED` 这条消息功能非常强大，既可以控位置 `(x,y,z)`，也可以控速度 `(vx,vy,vz)`、加速度 `(afx,afy,afz)`、机头朝向 `(yaw)` 和旋转速度 `(yaw_rate)`。

为了告诉飞控“我这次**只想控位置**，别管速度和加速度”，MAVLink 设计了一个 16 位的二进制开关 `type_mask`。
**特别注意它的反直觉规则：`0` = 启用，`1` = 忽略！**

| 位号 | 控制项 | 填入值 | 含义 |
| :---: | :--- | :---: | :--- |
| bit 0, 1, 2 | 位置 `x, y, z` | **`0, 0, 0`** | **启用！飞控按我给的坐标飞** |
| bit 3, 4, 5 | 速度 `vx, vy, vz` | `1, 1, 1` | 忽略（后面的 `0.0f, 0.0f, 0.0f` 不生效） |
| bit 6, 7, 8 | 加速度 `afx, afy, afz` | `1, 1, 1` | 忽略 |
| bit 9 | 是否为力控制 (`FORCE`) | `0` | 否（正常位置/速度模式） |
| bit 10 | 偏航角 `yaw` | `1` | 忽略（保持当前机头朝向） |
| bit 11 | 偏航角速度 `yaw_rate` | `1` | 忽略 |

> **小拓展**：以后如果你写代码想改成**速度控制**（比如让飞机以 1 m/s 往前飞），只需要把 bit 0~2 改成 `1`（忽略位置）、bit 3~5 改成 `0`（启用速度），即 `type_mask = 0x0DC7`！

### 细节 2：按位与判断解锁状态 + `std::optional<double>`
- 飞控把 8 个布尔状态打包塞进了一个字节 `base_mode` 里，其中第 7 位（`MAV_MODE_FLAG_SAFETY_ARMED = 128`）专门代表“是否解锁”。通过 `(hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0` 就能取出解锁状态。
- 高度 `alt_m` 使用 C++17 的 `std::optional<double>` 存储：尚未收到飞控高度消息时为空（`!alt_m.has_value()`），避免把“还没收到数据”误当成地面 `0.0 m`。

### 细节 3：为什么 `takeoff_command` 和 `land_command` 不能传 `NaN`？
很多网上搜到的 PX4 教程里，起飞指令的 `p4`（偏航角）或 `p5, p6`（经纬度）会传 `NaN` 表示“由飞控自己决定”。
但 **ACFly 飞控对 MAVLink 参数检查较严格，不接受 `NaN`（非数字）**，传 `NaN` 会导致指令被拒绝或无效。因此本程序统一填有限浮点数 `0.0`。

### 细节 4：为什么用后台线程发心跳、还要加互斥锁和条件变量？
1. **后台线程 `_heartbeat_loop`**：主线程在忙着等起飞、等回执、等降落，没法时刻卡着秒表每 1 秒发心跳，所以由后台 `std::thread` 专职发心跳。
2. **条件变量 `_stop_cv`**：线程休眠使用 `_stop_cv.wait_for(..., 1000ms)` 而不是死等 `sleep(1s)`，这样调用 `close()` 时能立刻唤醒线程退出。
3. **线程锁 `_lock` 与发送锁 `tx_mutex`**：`_lock` 保护共享遥测状态，`MavlinkConnection` 内部的 `tx_mutex` 串行保护后台心跳与主线程同时发包，防止 MAVLink 帧序列号和底层写入冲突。

### 细节 5：C++ 如何捕获 `Ctrl+C` 实现紧急降落？
Windows 控制台默认按 `Ctrl+C` 会直接强制终止进程。我们在 `mavlink_link.cpp` 中通过 `SetConsoleCtrlHandler` 拦截 `Ctrl+C` 并置位原子标志，在轮询和延时中抛出 `KeyboardInterrupt` 异常；`main()` 捕获后立即调用 `ctrl.land_command()` 让飞机原地降落，再调用 `ctrl.close()` 优雅释放线程和端口。

---

## 六、怎么运行 & 以后怎么基于它写新控制代码？

### 1. 配合 FlightSim 仿真软件运行的完整步骤
1. 插上真实的 ACFly 飞控（确保飞控已开启 HIL/HTL 仿真模式，波特率 `115200`）。
2. 双击运行 `FlightSim.exe`：
   - 选好场景和机型（比如四旋翼 F450）；
   - 选择飞控对应的 `COM` 口和 `SYSID`；
   - **重要**：在「机载设备列表」里记得挂载/勾选 **`Gps`**（没有定位，飞控无法进入定点/OFFBOARD 起飞，会解锁几秒后自动上锁！）；
   - 加入飞机列表，点击 **「开始仿真」** 进入 3D 场景（TCP 端口 `9010` 在此时启动）。
3. 在终端编译并运行程序：

```powershell
# 一键编译
.\control_code_cpp\build.ps1

# 默认运行：连接 FlightSim (127.0.0.1:9010)，起飞 5 米，悬停 5 秒，自动降落
.\control_code_cpp\build\acfly_takeoff_land.exe

# 自定义高度和悬停时间：例如起飞 8 米，悬停 10 秒
.\control_code_cpp\build\acfly_takeoff_land.exe --alt 8.0 --hover 10

# 不经过仿真软件，直接串口连飞控（示例 COM6）
.\control_code_cpp\build\acfly_takeoff_land.exe --connect COM6 --baud 115200
```

### 2. 以后写新任务时，怎么复用这份代码？
因为 `include/acfly_takeoff_land.hpp` 是 **Header-Only** 的，你在 `src/` 下新建其他控制程序时，**直接 `#include "acfly_takeoff_land.hpp"` 即可复用现成的控制器类**，不用重复写连接、心跳和收遥测的代码！

举个极简例子——起飞后往北飞 5 米再回来降落：

```cpp
#include "acfly_takeoff_land.hpp"

int main() {
    acfly::init_console_utf8();
    AcflyMavlinkController ctrl("tcp:127.0.0.1:9010");
    ctrl.connect();

    // 切模式 -> 解锁 -> 起飞 5 米 -> ...
    // 悬停稳定后，往正北（X 方向）飞 5 米：
    double target_x = ctrl.pos_x + 5.0;
    double target_y = ctrl.pos_y;
    double target_z = -5.0;

    double t_end = acfly::now_sec() + 8.0;
    while (acfly::now_sec() < t_end) {
        ctrl.send_local_position_ned(target_x, target_y, target_z);
        ctrl.poll_telemetry(0.1);  // 保持 10 Hz 喂狗并更新遥测
    }

    ctrl.land_command();
    ctrl.wait_landed();
    ctrl.close();
    return 0;
}
```

然后在 `CMakeLists.txt` 末尾增加两行即可编译：

```cmake
add_executable(my_mission src/my_mission.cpp)
target_link_libraries(my_mission PRIVATE acfly_mavlink)
```

### 3. 新手常见报错速查

| 现象 / 报错信息 | 常见原因 | 解决办法 |
| :--- | :--- | :--- |
| `在 15 秒内未收到飞控心跳包` | FlightSim 还没点【开始仿真】，或飞控串口未握手 | 先点【开始仿真】进入 3D 界面，看右上角 `FC Feedback` 是否有 `[*]` 实时数据 |
| `起飞过程中飞控意外上锁` | 飞机没有定位信号（最常见：忘了勾选 GPS） | 返回 FlightSim 配置页，为飞机挂载 **`Gps`** 设备后再开始仿真 |
| `未找到 MAVLink 头文件` | 尚未生成 `acfly/mavlink.h` | 按 `docs/ACFly仿真环境配置-cpp.md` 第三节生成头文件 |
| 飞机上升后高度不对或往反方向飞 | 自己改代码时忘了 NED 坐标系 Z 轴向下为正 | 记住：**高度 5 米必须传 `z = -5.0`** |
