# ACFly 仿真环境配置：C++（Windows）

本教程面向首次拉取代码的开发者，使用 Windows PowerShell、Git、CMake、Ninja、支持 C++17 的 `g++` 以及系统 Python（用于生成 MAVLink 2.0 C 头文件），按步骤完成仓库下载、协议头文件生成、工程编译与 FlightSim 硬件在环（HITL）仿真联调。

> 工程内部各模块职责与结构概览请先参阅 `README.md`。

---

## 一、下载所需仓库

由于 `generated/mavlink/`（约 7.5 MB 的自动生成头文件）与 `build/` 编译产物均已写入 `.gitignore` 而不随代码仓库分发，首次配置需要先下载以下两个仓库：

- **C++ 飞行控制示例仓库（`cpp` 分支）**：`https://github.com/Re-lei/ACFLY-MAVLink-Examples.git`
- **ACFly MAVLink 协议定义仓库（`acfly/release/humble/mavlink` 分支）**：`https://github.com/acfly-tech/mavlink-gbp-release.git`

在任意空工作目录打开 PowerShell，依次执行：

```powershell
# 1. 拉取 C++ 示例仓库的 cpp 分支
git clone -b cpp https://github.com/Re-lei/ACFLY-MAVLink-Examples.git

# 2. 拉取 ACFly MAVLink 协议定义仓库（包含 acfly.xml）
git clone -b acfly/release/humble/mavlink https://github.com/acfly-tech/mavlink-gbp-release.git
```

下载完成后，工作目录结构如下：

```text
工作目录/
├─ ACFLY-MAVLink-Examples/
│  └─ control_code_cpp/
└─ mavlink-gbp-release/
   └─ message_definitions/v1.0/acfly.xml
```

另外需要准备 FlightSim 仿真软件目录（包含 `FlightSim.exe`），可放在任意位置，不要求与工作目录同级。

硬件在环（HITL）通信链路为：**C++ 控制程序 → 本机 TCP 9010 → FlightSim → 串口 → ACFly 飞控**；同时也支持通过 `--connect COM6 --baud 115200` 直连串口或 `--connect udpin:0.0.0.0:14550` 使用 UDP 连接。仅打开仿真画面不代表飞控已连接，也不能替代真实飞控硬件。

---

## 二、检查基础工具链

在工作目录的 PowerShell 中检查所需工具是否已安装并配置好 `PATH`：

```powershell
git --version
python --version
python -m pip --version
g++ --version
cmake --version
ninja --version
```

- `g++` 需要支持 **C++17**（推荐使用 MinGW-w64 GCC）。
- 若某条命令提示无法识别，请先安装对应工具并将其 `bin` 目录添加到系统 `PATH` 环境变量，然后重新打开 PowerShell。

---

## 三、生成 ACFly MAVLink 2.0 C 头文件

在工作目录中先确认协议定义文件存在：

```powershell
Test-Path .\mavlink-gbp-release\message_definitions\v1.0\acfly.xml
```

确认输出为 `True` 后，安装 `pymavlink` 生成工具并将 `acfly.xml` 生成为 C 头文件到 `control_code_cpp\generated\mavlink`：

```powershell
python -m pip install pymavlink
python -m pymavlink.tools.mavgen --lang=C --wire-protocol=2.0 --output=".\ACFLY-MAVLink-Examples\control_code_cpp\generated\mavlink" .\mavlink-gbp-release\message_definitions\v1.0\acfly.xml
```

验证头文件是否生成成功：

```powershell
Test-Path .\ACFLY-MAVLink-Examples\control_code_cpp\generated\mavlink\acfly\mavlink.h
```

输出 `True` 即表示生成完成。

> 说明：
> 1. 生成时必须保留完整的 `mavlink-gbp-release\message_definitions` 目录，因为 `acfly.xml` 会引用 `common.xml`、`standard.xml`、`minimal.xml` 等基础定义。
> 2. 头文件生成完成后，日常修改 C++ 源码、编译和运行只读取 `control_code_cpp\generated\mavlink`，不再直接访问 `mavlink-gbp-release`。
> 3. 如果你是单独在 `control_code_cpp` 同级目录存放 `mavlink-gbp-release`，只需把上面 `--output` 改成 `".\control_code_cpp\generated\mavlink"` 即可。

---

## 四、编译工程

进入 `control_code_cpp` 目录运行一键编译脚本（首次自动配置 Ninja，后续增量编译）：

```powershell
Set-Location .\ACFLY-MAVLink-Examples\control_code_cpp
.\build.ps1
```

如果只修改了单个目标，也可以指定目标增量编译：

```powershell
.\build.ps1 -Target acfly_takeoff_land
.\build.ps1 -Target acfly_square_flight
.\build.ps1 -Target acfly_square_flight_yaw
```

或者手动执行 CMake 命令：

```powershell
cmake -S . -B .\build -G Ninja
cmake --build .\build --parallel
```

编译完成后，`build\` 目录下会生成 `acfly_takeoff_land.exe`、`acfly_square_flight.exe`、`acfly_square_flight_yaw.exe` 三个可执行程序。

---

## 五、连接 FlightSim 运行仿真

1. 插上已开启 HIL/HTL 仿真模式的真实 ACFly 飞控（波特率默认 `115200`）。
2. 运行 `FlightSim.exe`：
   - 选择场景、飞机模型（如四旋翼 F450）及飞控对应的串口；
   - **重要**：在机载设备列表中挂载/勾选 **`Gps`**（无定位时飞控无法在 OFFBOARD 模式下起飞，会在解锁数秒后自动上锁）；
   - 添加飞机并点击 **【开始仿真】** 进入 3D 场景。
3. 回到 PowerShell，检查本机 TCP 转发端口是否就绪：

```powershell
Test-NetConnection 127.0.0.1 -Port 9010
```

确认 `TcpTestSucceeded : True` 后，即可在 `control_code_cpp` 目录下运行任务程序：

```powershell
# 起飞 5 米 -> 悬停 5 秒 -> 自动降落
.\build\acfly_takeoff_land.exe --alt 5.0 --hover 5

# 任务 1：正方形平移航线（机头保持初始朝向）
.\build\acfly_square_flight.exe --alt 5.0 --side 5.0

# 任务 2：正方形航线（机头始终朝向航线方向）
.\build\acfly_square_flight_yaw.exe --alt 5.0 --side 5.0 --yaw-tol 8

# 直连飞控串口或 UDP 示例
.\build\acfly_takeoff_land.exe --connect COM6 --baud 115200
.\build\acfly_takeoff_land.exe --connect udpin:0.0.0.0:14550
```

> **安全提示**：飞行过程中随时按 `Ctrl + C`，程序会捕获中断并自动下发 `MAV_CMD_NAV_LAND` 原地降落。发送解锁指令前，请务必确认连接的是用于仿真的飞控。

---

## 六、常见问题排查

- **找不到 `cmake` / `ninja` / `g++` / `python`**：检查对应工具是否已安装并加入 `PATH`，安装后重新打开 PowerShell。
- **拉取 `mavlink-gbp-release` 后找不到 `acfly.xml`**：请确认克隆时带了 `-b acfly/release/humble/mavlink` 分支参数。
- **编译提示未找到 `acfly/mavlink.h`**：按第三节重新执行 `mavgen` 生成头文件。
- **TCP 9010 不通**：确认 FlightSim 已点击【开始仿真】进入 3D 场景，且所用版本已开启 `9010` 转发端口。
- **等待心跳包超时**：TCP 端口连通不等于飞控串口通信正常，请检查设备管理器中的 COM 口号、飞控供电及仿真界面右上角 `FC Feedback` 实时数据。
- **解锁被拒绝或起飞中途意外上锁**：检查是否在 FlightSim 中挂载了 `Gps` 设备，并查看终端打印的飞控 `STATUSTEXT` 告警信息，不要直接关闭实体飞控的安全保护。

完整飞行闭环、TCP 转发及实体飞控连接需要在实际设备上验证。
