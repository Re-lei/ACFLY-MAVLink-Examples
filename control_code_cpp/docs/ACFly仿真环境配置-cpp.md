# ACFly 仿真环境配置：C++（Windows）

本文说明在 Windows 下配置工具链、生成 ACFly MAVLink 2.0 C 头文件、编译 `control_code_cpp` 工程以及连接 FlightSim 运行硬件在环（HITL）仿真的完整步骤。

## 一、下载所需仓库

`generated/mavlink/`（约 7.5 MB 的自动生成头文件）与 `build/` 编译产物均在 `.gitignore` 中，首次配置需要先拉取两个仓库：

- C++ 飞行控制示例仓库（`cpp` 分支）：`https://github.com/Re-lei/ACFLY-MAVLink-Examples.git`
- ACFly MAVLink 协议定义仓库（`acfly/release/humble/mavlink` 分支）：`https://github.com/acfly-tech/mavlink-gbp-release.git`

在工作目录打开 PowerShell，依次执行：

```powershell
# 拉取 C++ 示例仓库的 cpp 分支
git clone -b cpp https://github.com/Re-lei/ACFLY-MAVLink-Examples.git

# 拉取 ACFly MAVLink 协议定义仓库（包含 acfly.xml）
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

另外需要准备 FlightSim 仿真软件目录（包含 `FlightSim.exe`），放在任意路径即可。

硬件在环（HITL）通信链路为：`C++ 控制程序 -> 本机 TCP 9010 -> FlightSim -> 串口 -> ACFly 飞控`。程序也支持 `--connect COM6 --baud 115200` 直连串口或 `--connect udpin:0.0.0.0:14550` 连接 UDP。仅打开 FlightSim 画面不能替代真实飞控硬件。

## 二、检查基础工具链

在 PowerShell 中确认 Git、Python、支持 C++17 的 `g++`（推荐使用 MinGW-w64 GCC）、CMake 与 Ninja 已安装并加入 `PATH`：

```powershell
git --version
python --version
python -m pip --version
g++ --version
cmake --version
ninja --version
```

若某条命令提示无法识别，安装对应工具并将其 `bin` 目录添加到系统 `PATH` 后，重新打开 PowerShell。

## 三、生成 ACFly MAVLink 2.0 C 头文件

在工作目录确认协议定义文件存在：

```powershell
Test-Path .\mavlink-gbp-release\message_definitions\v1.0\acfly.xml
```

输出为 `True` 后，安装 `pymavlink` 并生成 C 头文件到 `control_code_cpp\generated\mavlink`：

```powershell
python -m pip install pymavlink
python -m pymavlink.tools.mavgen --lang=C --wire-protocol=2.0 --output=".\ACFLY-MAVLink-Examples\control_code_cpp\generated\mavlink" .\mavlink-gbp-release\message_definitions\v1.0\acfly.xml
```

检查目标头文件是否存在：

```powershell
Test-Path .\ACFLY-MAVLink-Examples\control_code_cpp\generated\mavlink\acfly\mavlink.h
```

输出为 `True` 表示生成完成。注意事项：

1. 生成时必须保留完整的 `mavlink-gbp-release\message_definitions` 目录，`acfly.xml` 会引用 `common.xml`、`standard.xml`、`minimal.xml` 等基础定义。
2. 头文件生成后，日常修改代码、编译和运行只读取 `control_code_cpp\generated\mavlink`，不再访问 `mavlink-gbp-release`。
3. 如果将 `mavlink-gbp-release` 放在 `control_code_cpp` 同级目录，把上面 `--output` 改为 `".\control_code_cpp\generated\mavlink"` 即可。

## 四、编译工程

进入 `control_code_cpp` 目录运行编译脚本（首次自动配置 Ninja，后续增量编译）：

```powershell
Set-Location .\ACFLY-MAVLink-Examples\control_code_cpp
.\build.ps1
```

只修改单个目标时，可指定目标编译：

```powershell
.\build.ps1 -Target acfly_takeoff_land
.\build.ps1 -Target acfly_square_flight
.\build.ps1 -Target acfly_square_flight_yaw
```

也可以手动执行 CMake：

```powershell
cmake -S . -B .\build -G Ninja
cmake --build .\build --parallel
```

编译完成后，`build\` 目录下会生成 `acfly_takeoff_land.exe`、`acfly_square_flight.exe` 和 `acfly_square_flight_yaw.exe`。

## 五、连接 FlightSim 运行仿真

1. 连接已开启 HIL/HTL 仿真模式的真实 ACFly 飞控（默认波特率 `115200`）。
2. 启动 `FlightSim.exe`：
   - 选择场景、机型（如四旋翼 F450）及飞控对应的串口；
   - 在机载设备列表中挂载 `Gps`（没有定位时飞控无法在 OFFBOARD 模式下起飞，会在解锁数秒后自动上锁）；
   - 添加飞机并点击“开始仿真”进入 3D 场景。
3. 在 PowerShell 中检查本机 TCP 转发端口是否就绪：

```powershell
Test-NetConnection 127.0.0.1 -Port 9010
```

确认 `TcpTestSucceeded : True` 后，在 `control_code_cpp` 目录运行任务程序：

```powershell
# 起飞 5 米，悬停 5 秒后自动降落
.\build\acfly_takeoff_land.exe --alt 5.0 --hover 5

# 任务 1：正方形平移航线（锁定机头）
.\build\acfly_square_flight.exe --alt 5.0 --side 5.0

# 任务 2：正方形转向航线（机头朝向前进方向）
.\build\acfly_square_flight_yaw.exe --alt 5.0 --side 5.0 --yaw-tol 8

# 直连串口或 UDP 示例
.\build\acfly_takeoff_land.exe --connect COM6 --baud 115200
.\build\acfly_takeoff_land.exe --connect udpin:0.0.0.0:14550
```

飞行过程中按 `Ctrl + C`，程序会捕获中断并发送 `MAV_CMD_NAV_LAND` 原地降落。发送解锁指令前，确认当前连接的是用于仿真的飞控。

## 六、常见问题排查

- 找不到 `cmake` / `ninja` / `g++` / `python`：检查对应工具是否已安装并加入 `PATH`，配置后重新打开 PowerShell。
- 拉取 `mavlink-gbp-release` 后找不到 `acfly.xml`：确认克隆时指定了 `-b acfly/release/humble/mavlink` 分支。
- 编译提示未找到 `acfly/mavlink.h`：按第三节重新执行 `mavgen` 生成头文件。
- TCP `9010` 端口不通：确认 FlightSim 已点击“开始仿真”进入 3D 场景，且已开启 `9010` 转发端口。
- 等待心跳包超时：TCP 端口连通不代表飞控串口通信正常，检查设备管理器中的 COM 口号、飞控供电及仿真界面右上角 `FC Feedback` 实时数据。
- 解锁被拒绝或起飞中途意外上锁：检查是否在 FlightSim 中挂载了 `Gps` 设备，并查看终端打印的飞控 `STATUSTEXT` 告警信息，不要关闭实体飞控的安全保护。
