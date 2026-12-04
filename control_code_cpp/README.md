# ACFly MAVLink C++17 飞行控制示例

基于 C++17 与 MAVLink 2.0 实现 ACFly 飞控外部控制（OFFBOARD）示例，支持 FlightSim TCP 转发、串口直连及 UDP 通信。

## 文档导航

1. 环境配置、协议生成与仿真运行：`docs/ACFly仿真环境配置-cpp.md`
2. 起飞与降落代码详解：`docs/acfly_takeoff_land_explain.md`
3. 正方形航线双任务代码详解：`docs/acfly_square_flight_explain.md`

## 工程结构

| 模块 | 头文件 (`include/`) | 源文件 (`src/`) | 生成目标 (`build/`) |
| --- | --- | --- | --- |
| 自动起飞与降落 | `acfly_takeoff_land.hpp` | `acfly_takeoff_land.cpp` | `acfly_takeoff_land.exe` |
| 任务 1：正方形平移航线 | `acfly_square_flight.hpp` | `acfly_square_flight.cpp` | `acfly_square_flight.exe` |
| 任务 2：正方形机头转向 | `acfly_square_flight_yaw.hpp` | `acfly_square_flight_yaw.cpp` | `acfly_square_flight_yaw.exe` |
| MAVLink 2.0 传输层 | `mavlink_link.hpp` | `mavlink_link.cpp` | 静态库 `acfly_mavlink` |

其余目录：`docs/`（教学文档）；`generated/mavlink/` 与 `build/` 均由本地生成并已加入 `.gitignore`，不包含在仓库中。

## 协议头文件说明

- 首次拉取代码后，需先下载 ACFly MAVLink 协议定义仓库并生成 `generated/mavlink/` 头文件，完整步骤见 `docs/ACFly仿真环境配置-cpp.md`：
  - 协议仓库：`https://github.com/acfly-tech/mavlink-gbp-release.git`（分支 `acfly/release/humble/mavlink`）
- 头文件生成完成后，日常修改代码、编译和运行仅读取本工程内的 `generated/mavlink/`，不再直接访问 `mavlink-gbp-release`。

## 快速开始

完成协议头文件生成后，在 `control_code_cpp` 目录下执行：

```powershell
# 编译
.\build.ps1

# 运行示例（默认连接 FlightSim 127.0.0.1:9010）
.\build\acfly_takeoff_land.exe
.\build\acfly_square_flight.exe
.\build\acfly_square_flight_yaw.exe
```
