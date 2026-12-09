# ACFly MAVLink C++ 仿真控制示例

基于 C++17 与 MAVLink 2.0 实现的 ACFly 飞控外部控制（`OFFBOARD`）硬件在环（HITL）仿真示例，默认通过 TCP 端口 `127.0.0.1:9010` 对接 **ACFLY FlightSim** 仿真软件，同时支持串口与 UDP 连接。

> 实机飞行代码与使用手册在：[`../control_code_cpp_real`](../control_code_cpp_real)。

---

## 目录结构

```text
control_code_cpp/
├── README.md
├── CMakeLists.txt
├── build.ps1                                        # Windows 一键编译脚本（CMake + Ninja）
├── include/
│   ├── mavlink_link.hpp                             # 底层 TCP / UDP / 串口传输与 MAVLink 2.0 封装
│   ├── acfly_takeoff_land.hpp                       # 基础控制器类与起降任务逻辑（Header-Only）
│   ├── acfly_square_flight.hpp                      # 任务 1 控制器：正方形平移航线
│   └── acfly_square_flight_yaw.hpp                  # 任务 2 控制器：正方形转向航线
├── src/
│   ├── mavlink_link.cpp                             # 传输层实现
│   ├── acfly_takeoff_land.cpp                       # 基础示例入口：起飞 5m、悬停并降落
│   ├── acfly_square_flight.cpp                      # 任务 1 入口：5m×5m 正方形航线
│   └── acfly_square_flight_yaw.cpp                  # 任务 2 入口：5m×5m 正方形航线
└── docs/                                            # 配套配置与代码详解文档
    ├── ACFly仿真环境配置-cpp.md                     # 环境搭建、头文件生成与编译步骤
    ├── acfly_takeoff_land_explain.md                # 起飞降落代码详解
    └── acfly_square_flight_explain.md               # 正方形航线详解
```

---

## 第一步：环境准备

1. 首次拉取仓库后，按 [`docs/ACFly仿真环境配置-cpp.md`](docs/ACFly仿真环境配置-cpp.md) 生成 ACFly MAVLink 2.0 C 头文件到 `generated/mavlink/`，然后在 `control_code_cpp` 目录编译工程：
   ```powershell
   .\build.ps1
   ```
2. 启动 **ACFLY FlightSim** 仿真软件并连接飞控硬件，勾选 `Gps` 设备，确认 TCP 转发端口已开启（默认 `127.0.0.1:9010`）。

---

## 第二步：运行程序

在 `control_code_cpp` 目录下直接运行对应程序：

```powershell
# 1. 起飞 5m 并降落
.\build\acfly_takeoff_land.exe

# 2. 飞正方形航线（锁定机头）
.\build\acfly_square_flight.exe

# 3. 飞正方形航线（机头朝向前进方向）
.\build\acfly_square_flight_yaw.exe
```

### 常用命令

```powershell
# 自定义起飞高度与悬停时间
.\build\acfly_takeoff_land.exe --alt 5.0 --hover 5

# 自定义正方形边长与转向到位判定
.\build\acfly_square_flight.exe --alt 5.0 --side 5.0
.\build\acfly_square_flight_yaw.exe --alt 5.0 --side 5.0 --yaw-tol 8

# 切换串口或 UDP 连接
.\build\acfly_takeoff_land.exe --connect COM6 --baud 115200
.\build\acfly_takeoff_land.exe --connect udpin:0.0.0.0:14550
```

---

## 代码解释

1. 环境配置与编译：[`docs/ACFly仿真环境配置-cpp.md`](docs/ACFly仿真环境配置-cpp.md)
2. 起飞降落：[`docs/acfly_takeoff_land_explain.md`](docs/acfly_takeoff_land_explain.md)
3. 正方形航线：[`docs/acfly_square_flight_explain.md`](docs/acfly_square_flight_explain.md)

---

## 注意事项

1. `generated/mavlink/` 与 `build/` 均由本地生成并已加入 `.gitignore`，不包含在仓库中。
2. 以上程序主要面向 **FlightSim 硬件在环仿真** 验证控制逻辑。
3. 实机飞行请使用 [`../control_code_cpp_real`](../control_code_cpp_real)。
