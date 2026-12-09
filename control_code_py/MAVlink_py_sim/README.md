# ACFly MAVLink Python 仿真控制示例 (`MAVlink_py_sim`)

基于 Python + `pymavlink`（MAVLink 2.0）实现的 ACFly 飞控外部控制（`OFFBOARD`）硬件在环（HITL）仿真示例，默认通过 TCP 端口 `127.0.0.1:9010` 对接 **ACFLY FlightSim** 仿真软件，同时兼容串口与 UDP 连接。

> 如需真机室内实飞代码与参数配置，请查看同级目录 [`../MAVlink_py_rel`](../MAVlink_py_rel)。

---

## 目录结构

```text
MAVlink_py_sim/
├── README.md                                        # 本说明文档
├── control_code/                                    # 仿真控制脚本（层层复用）
│   ├── acfly_takeoff_land.py                        # 基础示例：自动起飞 5m、悬停并降落（含核心控制器类）
│   ├── acfly_square_flight.py                       # 任务 1：5m×5m 正方形航线（机头锁初始朝向平移，0x0DF8）
│   └── acfly_square_flight_yaw.py                   # 任务 2：5m×5m 正方形航线（机头始终朝向航线方向，0x09F8）
└── Teaching_Materials/                              # 配套新手代码详解
    ├── acfly_takeoff_land_explain.md                # 起飞降落代码逐行通俗详解
    └── acfly_square_flight_explain.md               # 正方形航线双任务代码详解
```

---

## 示例脚本说明

| 脚本 | 依赖模块 | 飞行动作 | 核心控制方式 |
| :--- | :--- | :--- | :--- |
| `control_code/acfly_takeoff_land.py` | 独立运行 | 切 `OFFBOARD` → 解锁 → 起飞 `5m` → 悬停 → `NAV_LAND` 自动降落 | `1 Hz` 后台心跳 + `10 Hz` 位置推流喂狗 |
| `control_code/acfly_square_flight.py` | 复用 `acfly_takeoff_land.py` | 起飞 `5m` → 前/右/后/左各 `5m` 飞正方形回原点 → 降落 | `type_mask = 0x0DF8`（纯位置控制，机头不转） |
| `control_code/acfly_square_flight_yaw.py` | 复用前两个脚本 | 同上正方形航线，每到拐点先原地转机头对准下一条边再直飞 | `type_mask = 0x09F8`（位置 + 目标偏航 `yaw`） |

---

## 环境准备

1. 安装 Python 依赖：
   ```bash
   pip install pymavlink pyserial
   ```
2. 启动 **ACFLY FlightSim** 仿真软件并连接飞控硬件，确认 TCP 转发端口已开启（默认 `127.0.0.1:9010`）。

---

## 快速开始

在 `MAVlink_py_sim` 目录下直接运行对应脚本：

```bash
# 1. 自动起飞 5m 并降落
python control_code/acfly_takeoff_land.py

# 2. 正方形平移航线（机头保持初始朝向）
python control_code/acfly_square_flight.py

# 3. 正方形转向航线（机头始终朝向飞行方向）
python control_code/acfly_square_flight_yaw.py
```

### 常用命令行参数示例

```bash
# 自定义起飞高度与悬停时间
python control_code/acfly_takeoff_land.py --alt 5.0 --hover 5

# 自定义正方形边长与转向到位容差
python control_code/acfly_square_flight.py --alt 5.0 --side 5.0
python control_code/acfly_square_flight_yaw.py --alt 5.0 --side 5.0 --yaw-tol 8

# 切换串口或 UDP 连接
python control_code/acfly_takeoff_land.py --connect COM6 --baud 115200
python control_code/acfly_takeoff_land.py --connect udpin:0.0.0.0:14550
```

---

## 配套文档导航

1. 起飞降落基础原理与代码详解：[`Teaching_Materials/acfly_takeoff_land_explain.md`](Teaching_Materials/acfly_takeoff_land_explain.md)
2. 正方形航线（平移 / 转向）双任务详解：[`Teaching_Materials/acfly_square_flight_explain.md`](Teaching_Materials/acfly_square_flight_explain.md)

---

## 注意事项

- 脚本已在导入 `pymavlink` 前强制设置 `MAVLINK20=1`，无需额外手动配置环境变量。
- 以上脚本主要面向 **FlightSim 硬件在环仿真** 验证逻辑；室内真机飞行请使用 [`../MAVlink_py_rel`](../MAVlink_py_rel) 中带有固定起飞系坐标补偿、平滑梯形轨迹与软围栏保护的实飞代码。
