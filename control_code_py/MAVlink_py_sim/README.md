# ACFly MAVLink Python 仿真控制示例

     基于 Python + `pymavlink`（MAVLink 2.0）实现的 ACFly 飞控外部控制（`OFFBOARD`）硬件在环（HITL）仿真示例，默认通过 TCP 端口 `127.0.0.1:9010` 对接 **ACFLY FlightSim** 仿真软件，同时兼容串口与 UDP 连接。

> 真机实飞代码与参数配置，请查看同级目录 [`../MAVlink_py_rel`](../MAVlink_py_rel)。

---

## 目录结构

```text
MAVlink_py_sim/
├── README.md                                        
├── control_code/                                    
│   ├── acfly_takeoff_land.py                        # 基础示例：自动起飞 5m、悬停并降落（含核心控制器类）
│   ├── acfly_square_flight.py                       # 任务 1：5m×5m 正方形航线
│   └── acfly_square_flight_yaw.py                   # 任务 2：5m×5m 正方形航线
└── Teaching_Materials/                              # 配套新手代码详解
    ├── acfly_takeoff_land_explain.md                # 起飞降落代码详解
    └── acfly_square_flight_explain.md               # 正方形航线详解
```

---

## 第一步：环境准备

1. 安装 Python 依赖：
   ```bash
   pip install pymavlink pyserial
   ```
2. 启动 **ACFLY FlightSim** 仿真软件并连接飞控硬件，确认 TCP 转发端口已开启（默认 `127.0.0.1:9010`）。

---

## 第二步：调用脚本

在 `MAVlink_py_sim` 目录下直接运行对应脚本：

```bash
# 1. 起飞 5m 并降落
python control_code/acfly_takeoff_land.py

# 2. 飞正方形航线（锁定机头）
python control_code/acfly_square_flight.py

# 3. 飞正方形航线（机头朝向前进方向）
python control_code/acfly_square_flight_yaw.py
```

### 常用命令

```bash
# 自定义起飞高度与悬停时间
python control_code/acfly_takeoff_land.py --alt 5.0 --hover 5

# 自定义正方形边长与转向到位判定
python control_code/acfly_square_flight.py --alt 5.0 --side 5.0
python control_code/acfly_square_flight_yaw.py --alt 5.0 --side 5.0 --yaw-tol 8

# 切换串口或 UDP 连接
python control_code/acfly_takeoff_land.py --connect COM6 --baud 115200
python control_code/acfly_takeoff_land.py --connect udpin:0.0.0.0:14550
```

---

## 代码解释

1. 起飞降落：[`Teaching_Materials/acfly_takeoff_land_explain.md`](Teaching_Materials/acfly_takeoff_land_explain.md)
2. 正方形航线：[`Teaching_Materials/acfly_square_flight_explain.md`](Teaching_Materials/acfly_square_flight_explain.md)

---

## 注意事项
1.脚本已在导入 `pymavlink` 前强制设置 `MAVLINK20=1`，无需额外手动配置环境变量。
2.以上主要面向 **FlightSim 硬件在环仿真** 验证逻辑；
3.实机飞行请使用 [`../MAVlink_py_rel`](../MAVlink_py_rel) 。
