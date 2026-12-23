# 上位机—下位机跨端通信与控制器在环（HiL）方案与计划

> 状态：方案定稿（待用户确认后逐步开发）
> 日期：2026-12-23
> 关联工程：`gps_map_editor`（地图编辑/纯 C++）、上位机 Docker ROS2（`rtk_*` / `keyboard_*` / `gate_perception`）、下位机 Orin 8G ROS1（Noetic / JetPack 5.1 / Ubuntu 20.04）

---

## 0. 目标与范围

把当前"上位机仿真验证"的 RTK 轨迹规划/控速/闸机链路，通过一套**自定义 UDP 结构体通信**延伸到**下位机 Orin 8G（ROS1）**，实现：

1. 上位机 ↔ 下位机（含地图编辑工具）在同一网段内的结构化信息交换。
2. 下位机最小化复现上位机仿真核心功能，构成**控制器在环（HiL, Hardware-in-the-Loop）**仿真：车辆模型与外部环境由上位机产生，经通信接口喂给下位机核心算法。
3. 在地图编辑界面新增"一致性对比"模式：把**下位机控制输出 + 车辆状态**与**上位机结果**按阿克曼转弯半径 + 预瞄时距叠加绘制，判断多端运行一致性；未来支持实车数据回灌 / replay 对比。

**不在本期范围**：实车线控、TC397/CAN 安全仲裁、急停/看门狗（留在 MCU/AUTOSAR 侧，与既有路线图一致）、真实传感器驱动与标定。

---

## 1. 现状基线（代码级事实）

### 1.1 上位机 RTK 栈话题契约（`rtk_planner/src/rtk_waypoint_follower.cpp`）

发布：
- `/planning/trajectory` (`autoware_planning_msgs/Trajectory`) — 局部规划轨迹
- `/rtk_nav/full_route` (`nav_msgs/Path`, transient_local) — 全局路线
- `/rtk_nav/status` (`std_msgs/String`) — 导航状态
- `/rtk_nav/goal_reached` (`Bool`) / `/rtk_nav/current_index` (`Int32`)
- `/control/command/gear_cmd` (`GearCommand`, transient_local)
- `/rtk_nav/key_points` / `/rtk_nav/map_list`（可视化/调试）
- `/initialpose`（初始化位姿）

订阅：
- `/gate/open` (`String`) — 闸机开关信号（上位机闸机感知下发）
- `/rtk_nav/load_map` (`String`) / `/rtk_nav/set_start` / `/rtk_nav/set_end` (`Int32`)
- `/rtk_nav/start` / `/rtk_nav/reset` / `/rtk_nav/next_round` / `/rtk_nav/set_pause`
- `/localization/kinematic_state` (`nav_msgs/Odometry`) — 车辆位姿/里程
- `/planning/scenario_planning/max_velocity` (`VelocityLimit`)

### 1.2 键盘控速（`keyboard_speed_controller/src/keyboard_speed_controller_node.cpp`）

- 订阅：`/keyboard_speed/target_speed` (`Float32`)、`/keyboard_speed/enable` (`Bool`)
- 订阅（合并控制模式）：`/control/trajectory_follower/control_cmd`、`/localization/kinematic_state`
- 发布：`/planning/scenario_planning/max_velocity_candidates` (`VelocityLimit`)、`/keyboard/merged_control_cmd` (`Control`)、`/keyboard_speed/status`

### 1.3 地图编辑工具（`src/local/tools/gps_map_editor`，纯 C++17）

- `gme_core`：`geo` / `geometry` / `align` / `guidance` / `io`（csv/geojson/osm/yaml/document），**无渲染依赖**，可独立复用。
- `guidance.hpp` 已有：`GuidanceOptions.lookaheadM`（预瞄距离，默认 10m）、`curvatureHalfSpanM`、`maxLateralAccelerationMps2`、`PointGuidance`（含曲率 `curvature1pm`、`lookaheadHeadingDeg`、`maxSpeedKph`）、`ControlFrame`（前/后车道控制系，`makeControlFrame` / `toControlFrame`）。
- 渲染层 `render/`（OpenGL/GLEW/GLFW/CURL）仅 x86，**Orin 上不可用**；下位机只复用 `gme_core` + 新增的通信/对比逻辑。
- 地图数据：`map/*.yaml`（waypoint 地图，与 `rtk_map` 的 `MapData/Waypoint/Segment/Poi` 对应）、`map/*.csv`。

### 1.4 核心算法摘取范式（`trailer_docking_core`）

`trailer_docking_core` 已确立"纯 struct/enum、零 rclcpp、可编译进嵌入式控制器"的样板：
- `types.hpp`：`Calibration/Frame/Detection/HitchPose/State/TrajPoint/Config/PlanResult`，全部纯数据。
- `kinematics/kinematics`：`stepKinematics(State, delta, v, Config, dt)` —— **纯运动学积分，HiL 车辆模型直接复用**。
- 注释明确："ROS 节点只做数据搬运"。

**本方案的 `hil_core` 完全照此范式建立。**

### 1.5 下位机 Orin 8G 约束

- ROS1 Noetic / JetPack 5.1 / Ubuntu 20.04 / aarch64 / g++ 9.4（C++17）/ Eigen 3.3.7 / TensorRT 8.5.2。
- 磁盘 97% 已用（ollama 模型 37G 待清理，见 `orin_nano8g_status.md`），可用内存约 4.6G。
- **不能跑 ROS2/Autoware 容器**；下位机用 ROS1 + 纯 C++ 核心库 + 自定义 UDP。

---

## 2. 总体架构

```
┌─────────────────────────── 上位机 (x86, Docker ROS2 Jazzy) ───────────────────────────┐
│                                                                                          │
│  gps_map_editor (纯C++/GUI)          rtk_waypoint_follower      keyboard_speed_controller│
│   ├ gme_core (guidance/ControlFrame)      │ Trajectory/Path            │ VelocityLimit    │
│   └ [新] hil_bridge (UDP 收发)            │                            │                  │
│                    │                      ▼                            ▼                  │
│                    │              ┌──────────────────────────────────────┐              │
│                    └─────────────▶│   hil_gateway (ROS2 节点)             │              │
│                                   │   ROS2话题 ⇄ UDP结构体 双向桥接        │              │
│                                   └──────────────────────────────────────┘              │
│                                              │  车辆模型 + 外部环境（仿真源）            │
└──────────────────────────────────────────────┼──────────────────────────────────────────┘
                                               │  同一网段 UDP（自定义结构体 + 来源 + 周期）
┌──────────────────────────────────────────────▼──────────────────────────────────────────┐
│  下位机 (Orin 8G, ROS1 Noetic)                                                             │
│   ┌────────────────────────────────────────────────────────────┐                        │
│   │  hil_core (纯C++，零ROS)：车辆模型 / 轨迹存储 / 规划 / 控速 / 控制输出 │  ← 摘取自上位机 │
│   └────────────────────────────────────────────────────────────┘                        │
│            ▲ UDP 收发 (hil_transport)          │ ROS1 话题                                │
│   ┌────────┴─────────┐                         ▼                                          │
│   │ hil_orin_node    │─── /hil/vehicle_state ──▶ 一致性对比 / 记录 / replay               │
│   │ (ROS1 桥接节点)   │─── /hil/control_cmd ───▶                                          │
│   └──────────────────┘                                                                    │
└──────────────────────────────────────────────────────────────────────────────────────────┘
```

**三层分离**（与既有 ADAS 迁移建议一致）：
1. **`hil_core`（纯 C++，零 ROS）**：核心算法 + 车辆模型 + 数据结构，上位机/下位机**共用同一份源码**，只在各自工程里编译。
2. **`hil_transport`（纯 C++，零 ROS）**：UDP 结构体序列化/收发，可被 `hil_core` 消费者和两端桥接节点复用。
3. **桥接节点**：上位机 `hil_gateway`（ROS2）、下位机 `hil_orin_node`（ROS1），只做"话题 ⇄ UDP"数据搬运，不含算法。

---

## 3. 通信设计（计划 1）

### 3.1 设计原则

- **自定义结构体 + 来源标识 + 可配置周期**，同一网段 UDP 广播/单播。
- **定长 POD 结构体**（`#pragma pack` 或固定布局），避免序列化歧义；跨 ROS1/ROS2、跨 x86/aarch64 需**显式小端 + 固定宽度类型**（`int32_t/double` 等），禁用平台相关类型。
- **版本 + 序号 + 时间戳**：每个包带 `magic/version/seq/timestamp_us/source_id/msg_type`，用于丢包统计、乱序检测、一致性对齐。
- **周期可设**：每类消息独立 `period_ms`（如全局规划 100ms、车辆状态 20ms、控制指令 20ms、闸机事件 0=事件触发）。
- **传输层可替换**：先 UDP，预留接口后续扩展 TCP/共享内存/DDS 绑定（`ITransport` 抽象）。

### 3.2 消息类型（首版）

| msg_type | 方向 | 内容 | 默认周期 |
|----------|------|------|----------|
| `GLOBAL_TRAJ` | 上→下 | 全局轨迹（waypoint 数组 / Path 采样点：x,y,yaw,s,speed） | 100ms + 事件（复位/下发） |
| `LOCAL_PLAN` | 上→下 | 局部规划轨迹点（Trajectory 采样：t,x,y,theta,v,delta,gear） | 100ms |
| `GATE_CMD` | 上→下 | 闸机开关（left/right, open/close, seq） | 事件触发 |
| `SPEED_CMD` | 上→下 | 目标速度 / 键盘限速 / enable | 50ms |
| `VEHICLE_STATE` | 下→上 | 位姿(x,y,theta)、速度 v、前轮转角 delta、gear、beta | 20ms |
| `CONTROL_CMD` | 下→上 | 控制输出（accel, steer, gear）+ 下位机状态 | 20ms |
| `CTRL_FRAME` | 下→上 | 下位机所在控制系坐标（用于地图绘制对齐） | 50ms |
| `SYNC` | 双向 | 心跳/时钟/版本/能力协商 | 1000ms |

### 3.3 包结构（C++，`hil_transport`）

```cpp
#pragma pack(push, 1)
struct HilHeader {
  uint32_t magic;        // 0x48494C31 "HIL1"
  uint16_t version;      // 协议版本
  uint16_t msg_type;     // 上表枚举
  uint32_t seq;          // 单调序号
  int64_t  timestamp_us; // 发送时刻（us）
  uint16_t source_id;    // 来源：1=上位机gateway 2=下位机orin 3=地图编辑器
  uint16_t payload_len;  // 载荷字节数
};

struct HilVehicleState { double x,y,theta,v,delta,gear,beta; int64_t ts_us; };
struct HilControlCmd   { double accel,steer,gear; int64_t ts_us; };
struct HilGateCmd      { uint8_t side; uint8_t action; uint32_t seq; int64_t ts_us; };
struct HilSpeedCmd     { double target_speed; bool enable; int64_t ts_us; };
struct HilTrajPoint    { double t,x,y,theta,v,delta; bool gear_reverse; };
struct HilGlobalTraj   { uint32_t count; double interval_m; /* + 变长点数组 */ };
struct HilSync         { uint16_t proto_ver; uint32_t caps; int64_t sender_ts_us; };
#pragma pack(pop)
```

> 变长消息（全局轨迹点数组）：header 后紧跟定长头 + `count * HilTrajPoint`，`payload_len` 校验总长。

### 3.4 网段与端口约定

- 同网段，组播或单播广播。首版用**单播 + 配置对端 IP**（ simpler、易调试），预留组播。
- 端口：`hil_transport` 每类消息一个端口或单端口多路复用（首版单端口 `5500` + msg_type 区分，便于抓包）。
- 可配置：`local_port` / `peer_ip` / `peer_port` / `period_ms`（每消息）。

---

## 4. 核心算法摘取与下位机最小化（计划 2）

### 4.1 摘取原则

- 在上位机工程**新建专门文件夹** `hil_core/`（与 `trailer_docking_core` 平级或并入 `local-rtk`），梳理"从上位机摘取的核心算法 + 接口定义"。
- **同一份源码**，按"各模块一致的内容（共用）"与"区别性开发（平台相关外围）"系统梳理：
  - **一致（共用，纯 C++）**：车辆运动学模型、轨迹存储/插值、轨迹规划核心、速度控制逻辑、控制输出计算、数据结构、`hil_transport`。
  - **区别（平台外围）**：ROS2 桥接（上位机）vs ROS1 桥接（下位机）、编译配置、依赖（Eigen 版本）、TensorRT（下位机感知可选）。
- 每个模块给出**一致的接口签名** + **区别性编译说明**，形成"模块清单 + 一致性/区别性对照表"。

### 4.2 下位机最小功能集（对应计划 2）

| 功能 | 上位机来源 | 下位机实现 | 说明 |
|------|-----------|-----------|------|
| 全局轨迹存储 | `rtk_waypoint_follower` 的 route/map | `hil_core::TrajectoryStore` | 上位机设置/复位/下发，下位机接收存储 |
| 闸机指令 | `/gate/open` | `hil_core` 事件入口 | 上位机发出，下位机消费 |
| 轨迹规划 | `rtk_waypoint_follower` 规划逻辑 | `hil_core::Planner`（摘取） | 输入车辆状态 + 全局轨迹，输出局部轨迹 |
| 速度控制 | `keyboard_speed_controller` | `hil_core::SpeedController`（摘取） | 可同时接收上位机键盘信号 |
| 控制指令输出 | Autoware control（上游） | `hil_core::Controller`（摘取/简化） | 输出 accel/steer/gear |
| 车辆模型 | 上位机仿真（`rtk_sim_pose` 加噪 GT） | **上位机侧产生**，经 UDP 喂下位机 | HiL：下位机不建模，只收 state |
| 外部环境 | 上位机仿真 | 经 UDP 传递（首版仅位姿/速度，预留障碍物） | 控制器在环 |

### 4.3 HiL 数据流（控制器在环）

1. 上位机仿真产生**车辆模型状态**（位姿/速度）+ **外部环境** → `hil_gateway` 打包 `VEHICLE_STATE` 发出。
2. 下位机 `hil_orin_node` 收 `VEHICLE_STATE` → 喂 `hil_core`（规划/控速/控制）。
3. 下位机 `hil_core` 输出 `CONTROL_CMD` + 更新后的 `VEHICLE_STATE`（含 delta/gear）→ 回传上位机。
4. 上位机 `hil_gateway` 收 `CONTROL_CMD` → 闭环回仿真车辆模型（或仅记录用于对比）。
5. 地图编辑工具收 `VEHICLE_STATE` / `CONTROL_CMD` → 绘制一致性对比（计划 3）。

> 首版可"开环记录"：下位机只收 state、回 control，上位机不强行闭环，先验证**多端算法一致性**；闭环仿真作为后续增强。

---

## 5. 一致性对比与可视化（计划 3）

### 5.1 对比量

- 下位机结果：`VEHICLE_STATE`（x,y,theta,v,delta,gear,beta）+ `CONTROL_CMD`。
- 上位机结果：`/planning/trajectory` + `/localization/kinematic_state` + 键盘/控制输出。
- 未来：实车数据回灌 / replay（复用 `data_replay` / MCAP 链路）。

### 5.2 地图编辑界面绘制（新模式或新窗口）

- 复用 `gme_core::ControlFrame`（前/后车道控制系）+ `GuidanceOptions`（`lookaheadM` 预瞄、曲率→转弯半径）。
- 按**阿克曼转向**：`R = L / tan(delta)`（L=轴距），预瞄时距 `T` → 预瞄距离 `d = v * T`，在轨迹法向叠加预瞄点。
- 叠加绘制：
  - 上位机轨迹（参考）
  - 下位机实际轨迹 + 预瞄圆/转弯半径包络
  - 偏差带（横向偏差、航向偏差）
- 实现位置：`gps_map_editor` 新增"对比模式"（`render/` 新增 overlay，或独立窗口），读取 UDP `VEHICLE_STATE`/`CONTROL_CMD` + 上位机轨迹文件。

### 5.3 一致性判定指标

- 横向偏差 RMS / max（m）
- 航向偏差 RMS / max（rad/deg）
- 速度跟踪误差（m/s）
- 轨迹点序号对齐误差（索引偏移）
- 输出：PASS/FAIL + 阈值（可配置），生成对比报告（CSV/JSON）。

---

## 6. 工程目录规划

```
src/local-rtk/
  hil_core/                    # 新建：纯C++核心（零ROS），上位机/下位机共用
    include/hil_core/
      types.hpp                # 共用数据结构（对齐 trailer_docking_core 风格）
      vehicle_model.hpp/.cpp   # 车辆运动学（复用/参考 trailer_docking kinematics）
      trajectory_store.hpp/.cpp# 全局轨迹存储/插值/复位
      planner.hpp/.cpp         # 轨迹规划（摘取 rtk_waypoint_follower 逻辑）
      speed_controller.hpp/.cpp# 速度控制（摘取 keyboard_speed_controller）
      controller.hpp/.cpp      # 控制输出（简化 Ackermann 跟踪）
      consistency.hpp/.cpp     # 一致性指标计算
    test/                      # GTest 用例
  hil_transport/               # 新建：纯C++ UDP 结构体传输（零ROS）
    include/hil_transport/
      protocol.hpp             # HilHeader + 各消息结构体
      transport.hpp/.cpp       # ITransport 抽象 + UdpTransport
      codec.hpp/.cpp           # 序列化/反序列化 + 校验
    test/
  rtk_hil/                     # 新建：上位机 ROS2 桥接 + 地图工具对比接入
    src/hil_gateway.cpp        # ROS2 节点：话题 ⇄ UDP
    launch/hil_gateway.launch.xml
    config/hil.yaml            # 端口/周期/对端IP/消息开关
  docs/
    hil_cross_platform_plan.md # 本文档
    hil_debug_manual.md        # 调试手册（随开发增量编写）

src/local/tools/gps_map_editor/
  src/core/consistency_*       # 新增：一致性对比数据接入（复用 gme_core）
  src/render/overlay_compare*  # 新增：对比绘制（新模式/新窗口）

下位机（Orin 8G，独立仓库或拷贝）:
  hil_orin/
    src/hil_orin_node.cpp      # ROS1 节点：UDP ⇄ ROS1 话题
    src/hil_main.cpp           # 可选：纯C++ 裸主程序（无ROS，直接跑 hil_core）
    launch/ / config/
    （hil_core / hil_transport 以源码或静态库形式引入，同一份）
```

> **共用源码管理**：`hil_core` + `hil_transport` 是唯一"真共用"的部分，建议放独立目录，上位机 colcon 包 + 下位机 CMake 直接引用同一份源码（symlink 或 git subtree/子模块），避免复制漂移。

---

## 7. 分阶段计划与测试用例

> 每阶段：实现 → 单元测试 → 集成测试 → **交用户调试确认**（注明操作端/命令/预期）→ 记录经验教训。

### 阶段 0：环境与基线确认（0.5 天）
- [ ] 下位机磁盘清理（ollama 37G，见 `orin_nano8g_status.md`），确认 `df -h` 可用 >20G。
- [ ] 确认上位机 `aw_dev` 容器可编译新包；下位机 ROS1 Noetic + Eigen 3.3.7 + g++ 9.4 可编译 C++17。
- [ ] 确认上位机与下位机**同一网段**可达（`ping` / UDP 回环）。
- **测试**：`hil_transport` 在 x86 与 aarch64 各编译通过；UDP 回环收发一致。
- **交付确认点**：网段/端口/防火墙策略；下位机清理后磁盘余量。

### 阶段 1：`hil_transport` 通信库（1–2 天）
- [ ] `protocol.hpp`（HilHeader + 消息结构体，定长 POD，小端）。
- [ ] `UdpTransport`（send/recv，单播，可配端口/对端/周期）。
- [ ] `codec`（序列化 + magic/version/seq 校验 + 丢包/乱序统计）。
- **测试用例**：
  - T1.1 结构体大小/对齐：`static_assert(sizeof(HilHeader)==...)`，跨平台一致。
  - T1.2 回环收发：x86 发 → x86 收，字段逐位相等。
  - T1.3 跨架构：x86 发 → aarch64 收（下位机实机），`double`/`int64` 无字节序错误。
  - T1.4 丢包/乱序：注入丢包，seq 统计正确。
  - T1.5 周期：设 20ms，实测频率 50±5Hz。
- **交付确认点**：`hil_transport_test` 在两端通过；抓包（`tcpdump -i <iface> udp port 5500`）字段可读。

### 阶段 2：`hil_core` 核心摘取（2–4 天）
- [ ] `types.hpp`（共用数据结构）。
- [ ] `vehicle_model`（复用 `trailer_docking` `stepKinematics` 思路，Ackermann）。
- [ ] `trajectory_store`（全局轨迹设置/复位/下发/插值，对应 `rtk_map` 插值）。
- [ ] `planner`（摘取 `rtk_waypoint_follower` 规划核心，去 ROS）。
- [ ] `speed_controller`（摘取 `keyboard_speed_controller` 限速逻辑）。
- [ ] `controller`（简化 Ackermann 跟踪，输出 accel/steer/gear）。
- **测试用例**：
  - T2.1 车辆模型：给定 delta/v 积分，位姿轨迹解析正确（直线/圆弧）。
  - T2.2 轨迹存储：下发 N 点 → 存储 → 复位 → 再下发，插值与 `rtk_map` 一致。
  - T2.3 规划：固定 state + 全局轨迹 → 局部轨迹，与上位机 `rtk_waypoint_follower` 输出**逐点对比**（容差内）。
  - T2.4 控速：target_speed 阶跃 → 限速输出，与键盘节点一致。
  - T2.5 控制：跟踪圆弧 → steer 收敛，delta 在限幅内。
- **交付确认点**：`hil_core` 单元测试全过；与上位机对应模块输出一致性报告。

### 阶段 3：上位机桥接 `hil_gateway`（ROS2）（1–2 天）
- [ ] ROS2 节点：订阅 `/planning/trajectory`、`/rtk_nav/full_route`、`/gate/open`、`/localization/kinematic_state`、`/keyboard_speed/*` → 打包 UDP 发出。
- [ ] 订阅 UDP `VEHICLE_STATE`/`CONTROL_CMD` → 回注 ROS2 话题（开环记录模式）。
- [ ] `config/hil.yaml`：端口/周期/对端/消息开关。
- **测试用例**：
  - T3.1 话题→UDP：发 `/planning/trajectory`，UDP 收到对应 `LOCAL_PLAN`，字段正确。
  - T3.2 UDP→话题：注入 `VEHICLE_STATE`，`/localization/kinematic_state` 收到对应值。
  - T3.3 周期：各消息按配置频率收发，无堆积。
  - T3.4 闸机：`/gate/open` → `GATE_CMD` 事件包，seq 递增。
- **交付确认点**：`hil_gateway` 在 `aw_dev` 编译运行；`ros2 topic echo` 与 UDP 抓包对应。

### 阶段 4：下位机桥接 `hil_orin_node`（ROS1）+ 最小功能（2–3 天）
- [ ] ROS1 节点：UDP 收 `GLOBAL_TRAJ/LOCAL_PLAN/GATE_CMD/SPEED_CMD/VEHICLE_STATE` → 喂 `hil_core` → UDP 发 `CONTROL_CMD/VEHICLE_STATE`。
- [ ] ROS1 话题映射（`/hil/*`），可选裸 C++ 主程序（无 ROS）。
- [ ] 全局轨迹存储 / 闸机 / 规划 / 控速 / 控制输出 最小实现。
- **测试用例**：
  - T4.1 下位机收上位机 `GLOBAL_TRAJ` → 存储 → 规划输出与上位机一致。
  - T4.2 下位机收 `SPEED_CMD`（含键盘）→ 控速输出一致。
  - T4.3 下位机 `CONTROL_CMD` 回传上位机，字段正确。
  - T4.4 闸机指令下位机消费，状态更新。
  - T4.5 性能：20ms 周期下 CPU <30%、无丢包（`tegrastats` + seq 统计）。
- **交付确认点**：下位机实机运行；上位机↔下位机 UDP 双向抓包 + ROS1/ROS2 话题对应。

### 阶段 5：一致性对比可视化（地图编辑工具）（2–3 天）
- [ ] `gps_map_editor` 新增对比模式：读 UDP/文件 → `ControlFrame` + 预瞄/转弯半径叠加绘制。
- [ ] 一致性指标计算（`hil_core::consistency`）+ 报告输出。
- **测试用例**：
  - T5.1 绘制：上位机轨迹 + 下位机轨迹 + 预瞄圆叠加，无错位。
  - T5.2 指标：已知偏差输入 → RMS/max 计算正确。
  - T5.3 报告：生成 CSV/JSON，PASS/FAIL 阈值生效。
- **交付确认点**：地图编辑界面显示多端轨迹对比；报告可读。

### 阶段 6：实车回灌 / replay（远期，预留）
- [ ] 复用 `data_replay` / MCAP 链路，实车数据回灌 → 对比实车表现。
- （本期仅预留接口，不实现）

---

## 8. 测试与验证策略

- **单元测试**：`hil_core` / `hil_transport` 用 GTest，覆盖数据结构、编解码、算法逐点一致性。
- **集成测试**：上位机 ROS2 话题 ⇄ UDP ⇄ 下位机 ROS1 话题，`tcpdump` + `ros2 topic echo` + `rostopic echo` 三向对照。
- **性能测试**：下位机 `tegrastats`（CPU/GPU/内存/温度）、seq 丢包率、周期抖动。
- **一致性测试**：同输入下上位机 vs 下位机输出逐点对比（容差可配），生成报告。
- **每阶段交付**：可复现的测试命令 + 预期输出 + 实际结果，写入 `hil_debug_manual.md`。

---

## 9. 经验教训记录（随开发增量维护）

> 每阶段结束后追加：尝试了什么、遇到什么问题、根因、解决方案、可复用结论。

- （待开发中填写）

预置已知约束（来自既有工程）：
- 下位机磁盘紧张（ollama 37G），阶段 0 必须先清理。
- 下位机 ROS1 Noetic，**不能用 ROS2/Autoware 容器**；`hil_core`/`hil_transport` 必须零 ROS 依赖。
- `hil_core` 照 `trailer_docking_core` 范式：纯 struct/enum、可编译进嵌入式。
- 跨 x86/aarch64 通信必须显式小端 + 固定宽度类型，禁用平台相关类型。
- 上位机 `rtk_waypoint_follower` 直接发 `/control/command/gear_cmd`，实车前需审查（既有风险记录）。
- 地图编辑工具渲染层 x86-only，下位机只复用 `gme_core`。

---

## 10. 已确认决策（2026-12-23）

1. **通信传输**：✅ 首版 UDP 单播 + 单端口多路复用。后续再扩 TCP/共享内存/DDS。
2. **消息集合**：✅ 首版 8 类，**做成操作手册**，用户可手动维护、增加/修改消息类型。
3. **HiL 模式**：✅ 首版"开环记录"（下位机收 state 回 control，上位机不强行闭环）。闭环仿真作后续增强。
4. **共用源码管理**：✅ **核心算法部分共用**（`hil_core` 纯 C++），**外围模块/节点/接口单独摘取、专门管理**，明确区分"核心算法"与"环境配置"。
5. **下位机形态**：✅ **同时提供** ROS1 节点 + 纯 C++ 裸主程序（无 ROS），分步交用户验证充分。
6. **对比可视化**：✅ 地图编辑工具**新模式**（非独立新窗口）。
7. **下位机磁盘清理**：✅ **立即执行** ollama 清理（-37G）释放空间。

### 10.1 源码管理细化（基于决策 4）

**核心算法（共用，零 ROS）**：
- `hil_core/` — 车辆模型、轨迹存储、规划、控速、控制输出、一致性计算
- `hil_transport/` — UDP 结构体传输、编解码

**外围模块（平台相关，单独管理）**：
- 上位机：`rtk_hil/hil_gateway`（ROS2 桥接）、地图编辑工具对比模式
- 下位机：`hil_orin/hil_orin_node`（ROS1 桥接）+ `hil_main.cpp`（纯 C++ 裸主程序）

**管理方式**：
- `hil_core` + `hil_transport` 放独立目录，上位机 colcon 包 + 下位机 CMake 直接引用同一份源码。
- 外围模块各自独立，明确标注"平台外围，非核心算法"。
- 文档中标注每个模块是"核心算法"还是"环境配置"，避免混淆。

---

## 11. 风险与缓解

| 风险 | 影响 | 缓解 |
|------|------|------|
| 下位机磁盘不足 | 无法编译/部署 | 阶段 0 先清理 ollama（-37G） |
| 跨架构字节序/对齐 | 数据错误 | 定长 POD + 小端 + `static_assert` + 跨架构回环测试 |
| ROS1/ROS2 消息类型不一致 | 桥接字段错配 | `hil_core` 用自定义结构体，桥接层显式映射，不直接传 ROS 消息 |
| 上位机规划逻辑摘取失真 | 一致性对比失效 | 摘取时保留原算法，逐点单元测试对比上位机输出 |
| 网络丢包/抖动 | 控制不稳定 | seq 统计 + 周期可配 + 首版开环记录降低实时性要求 |
| 地图编辑工具 x86-only | 下位机无法绘制 | 下位机只复用 `gme_core`，绘制留上位机/地图工具 |

---

## 12. 下一步

确认第 10 节决策点后，从**阶段 0（环境基线）**开始，逐阶段实现 + 测试 + 交付确认。每阶段更新 `hil_debug_manual.md` 与本文档第 9 节经验教训。
