# HiL 系统架构与开发状态

**版本**: v1.0
**日期**: 2026-12-29
**分支**: feature/rtk-navigation (local-rtk), dev/gps-map-editor-yaml (gps_map_editor)

---

## 一、编译环境

### 1.1 构建工具链

| 组件 | 构建环境 | 架构 | 编译器 | 构建方式 |
|------|---------|------|--------|---------|
| **hil_gateway** | Docker `aw_dev` | x86_64 | GCC 13.3 | `colcon build` (ROS 2 包) |
| **rtk_planner** | Docker `aw_dev` | x86_64 | GCC 13.3 | `colcon build` (链接 hil_core) |
| **Map Editor** | Docker `aw_dev` | x86_64 | GCC 13.3 | `cd build_hil && cmake .. && make` |
| **hil_orin** | Orin 目标机 | aarch64 | GCC 9.4 | `cd build && cmake .. && make` |

### 1.2 代码仓库结构

```
/home/wayne/.cache/awtest/ws/autoware/src/
├── local-rtk/                          # Git: feature/rtk-navigation
│   ├── hil_transport/                  # UDP 传输库 (跨平台)
│   │   ├── include/hil_transport/
│   │   │   ├── protocol.hpp            # 报文结构定义 (HilHeader 24B + Payload)
│   │   │   ├── codec.hpp               # 编解码函数
│   │   │   └── transport.hpp           # UdpTransport 类
│   │   └── src/udp_transport.cpp
│   ├── hil_core/                       # 核心算法库 (跨平台)
│   │   ├── include/hil_core/
│   │   │   ├── trajectory_store.hpp    # 全局轨迹缓存
│   │   │   ├── planner.hpp             # 局部规划 + 弯道限速
│   │   │   ├── controller.hpp          # 横向控制 (预瞄跟踪)
│   │   │   ├── speed_controller.hpp    # 纵向控制 (速度 PID)
│   │   │   ├── vehicle_model.hpp       # 运动学单车模型
│   │   │   └── vehicle_config_loader.hpp  # 参数加载器
│   │   ├── config/vehicle_params.conf  # 车辆参数 (单一数据源)
│   │   └── src/                        # 各模块实现
│   ├── hil_gateway/                    # Docker 侧 ROS 2 网关节点
│   │   ├── src/hil_gateway_node.cpp    # 主节点
│   │   ├── launch/hil_gateway.launch.py
│   │   ├── tools/
│   │   │   ├── mcap_recorder.py        # MCAP 录制工具
│   │   │   └── hil_compare_hub.cpp     # 对比数据汇聚
│   │   └── config/
│   ├── hil_orin/                       # Orin 侧纯 C++ 程序
│   │   ├── src/hil_main.cpp            # 主程序 (50Hz 控制循环)
│   │   ├── include/
│   │   ├── CMakeLists.txt
│   │   └── tools/
│   ├── rtk_planner/                    # Docker 侧 RTK 规划节点
│   ├── rtk_waypoint_follower/          # Docker 侧航点跟踪
│   ├── rtk_map/                        # HDMap 加载与工具
│   ├── rtk_demos/                      # Launch 文件 + RViz 配置
│   └── tools/
│       └── hil_start_all.sh            # 参考启动脚本
│
├── local/tools/gps_map_editor/         # Git: dev/gps-map-editor-yaml
│   ├── src/                            # Qt/OpenGL 源码
│   ├── map/                            # .hdmap 地图文件
│   │   └── demo_waypoints_debug_match1212.hdmap
│   ├── build_hil/                      # HiL 模式编译输出
│   └── .deps/root/usr/lib/x86_64-linux-gnu/  # 预编译依赖
```

### 1.3 代码编译流程

**Map Editor 编译** (Docker `aw_dev`):
```bash
docker exec -it aw_dev bash
cd /home/aw/ws/autoware/src/local/tools/gps_map_editor
mkdir -p build_hil && cd build_hil
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
# 输出: build_hil/gps_map_editor
```

**hil_gateway + rtk_planner 编译** (Docker `aw_dev`):
```bash
docker exec -it aw_dev bash
cd /home/aw/ws/autoware
source /opt/ros/jazzy/setup.bash
colcon build --packages-select hil_core hil_transport hil_gateway rtk_planner --symlink-install
source install/setup.bash
```

**hil_orin 编译** (Orin 目标机):
```bash
# 1. 从 NUC 传输代码
scp -r /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_orin/ \
      /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_core/ \
      /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_transport/ \
      jetson@192.168.100.2:~/hil_src/

# 2. 在 Orin 上编译
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2
cd ~/hil_src/hil_orin
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
# 输出: build/hil_main_new
```

---

## 二、静态设计

### 2.1 软件架构

#### 系统分层

```
┌─────────────────────────────────────────────────────────────────┐
│                    NUC (x86_64)                                 │
│                                                                 │
│  ┌─── Docker autoware_sim (host 网络) ───────────────────────┐ │
│  │  ROS 2 Jazzy + CycloneDDS                                  │ │
│  │  ┌──────────────────────┐  ┌────────────────────────────┐ │ │
│  │  │ rtk_waypoint_follower│  │ hil_gateway_node           │ │ │
│  │  │ rtk_planner          │  │   - GLOBAL_TRAJ 发送       │ │ │
│  │  │ (全局轨迹规划)       │  │   - POSE_CMD 注入          │ │ │
│  │  │                      │  │   - MAP_REQUEST 服务:5601  │ │ │
│  │  │ 发布:                │  │   - VEHICLE_STATE 镜像     │ │ │
│  │  │  /rtk_nav/full_route │──│──> :5600 → Orin            │ │ │
│  │  │  /current_pose       │  │   → :5603 → Map Editor     │ │ │
│  │  └──────────────────────┘  └────────────────────────────┘ │ │
│  │  ┌──────────────────────┐                                  │ │
│  │  │ RViz2 (rtk_rviz_     │  OperationMode 按钮            │ │
│  │  │  plugin)             │  Reset 按钮 / 键盘车速         │ │
│  │  └──────────────────────┘                                  │ │
│  └─────────────────────────────────────────────────────────────┘ │
│                                                                 │
│  ┌─── 宿主机进程 ──────────────────────────────────────────────┐ │
│  │  gps_map_editor (Qt/OpenGL)                                │ │
│  │  - 加载 .hdmap 地图                                         │ │
│  │  - UDP :5603 监听 (Docker/Orin 镜像)                       │ │
│  │  - 实时对比曲线 (蓝=Docker, 红=Orin)                       │ │
│  │  - 状态栏: 数据频率, 偏差 RMS                              │ │
│  └─────────────────────────────────────────────────────────────┘ │
│                          ↕ UDP (RJ45 直连)                      │
├─────────────────────────────────────────────────────────────────┤
│                    Orin Nano 8G (aarch64)                       │
│                                                                 │
│  ┌─── hil_main_new (纯 C++17, 无 ROS) ───────────────────────┐ │
│  │  接收层 (UDP :5600)                                        │ │
│  │  - GLOBAL_TRAJ 接收 (分块重组)                             │ │
│  │  - POSE_CMD 注入 (injected 模式)                           │ │
│  │  - MAP_REQUEST 发送 (启动时 → :5601)                       │ │
│  │                                                             │ │
│  │  控制层 (50 Hz 主循环)                                     │ │
│  │  - TrajectoryStore: 全局轨迹缓存                           │ │
│  │  - Planner: 局部轨迹提取 + apply_curve_speed_limit()       │ │
│  │  - SpeedController: 速度限制 + PID                         │ │
│  │  - Controller: 横向控制 (预瞄跟踪)                         │ │
│  │  - VehicleModel: 运动学积分                                │ │
│  │                                                             │ │
│  │  输出层                                                    │ │
│  │  - VEHICLE_STATE 镜像 → :5603                              │ │
│  │  - CONTROL_CMD 回传 → :5600 (可选)                         │ │
│  │  - DIAG_SNAPSHOT → :5603 (调试用)                          │ │
│  └─────────────────────────────────────────────────────────────┘ │
└─────────────────────────────────────────────────────────────────┘
```

#### 核心算法同源设计

**设计原则**: Docker 中验证的算法摘取到 Orin，消除"两份实现"的漂移风险。

```
Docker (ROS 2 节点)                  Orin (纯 C++)
─────────────────                    ─────────────
rtk_planner/                         hil_core/ (共享库)
├─ apply_curve_speed_limit()  <==   ├─ apply_curve_speed_limit()
├─ extract_local_trajectory()  <==  ├─ Planner::plan()
└─ controller (MPC/LQR)            └─ Controller (预瞄跟踪)
                                       ↑ 算法不同，预期差异

hil_gateway/                         hil_orin/
├─ GLOBAL_TRAJ 序列化         <==   ├─ ChunkReassembler
└─ POSE_CMD 注入              <==   └─ 位姿接收与状态更新
```

**当前状态**:
- `hil_core` 作为独立静态库，被 `hil_orin` 和 `rtk_planner` 共同链接
- 弯道限速算法 (`apply_curve_speed_limit`) 已统一到 `hil_core`
- 车辆参数统一到 `hil_core/config/vehicle_params.conf`
- 横向控制算法不同 (Docker: MPC/LQR, Orin: 预瞄跟踪)，这是预期差异

### 2.2 网络架构

#### 物理拓扑

```
┌──────────────────────────────────────────────┐
│  NUC (wayne-NUC)                             │
│  ├─ wlan0: 172.16.21.250/23 (办公 WiFi)     │
│  └─ enp88s0: 192.168.100.1/24 (直连 Orin)   │
└──────────────────────────────────────────────┘
               ↕ RJ45 以太网直连
┌──────────────────────────────────────────────┐
│  Orin (jetson@nano8g)                        │
│  ├─ eth0:  192.168.100.2/24 (永久 NM 配置)  │
│  └─ wlan0: 172.16.21.112/23 (备用 WiFi)     │
└──────────────────────────────────────────────┘
```

**网络配置**:

| 设备 | 接口 | IP | 子网 | 网关 | 用途 |
|------|------|-----|------|------|------|
| NUC | enp88s0 | 192.168.100.1 | /24 | 无 | UDP 控制平面 |
| NUC | wlan0 | 172.16.21.250 | /23 | 172.16.20.1 | DDS 多播 |
| Orin | eth0 | 192.168.100.2 | /24 | 无 | UDP 控制平面 |
| Orin | wlan0 | 172.16.21.112 | /23 | 172.16.20.1 | 备用/SSH |

**Orin eth0 永久配置** (已通过 NetworkManager):
```bash
sudo nmcli connection modify eth0 \
  connection.autoconnect yes \
  ipv4.method manual \
  ipv4.addresses 192.168.100.2/24 \
  ipv4.never-default yes \
  ipv6.method ignore
```

**NUC enp88s0 临时配置** (重启后需重新配置):
```bash
sudo ip addr add 192.168.100.1/24 dev enp88s0
sudo ip link set enp88s0 up
```

#### 通信协议

**应用层**: HiL 自定义 UDP 协议 (`hil_transport/protocol.hpp`)

```
报文结构: HilHeader (24B) + Payload (变长)

HilHeader:
  magic:       uint32  0x48494C31 ("HIL1")
  version:     uint16  协议版本
  msg_type:    uint16  消息类型枚举
  seq:         uint32  单调序列号
  timestamp_us: int64  发送时间戳 (微秒)
  source_id:   uint16  1=Docker, 2=Orin, 3=MapEditor
  payload_len: uint16  载荷字节数

消息类型:
  GLOBAL_TRAJ  = 1   Docker → Orin: 全局轨迹 (分块传输)
  LOCAL_PLAN   = 2   Docker → Orin: 局部规划轨迹
  GATE_CMD     = 3   Docker → Orin: 闸机控制
  SPEED_CMD    = 4   Docker → Orin: 速度指令
  VEHICLE_STATE= 5   Orin → Docker: 车辆状态 (80B)
  CONTROL_CMD  = 6   Orin → Docker: 控制指令
  CTRL_FRAME   = 7   Orin → Docker: 控制帧
  SYNC         = 8   双向: 同步/心跳
  MAP_META     = 9   MapEditor → All: 地图元数据
  MAP_REQUEST  = 10  Orin → Docker: 请求全局轨迹
  GATE_POINTS  = 11  MapEditor → All: 闸机停车点
  POSE_CMD     = 12  Docker → Orin: 位姿注入 (injected 模式)
  DIAG_SNAPSHOT= 13  Orin → Mirror: 诊断快照

分块传输:
  大报文 (>1400B) 自动分块，每块携带:
    total_chunks: uint32
    chunk_index:  uint32
    msg_id:       uint32 (同一消息的分块 ID)
```

#### 端口分配

| 端口 | 方向 | 绑定方 | 用途 |
|------|------|--------|------|
| **5600** | Docker ↔ Orin | Orin | 控制平面 (GLOBAL_TRAJ, POSE_CMD, CONTROL_CMD) |
| **5601** | Orin → NUC | Map Editor (Host) | 地图请求 (MAP_REQUEST → Map Editor 回复 MAP_META + GLOBAL_TRAJ) |
| **5603** | Docker + Orin → NUC | Map Editor / MCAP recorder | 对比镜像 (VEHICLE_STATE, DIAG_SNAPSHOT) |

**历史端口迁移**: 5500/5501/5503 → 5600/5601/5603 (规避孤儿 socket 记录)

#### DDS 配置

CycloneDDS 用于 Docker 容器内 ROS 2 节点间通信:

```xml
<!-- /home/wayne/.cache/awtest/cyclonedds-wlan.xml -->
<!-- 容器内挂载为 /cyclonedds.xml -->
<CycloneDDS>
  <Domain>
    <General>
      <Interfaces><NetworkInterface name="wlan0"/></Interfaces>
      <AllowMulticast>true</AllowMulticast>
    </General>
  </Domain>
</CycloneDDS>
```

环境变量: `CYCLONEDDS_URI=file:///cyclonedds.xml`

### 2.3 功能架构与模块接口

#### Docker 侧模块

**hil_gateway (ROS 2 节点)**:
- **线程模型**: 单线程，基于 ROS 2 定时器回调
- **参数**:
  - `target_ip`: Orin IP (默认 192.168.100.2)
  - `target_port`: Orin 控制端口 (默认 5600)
  - `mirror_ip`: 镜像目标 IP (默认 127.0.0.1)
  - `mirror_port`: 镜像端口 (默认 5603)
  - `global_traj_resend_hz`: 轨迹重发频率 (默认 0.033 Hz = 30s)
- **订阅**:
  - `/rtk_nav/full_route` (nav_msgs/Path) → 转换为 GLOBAL_TRAJ
  - `/current_pose` (geometry_msgs/PoseStamped) → 转换为 POSE_CMD
- **发布**:
  - UDP :5600 → Orin (GLOBAL_TRAJ, POSE_CMD)
  - UDP :5603 → Map Editor (VEHICLE_STATE 镜像)

**注意**: Map Editor (Host 侧) 绑定 UDP 5601 监听 MAP_REQUEST，并直接回复 MAP_META + GLOBAL_TRAJ，不再经过 Docker hil_gateway。

**RViz2 插件 (rtk_rviz_plugin)**:
- OperationMode 按钮 (INIT/STOP/AUTO)
- Reset 按钮 (重置到轨迹起点)
- 键盘车速控制

#### Orin 侧模块

**hil_main (纯 C++ 程序)**:
- **线程模型**: 单线程，50 Hz 固定周期主循环
- **参数** (命名参数格式):
  - `--peer-ip`: 上位机 IP (默认 192.168.100.1)
  - `--peer-port`: 上位机控制端口 (默认 5600)
  - `--local-port`: 本地绑定端口 (默认 5600)
  - `--mirror-ip`: 对比镜像目标 (默认空=禁用)
  - `--mirror-port`: 对比镜像端口 (默认 5603)
  - `--freq`: 控制循环频率 (默认 50 Hz)
  - `--a-lat-max`: 弯道侧向加速度限制 (默认 1.0 m/s^2)
  - `--mode`: injected 或 autonomous (默认 autonomous)
  - `--config`: 车辆参数配置文件路径

**核心算法模块** (`hil_core/`):
- `TrajectoryStore`: 全局轨迹缓存，支持分段/拼接
- `Planner`: 局部轨迹规划，应用弯道限速
- `Controller`: 横向控制 (预瞄跟踪算法)
- `SpeedController`: 纵向控制 (速度 PID + 加速度限制)
- `VehicleModel`: 运动学单车模型积分
- `VehicleConfigLoader`: 从 `vehicle_params.conf` 加载参数

#### Map Editor 模块

**gps_map_editor (Qt/OpenGL 应用)**:
- **线程模型**: 单线程 GUI 事件循环
- **命令行参数**:
  - 位置参数: `.hdmap` 地图文件路径
  - `--hil-port`: 对比监听端口 (默认 5603)
  - `--hil-map-port`: MAP_REQUEST 服务端口 (备用)
- **HiL 对比模式**:
  - UDP 监听 :5603，接收 VEHICLE_STATE
  - source_id=1: Docker (蓝色曲线)
  - source_id=2: Orin (红色曲线)
  - 实时绘制轨迹 + 状态栏频率显示

---

## 三、动态设计

### 3.1 模块依赖关系

```
[启动顺序依赖]
Docker (hil_gateway) ──> Map Editor ──> Orin

[数据依赖]
Orin 依赖 Docker 的 GLOBAL_TRAJ (启动时发 MAP_REQUEST 请求)
Map Editor 依赖 Docker + Orin 的 VEHICLE_STATE (用于实时对比)
Docker 依赖 RViz 的 OperationMode (用户点击 AUTO 后才发布 POSE_CMD)
```

### 3.2 调用时序

#### 完整启动时序

```
T=0s   [Host] 运行 hil_interlocked_start.sh
T=1s   清理旧进程 (Docker 内、Orin 上、本地 Map Editor)
T=3s   创建/启动 Docker 容器 autoware_sim
T=5s   启动 Docker 内 ROS 2 launch (rtk_nav.launch.xml)
         ├─ 加载 lanelet2 地图 + hdmap 地图
         ├─ 启动 RTK 导航栈
         ├─ 启动 hil_gateway (发送 GLOBAL_TRAJ/POSE_CMD 到 Orin)
         └─ 启动 RViz2
T=15s  验证 Docker 就绪 (日志: "hil_gateway started")
T=18s  启动 Map Editor (加载 .hdmap, 绑定 UDP 5601 + 5603)
T=22s  验证 Map Editor 就绪 (日志: "MAP_REQUEST server listening on :5601")
T=25s  SSH 启动 Orin hil_main_new
         ├─ 配置 socket buffer (rmem_max=16MB)
         ├─ 绑定 UDP 5600
         ├─ 发送 MAP_REQUEST 到 192.168.100.1:5601 (Map Editor)
         └─ 进入 50 Hz 主循环
T=30s  Orin 收到 MAP_META + GLOBAL_TRAJ 回复 (Map Editor 响应)
T=32s  验证数据流 (Docker mirror + Orin [STATE] 日志)
T=35s  脚本完成，用户操作 RViz
```

#### 运行时数据流

**Docker → Orin (控制指令)**:
```
[RTK 规划栈] --/rtk_nav/full_route--> [hil_gateway]
                                         ↓
                                  GLOBAL_TRAJ 分块序列化
                                         ↓
                                  UDP :5600 --> [Orin :5600]
                                         ↓
                                  [ChunkReassembler]
                                         ↓
                                  [TrajectoryStore]
                                         ↓
                                  [Planner] --局部轨迹--> [Controller]
```

**Docker → Orin (位姿注入, injected 模式)**:
```
[仿真器/Autoware] --/current_pose--> [hil_gateway]
                                         ↓
                                  POSE_CMD 序列化
                                         ↓
                                  UDP :5600 --> [Orin :5600]
                                         ↓
                                  [更新 VehicleState]
                                         ↓
                                  [Controller] 使用新位姿
```

**Orin → Map Editor (对比数据)**:
```
[Orin 控制循环] --50 Hz--> VEHICLE_STATE 编码
                                ↓
                          UDP :5603 --> [Map Editor :5603]
                                              ↓
                                        [CompareMode]
                                              ↓
                                        绘制轨迹曲线
```

**Docker → Map Editor (镜像数据)**:
```
[Orin VEHICLE_STATE] --50 Hz--> [hil_gateway 接收]
                                      ↓
                                mirror 转发
                                      ↓
                                UDP :5603 --> [Map Editor :5603]
```

#### Orin 内部控制时序 (50 Hz)

```
每 20ms 周期:
├─ T+0ms   排空接收队列 (GLOBAL_TRAJ, POSE_CMD, CONTROL_CMD)
│           └─ 最多 4096 包或 5ms 超时
├─ T+1ms   局部规划: Planner::plan()
│           ├─ 从当前 s 位置提取 [s-10m, s+60m] 轨迹段
│           ├─ 弯道限速: v_max = sqrt(a_lat_max * R)
│           └─ 生成局部轨迹点
├─ T+3ms   纵向控制: SpeedController::update()
│           ├─ 目标速度 = min(地图限速, 弯道限速, 用户输入)
│           ├─ PID 计算加速度
│           └─ 输出 accel_cmd
├─ T+5ms   横向控制: Controller::compute_control()
│           ├─ 计算横向误差 (cross-track error)
│           ├─ 计算航向误差 (heading error)
│           ├─ 预瞄点控制律: steer = k1*e_lat + k2*e_heading
│           └─ 输出 steer_cmd
├─ T+7ms   车辆模型: VehicleModel::integrate() (autonomous 模式)
│           ├─ 积分速度: v += accel * dt
│           ├─ 积分位置: x += v*cos(theta)*dt
│           ├─ 积分位置: y += v*sin(theta)*dt
│           └─ 积分航向: theta += (v/L)*tan(steer)*dt
├─ T+9ms   发送状态: VEHICLE_STATE, CONTROL_CMD
│           ├─ 镜像到 :5603 (Map Editor)
│           └─ 回传到 :5600 (Docker, 可选)
└─ T+20ms  等待下一周期
```

### 3.3 时间同步与数据同步

#### 当前同步机制

1. **轨迹同步**: Docker 每 30s 重发 GLOBAL_TRAJ，Orin 通过 `s` (弧长) 索引轨迹点
2. **位姿同步 (injected 模式)**: Docker 通过 POSE_CMD 强制注入位姿到 Orin，保证位置一致
3. **位姿同步 (autonomous 模式)**: Orin 使用内部 VehicleModel 积分，位置会随时间漂移

#### 数据校验

- **MAP_REQUEST 校验**: MAP_META 包含 scene_id + checksum (Orin 侧未强制校验)
- **VEHICLE_STATE 频率校验**: Map Editor 状态栏显示接收频率
- **轨迹段对齐**: 按 `s` 弧长最近邻匹配，阈值 5.0m

#### 已知限制

- 无全局时钟同步 (PTP/NTP)
- 轨迹配对依赖 `s` 索引而非时间戳
- 模式 A (injected) 无法验证 Orin 自身车辆模型精度
- 模式 B (autonomous) 漂移累积，难以逐点对比

---

## 四、当前开发状态

### 4.1 已完成 (已验证)

| 功能 | 验证状态 | 备注 |
|------|---------|------|
| UDP 协议 (hil_transport) | 已验证 | 单元测试通过 |
| 端口迁移 55xx → 56xx | 已验证 | 规避孤儿 socket |
| 弯道限速算法 (hil_core) | 已验证 | Docker + Orin 共享 |
| 车辆参数统一 (vehicle_params.conf) | 已验证 | 单一数据源 |
| Orin 命名参数解析 | 已验证 | --peer-ip 等 |
| Map Editor 实时对比 | 部分验证 | 配对算法可用，可视化阈值待优化 |
| MCAP 录制工具 | 已验证 | schema 注册已修复 |
| 互锁启动脚本 | 已验证 | 语法正确，功能完整 |
| Docker → Orin GLOBAL_TRAJ | 已验证 | 分块传输正常 |
| Docker → Orin POSE_CMD | 已验证 | injected 模式可用 |
| Orin → Map Editor 镜像 | 已验证 | 50 Hz VEHICLE_STATE |

### 4.2 部分完成 (需进一步验证)

| 功能 | 当前状态 | 待完成项 |
|------|---------|---------|
| 算法同源 | hil_core 共享弯道限速 | Docker rtk_planner 横向控制未完全切换到 hil_core |
| 轨迹同步精度 | 依赖 s 索引 | 无时间戳对齐 |
| MAP_META 校验 | checksum 字段已定义 | Orin 侧未强制校验 |
| Map Editor 频率告警 | 频率统计已实现 | 未触发自动告警 |
| 闸机交互 | GATE_CMD 协议已定义 | Orin 侧 GATE_CMD 处理器未实现 |

### 4.3 已知差异 (预期)

| 差异项 | Docker | Orin | 说明 |
|--------|--------|------|------|
| 横向控制 | MPC/LQR | 预瞄跟踪 | 算法不同，预期有偏差 |
| 操作系统 | Linux (x86_64) | JetPack 5.1 (aarch64) | 编译器差异 |
| 中间件 | ROS 2 Jazzy | 无 ROS | Orin 纯 C++ |
| 车辆模型 | 仿真器内置 | 运动学单车模型 | 精度不同 |

---

## 五、车辆参数配置

**单一数据源**: `hil_core/config/vehicle_params.conf`

```ini
# 运动学单车模型参数 (sample_vehicle_description 默认值)
wheelbase = 2.79          # 前后轴距 (m)
max_steer = 0.70          # 最大转向角 (rad, ~40度)
max_velocity = 10.0       # 最大速度 (m/s)
max_accel = 2.0           # 最大加速度 (m/s^2)
min_velocity = -2.0       # 最小速度/倒车 (m/s)

# 弯道限速
a_lat_max = 1.0           # 侧向加速度限制 (m/s^2)
a_lon_brake = 0.8         # 入弯减速 (m/s^2)
a_lon_accel = 0.8         # 出弯加速 (m/s^2)

# 预瞄距离 (速度自适应: preview = 2.0 + 1.5 * |v|, 范围 [4, 20])
preview_min = 4.0         # 最小预瞄距离 (m)
preview_max = 20.0        # 最大预瞄距离 (m)
preview_gain = 1.5        # 预瞄增益 (m per m/s)
```

---

## 六、关键文件索引

| 文件 | 路径 | 用途 |
|------|------|------|
| 协议定义 | `hil_transport/include/hil_transport/protocol.hpp` | 报文结构、消息类型 |
| 核心算法 | `hil_core/include/hil_core/*.hpp` | 轨迹、规划、控制、车辆模型 |
| 车辆参数 | `hil_core/config/vehicle_params.conf` | 参数单一数据源 |
| Docker 网关 | `hil_gateway/src/hil_gateway_node.cpp` | ROS 2 ↔ UDP 桥接 |
| Docker 启动 | `hil_gateway/launch/hil_gateway.launch.py` | 网关 launch 文件 |
| Orin 主程序 | `hil_orin/src/hil_main.cpp` | 50 Hz 控制循环 |
| MCAP 录制 | `hil_gateway/tools/mcap_recorder.py` | UDP → MCAP |
| 互锁启动 | `/home/wayne/hil_interlocked_start.sh` | 完整系统启动 |
| 参考启动 | `tools/hil_start_all.sh` | 分步启动参考 |
| 地图文件 | `gps_map_editor/map/demo_waypoints_debug_match1212.hdmap` | HDMap 格式 |
| DDS 配置 | `/home/wayne/.cache/awtest/cyclonedds-wlan.xml` | CycloneDDS 网络 |

---

**文档结束**
