# HiL 系统数据流与架构设计

## 系统拓扑

```
┌─────────────────────────────────────────────────────────────────────┐
│                        NUC (192.168.100.1)                          │
│  ┌──────────────────────────────────────────────────────────────┐  │
│  │                    autoware_sim 容器                         │  │
│  │  ┌─────────────────────────────────────────────────────┐    │  │
│  │  │  ROS2 节点 (rtk_waypoint_follower, hil_gateway)     │    │  │
│  │  │  - 加载地图、规划全局轨迹                           │    │  │
│  │  │  - 发布 Odometry 到 hil_gateway                    │    │  │
│  │  │  - 不直接监听 MAP_REQUEST (由 Map Editor 绑定 5601) │    │  │
│  │  │  - 发送 GLOBAL_TRAJ/POSE_CMD 到 Orin              │    │  │
│  │  │  - 镜像 VEHICLE_STATE 到 Map Editor (5603)        │    │  │
│  │  └─────────────────────────────────────────────────────┘    │  │
│  └──────────────────────────────────────────────────────────────┘  │
│                              │                                       │
│                              │ UDP                                    │
│                              ↓                                       │
│  ┌──────────────────────────────────────────────────────────────┐  │
│  │  Map Editor (gps_map_editor)                                 │  │
│  │  - 监听 UDP 5603 接收 Docker + Orin 状态                    │  │
│  │  - 实时绘制轨迹对比图                                       │  │
│  │  - 计算横向偏差、航向偏差                                   │  │
│  └──────────────────────────────────────────────────────────────┘  │
│                              │                                       │
│                              │ MCAP 录制                             │
│                              ↓                                       │
│  ┌──────────────────────────────────────────────────────────────┐  │
│  │  Foxglove Studio (离线分析)                                  │  │
│  │  - 回放 MCAP 数据                                           │  │
│  │  - 时序曲线、偏差统计                                       │  │
│  └──────────────────────────────────────────────────────────────┘  │
└─────────────────────────────────────────────────────────────────────┘
                              │
                              │ 直连以太网 (RJ45)
                              ↓
┌─────────────────────────────────────────────────────────────────────┐
│                    Orin Nano 8G (192.168.100.2)                     │
│  ┌──────────────────────────────────────────────────────────────┐  │
│  │  hil_main_new (纯 C++，无 ROS)                               │  │
│  │  - 接收 GLOBAL_TRAJ (UDP 5600)                               │  │
│  │  - 接收 POSE_CMD (UDP 5600)                                  │  │
│  │  - 轨迹跟踪控制 (50 Hz 默认)                                 │  │
│  │  - 发送 VEHICLE_STATE 到 Map Editor (5603)                   │  │
│  │  - 发送 DIAG_SNAPSHOT 到 Map Editor (5603)                   │  │
│  └──────────────────────────────────────────────────────────────┘  │
└─────────────────────────────────────────────────────────────────────┘
```

## 端口分配

| 端口 | 监听方 | 发送方 | 用途 |
|------|--------|--------|------|
| 5600 | Orin `hil_main_new` | Docker `hil_gateway` | GLOBAL_TRAJ, POSE_CMD, CONTROL_CMD |
| 5601 | NUC Map Editor (Host) | Orin `hil_main_new` | MAP_REQUEST (Orin 启动时请求地图) |
| 5603 | NUC Map Editor | Docker + Orin | VEHICLE_STATE 对比镜像，MCAP 录制 |

## 静态架构

### Docker 侧 (ROS2)

**核心节点：**
- `rtk_waypoint_follower`：加载 HDMap，发布全局轨迹到 `/rtk_nav/full_route`
- `hil_gateway_node`：
  - 桥接 ROS2 ↔ UDP
  - 从 `/current_pose` 提取车辆状态，打包为 `VEHICLE_STATE`
  - 从 `/rtk_nav/full_route` 提取轨迹，分块发送 `GLOBAL_TRAJ`
  - 从 `/planning/trajectory` 提取局部规划，发送 `LOCAL_PLAN`
  - 监听 `MAP_REQUEST`，缓存地图并在启动后周期性重播 `GLOBAL_TRAJ`
  - 镜像 `VEHICLE_STATE` 到 Map Editor (5603) 用于对比

**数据源：**
- `/current_pose`：车辆位姿 (来自仿真或真实定位)
- `/rtk_nav/full_route`：全局轨迹 (2D 路径点序列)
- `/planning/trajectory`：局部规划 (短期轨迹)

**数据发布：**
- UDP 5600 → Orin：`GLOBAL_TRAJ`, `LOCAL_PLAN`, `POSE_CMD`
- UDP 5603 → Map Editor：`VEHICLE_STATE` (Docker 参考状态)

### Orin 侧 (纯 C++)

**核心模块：**
- `HilCore`：轨迹加载、局部路径提取、速度规划、曲率限速
- `UdpTransport`：接收 Docker 指令，发送控制输出与状态
- 控制循环：50 Hz (可配置)

**数据接收：**
- `GLOBAL_TRAJ` (type=1)：全局轨迹，分块传输
- `LOCAL_PLAN` (type=2)：Docker 局部规划 (开环模式下忽略)
- `POSE_CMD` (type=12)：Docker 注入的车辆位姿 (开环模式)

**数据发送：**
- UDP 5603 → Map Editor：
  - `VEHICLE_STATE` (type=5)：Orin 计算的车辆状态 (位置、速度、转向角)
  - `DIAG_SNAPSHOT` (type=13)：控制周期统计、地图状态、错误码
  - `CONTROL_CMD` (type=6)：控制指令 (可选)

### Map Editor 侧 (Qt GUI)

**核心功能：**
- `UdpReceiver`：监听 5603 端口，解析 `VEHICLE_STATE` (source_id=1 Docker, source_id=2 Orin)
- `HilCompareView`：双轨迹实时绘制
  - 红色虚线：Docker 参考轨迹
  - 蓝色实线：Orin 计算轨迹
  - 绿色短线：横向偏差 (垂直于轨迹，长度 = 偏差 × 缩放)
- `HilCompareStats`：实时计算均方根偏差、最大偏差、航向偏差

**数据消费：**
- UDP 5603 ← Docker + Orin：`VEHICLE_STATE`

## 动态数据流

### 启动阶段

```
1. Docker 启动 rtk_nav.launch.xml
   ↓
   rtk_waypoint_follower 加载 HDMap，发布全局轨迹
   hil_gateway 订阅 /current_pose, /rtk_nav/full_route
   hil_gateway 不直接监听 5601；5601 由 Map Editor (Host) 绑定
   ↓
2. Map Editor 启动 (build_hil/gps_map_editor)
   ↓
   绑定 UDP 5601 (MAP_REQUEST 服务器) 和 UDP 5603 (对比镜像接收)
   显示空白画布，等待数据
   ↓
3. Orin 启动 hil_main_new
   ↓
   发送 MAP_REQUEST 到 Map Editor:5601
   Map Editor 回复 MAP_META + GLOBAL_TRAJ (分块)
   Orin 重建轨迹，进入 WAIT_POSE 状态
   ↓
4. 用户在 RViz 点击 "Start Navigation"
   ↓
   Docker 仿真器开始发布 /current_pose
   hil_gateway 开始发送 POSE_CMD 到 Orin:5600
   Orin 收到位姿，进入 ACTIVE 状态
   ↓
5. Orin 进入稳态控制循环
   ↓
   每周期 (20 ms)：
   - 接收 POSE_CMD，更新车辆位姿
   - 从全局轨迹提取局部窗口 [s-10, s+60]
   - 计算预瞄点，规划速度、曲率
   - 更新车辆状态 (积分运动学模型)
   - 发送 VEHICLE_STATE + DIAG_SNAPSHOT 到 Map Editor:5603
   ↓
6. Docker 镜像状态
   ↓
   hil_gateway 从 /current_pose 提取状态
   打包 VEHICLE_STATE (source_id=1)
   发送到 Map Editor:5603
   ↓
7. Map Editor 绘制对比
   ↓
   收到 Docker + Orin 状态
   按 s (弧长) 配对样本
   绘制轨迹、计算偏差
   ↓
8. MCAP 录制 (可选)
   ↓
   用户手动运行 mcap_recorder.py 5603 /tmp/output.mcap
   监听 5603 端口，录制所有经过的 UDP 包
   生成 MCAP 文件，供 Foxglove 离线分析
```

### 稳态运行阶段

**控制循环 (Orin, 50 Hz)：**

```
接收:
  UDP 5600 ← POSE_CMD (Docker 仿真位姿)
  
处理:
  1. 更新车辆位姿 (x, y, theta, v)
  2. 从全局轨迹查询当前 s (弧长)
  3. 提取局部窗口 [s-10, s+60]
  4. 计算预瞄点 (v × T_preview，T_preview = 1.5 s)
  5. 规划速度：v = min(v_target, v_curve_cap, v_gate_cap)
  6. 规划转向：δ = atan2(2L sin(α), l_lookahead)
  7. 积分运动学：更新 x, y, theta, v
  
发送:
  UDP 5603 → VEHICLE_STATE (source_id=2)
  UDP 5603 → DIAG_SNAPSHOT (每 200 ms)
```

**状态镜像 (Docker, 跟随 Odometry 频率)：**

```
订阅:
  ROS2 /current_pose (nav_msgs/Odometry)
  
处理:
  1. 提取位置 (x, y, theta)
  2. 提取速度 (v)
  3. 提取转向角 (δ，如果有)
  
发送:
  UDP 5603 → VEHICLE_STATE (source_id=1)
```

**对比绘制 (Map Editor, 实时)：**

```
接收:
  UDP 5603 ← VEHICLE_STATE (Docker + Orin)
  
处理:
  1. 按 source_id 分离 Docker / Orin 样本
  2. 按 s (弧长) 配对样本 (容差 0.1 m)
  3. 计算横向偏差 = |y_orin - y_docker| (在 Frenet 坐标系)
  4. 计算航向偏差 = |theta_orin - theta_docker|
  5. 计算均方根偏差、最大偏差
  
绘制:
  - 红色虚线：Docker 轨迹 (s, y) 序列
  - 蓝色实线：Orin 轨迹 (s, y) 序列
  - 绿色短线：偏差可视化 (垂直于轨迹)
  - 实时统计文本：pair count, RMS, max
```

## 消息格式

### VEHICLE_STATE (80 字节)

```c
struct HilVehicleState {
    uint32_t magic;           // 0x48494C53 ("HILS")
    uint16_t version;         // 1
    uint16_t source_id;       // 1=Docker, 2=Orin
    int32_t seq;              // 序列号
    float x, y, theta;        // 位置、航向
    float v;                  // 速度 (m/s)
    float steer;              // 转向角 (rad)
    float s;                  // 弧长 (m)
    float kappa;              // 曲率 (1/m)
    float timestamp;          // 时间戳 (s)
    uint32_t flags;           // 状态标志
};
```

### GLOBAL_TRAJ (可变长，分块传输)

```c
// 头部 (24 字节)
struct GlobalTrajHeader {
    uint32_t magic;           // 0x47544A01 ("GTJ\1")
    uint16_t version;         // 1
    uint16_t total_chunks;    // 总块数
    uint32_t chunk_id;        // 当前块 ID
    uint32_t waypoint_count;  // 总航点数
    uint32_t segment_count;   // 段数
};

// 航点数据 (每块 ≤ 1400 字节)
struct GlobalTrajWaypoint {
    float x, y, z;            // 3D 位置
    float s;                  // 弧长
    float kappa;              // 曲率
    float speed_limit;        // 限速 (m/s)
    uint8_t poi_type;         // POI 类型
    uint8_t reserved[3];
};
```

### POSE_CMD (44 字节)

```c
struct HilPoseCmd {
    uint32_t magic;           // 0x4850434D ("HPCM")
    uint16_t version;         // 1
    uint16_t reserved;
    float x, y, theta;        // 位置、航向
    float v;                  // 速度
    float steer;              // 转向角
    float timestamp;          // 时间戳
};
```

### DIAG_SNAPSHOT (112 字节头部 + N × 32 字节点数据)

```c
struct HilDiagSnapshot {
    uint32_t magic;           // 0x48444941 ("HDIA")
    uint16_t version;         // 1
    uint16_t state;           // 0=WAIT_MAP, 1=WAIT_POSE, 2=ACTIVE, 3=STALE
    uint32_t rx_count;        // 接收计数
    uint32_t tx_count;        // 发送计数
    uint32_t loop_count;      // 循环计数
    uint32_t error_count;     // 错误计数
    uint32_t point_count;     // 后续点数据数量
    // ... 后续 point_count × 32 字节的点数据
};
```

## 采样率配置

### Orin 侧

**控制频率 (`control_freq_hz`)：**
- 命令行参数 4：`./hil_main_new <peer_ip> <peer_port> <local_port> <mirror_ip> <mirror_port> <control_freq_hz>`
- 默认 50 Hz
- 决定控制循环执行频率

**状态镜像频率 (`state_mirror_hz`)：**
- 命令行参数 13：`./hil_main_new ... <max_steer_deg> <state_mirror_hz>`
- 默认 0 (跟随控制频率)
- 独立于控制频率，可单独降低镜像频率以减少网络负载
- 例：`state_mirror_hz=20.0` → VEHICLE_STATE 以 20 Hz 发送

### Docker 侧

**状态镜像频率 (`state_mirror_hz`)：**
- Launch 参数：`hil_state_mirror_hz:=50.0`
- 默认 0 (跟随 Odometry 发布频率)
- 在 `hil_gateway_node.cpp` 中节流 `odomCallback`

**建议配置：**
- 控制频率 50 Hz，状态镜像 50 Hz：完整数据，适合调试
- 控制频率 50 Hz，状态镜像 20 Hz：减少网络负载，适合长时间运行
- 控制频率 100 Hz，状态镜像 50 Hz：高频控制，但降低镜像以节省带宽

## 启动脚本

### `tools/hil_start_all.sh`

**功能：**
- 预检查：网络、端口、Docker、地图文件
- 启动 Docker RTK + HiL launch
- 启动 Map Editor
- 打印 Orin 启动命令和 MCAP 录制指令

**用法：**
```bash
# 基本用法
./tools/hil_start_all.sh

# 跳过 Orin 启动提示 (假设 Orin 已运行)
./tools/hil_start_all.sh --skip-orin

# 不启动 Docker (假设已在运行)
./tools/hil_start_all.sh --no-launch

# 自定义采样率
STATE_MIRROR_HZ=20 ./tools/hil_start_all.sh
```

**启动后操作：**
1. 在 RViz 中点击 "Start Navigation"
2. 在 Orin SSH 窗口启动：
   ```bash
   /home/jetson/hil_main_new 192.168.100.1 5600 5600 192.168.100.1 5603 50.0 35.0 50.0
   ```
3. 录制 MCAP：
   ```bash
   python3 hil_gateway/tools/mcap_recorder.py 5603 /tmp/hil_compare.mcap --stats-seconds 10
   ```

## 常见问题

**Q: 为什么 Map Editor 看不到轨迹？**
A: 检查：
1. Docker `hil_gateway` 是否在运行 (`docker exec autoware_sim ps aux | grep hil_gateway`)
2. Map Editor 是否启动 (`ss -ulpn | grep 5603`)
3. 用户在 RViz 是否点击了 "Start Navigation"

**Q: 为什么只有 Docker 轨迹，没有 Orin 轨迹？**
A: 检查：
1. Orin `hil_main_new` 是否在运行 (`ps -ef | grep hil_main`)
2. Orin 日志是否显示 `[STATE]` 输出 (`tail -f /tmp/hil_orin.log`)
3. 网络是否连通 (`ping 192.168.100.1` from Orin)

**Q: 为什么偏差很大？**
A: 可能原因：
1. Docker 在开环模式下运行 (Orin 不受 Docker 局部规划影响)
2. Orin 的预瞄时间、速度规划参数与 Docker 不一致
3. 车辆模型参数不匹配 (轴距、轮距)

**Q: 如何提高采样率？**
A: 修改启动参数：
- Orin：命令行参数 13 (`state_mirror_hz`)
- Docker：Launch 参数 `hil_state_mirror_hz`

注意：过高的采样率可能导致网络拥塞，建议 ≤ 100 Hz。

## 参考文档

- `docs/HIL_CLEAN_START_GUIDE.md`：完整启动指南
- `docs/HIL_STARTUP_AND_DEBUG_GUIDE1228.md`：当前状态与问题记录
- `docs/hil_network_setup_journey.md`：网络配置历史与弯路
- `docs/hil_debug_manual.md`：调试手册
