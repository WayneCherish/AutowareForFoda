# SiLPiLHiL 架构与开发状态报告

**生成时间**: 2026-12-29  
**当前分支**: feature/rtk-navigation (local-rtk), dev/gps-map-editor-yaml (gps_map_editor)

---

## 一、编译环境

### 1.1 构建工具链

| 组件 | 构建环境 | 编译器 | CMake 版本 | 构建命令 |
|------|---------|--------|-----------|---------|
| **Map Editor** | Docker `aw_dev` (x86_64) | GCC 11+ | 3.28.3 | `cd build_hil && cmake .. && make -j$(nproc)` |
| **hil_orin** | Orin 目标机 (aarch64) | GCC 9.4+ | 3.16+ | `mkdir build && cd build && cmake .. && make -j$(nproc)` |
| **hil_gateway** | Docker `aw_dev` (x86_64) | GCC 11+ | 3.28.3 | ROS 2 包构建，通过 `colcon build` |

### 1.2 关键依赖

**Map Editor (x86_64)**:
- GLFW 3.3+, OpenGL 3.3+
- pugixml (地图解析)
- 预编译依赖路径: `.deps/root/usr/lib/x86_64-linux-gnu/`

**hil_orin (aarch64)**:
- 纯 C++17 标准库，无 ROS 依赖
- pthread (多线程支持)
- 可选: `hil_core` 车辆参数配置文件 (`vehicle_params.conf`)

### 1.3 代码传输流程

```
[Host: wayne-NUC]
  └─> 编辑代码 (/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/)
      └─> Docker aw_dev 内编译 Map Editor (x86_64)
      └─> SCP 传输到 Orin:
          scp -r hil_orin/ hil_core/ hil_transport/ \
              jetson@192.168.100.2:~/hil_src/
          └─> Orin 上直接编译:
              cd ~/hil_src/hil_orin
              mkdir build && cd build
              cmake .. && make -j$(nproc)
```

---

## 二、静态设计

### 2.1 软件架构

#### 2.1.1 系统分层

```
┌─────────────────────────────────────────────────────────────┐
│                    上位机 (NUC, x86_64)                       │
├─────────────────────────────────────────────────────────────┤
│  Docker autoware_sim (容器)                                  │
│  ├─ ROS 2 Jazzy 运行时                                       │
│  ├─ RViz2 可视化界面                                         │
│  │   ├─ OperationMode 按钮 (INIT/STOP/AUTO)                  │
│  │   ├─ Reset 按钮 (重置到轨迹起点)                          │
│  │   └─ 键盘控制 (键盘车速输入)                              │
│  ├─ hil_gateway (ROS 2 节点)                                 │
│  │   ├─ GLOBAL_TRAJ 发送器 (周期 30s 重发)                   │
│  │   ├─ POSE_CMD 发送器 (周期: Odometry 回调触发)            │
│  │   ├─ MAP_REQUEST 服务器 (端口 5601)                       │
│  │   └─ VEHICLE_STATE 镜像发送器 (端口 5603)                 │
│  └─ RTK 导航栈 (lanelet2 地图 + 路径规划)                    │
│                                                              │
│  宿主机进程                                                   │
│  └─ gps_map_editor (Qt/OpenGL 应用)                          │
│      ├─ 地图加载与显示 (.hdmap 格式)                         │
│      ├─ HiL 对比监听器 (端口 5603)                           │
│      ├─ MapRequestServer (备用，端口 5601)                   │
│      └─ 实时曲线绘制 (Docker vs Orin)                        │
└─────────────────────────────────────────────────────────────┘
                           ↕ UDP (以太网直连)
┌─────────────────────────────────────────────────────────────┐
│                    下位机 (Orin Nano 8G, aarch64)            │
├─────────────────────────────────────────────────────────────┤
│  hil_main (纯 C++ 可执行文件，无 ROS)                        │
│  ├─ 接收层                                                   │
│  │   ├─ GLOBAL_TRAJ 接收器 (端口 5600)                       │
│  │   ├─ POSE_CMD 接收器 (端口 5600)                          │
│  │   └─ MAP_REQUEST 发送器 (启动时发送到 5601)               │
│  ├─ 控制层 (50 Hz 主循环)                                    │
│  │   ├─ TrajectoryStore (全局轨迹缓存)                       │
│  │   ├─ Planner (局部轨迹规划)                               │
│  │   │   └─ apply_curve_speed_limit() (弯道限速)             │
│  │   ├─ Controller (横向控制: 预瞄跟踪)                      │
│  │   ├─ SpeedController (纵向控制: 速度指令)                 │
│  │   └─ VehicleModel (运动学单车模型积分)                    │
│  ├─ 输出层                                                   │
│  │   ├─ VEHICLE_STATE 发送器 (镜像到 5603)                   │
│  │   └─ CONTROL_CMD 发送器 (回传给上位机，可选)              │
│  └─ 诊断层                                                   │
│      └─ DIAG_SNAPSHOT (状态快照，调试用)                     │
└─────────────────────────────────────────────────────────────┘
```

#### 2.1.2 核心算法同源设计

**设计原则**: Docker 中验证的算法摘取到 Orin，消除"两份实现"的漂移风险。

```
Docker (ROS 2)                    Orin (纯 C++)
─────────────                    ──────────────
rtk_planner/                     hil_core/
├─ apply_curve_speed_cap()  ==>  ├─ apply_curve_speed_limit()
├─ extract_local_trajectory() ==> ├─ Planner::plan()
└─ controller_node              └─ Controller::compute_control()

hil_gateway/                     hil_orin/
├─ GLOBAL_TRAJ 序列化        <== ├─ ChunkReassembler
└─ POSE_CMD 注入             <== └─ 位姿接收与状态更新
```

**当前状态**: 
- `hil_core` 作为独立静态库，被 `hil_orin` 和 `rtk_planner` 共同链接
- 车辆参数统一到 `hil_core/config/vehicle_params.conf`
- 算法接口已对齐，但 Docker 侧尚未完全切换到调用 `hil_core`（存在部分重复实现）

### 2.2 网络架构

#### 2.2.1 物理拓扑

```
┌─────────────────────────────────────────────────────────┐
│  NUC (wayne-NUC)                                        │
│  ├─ wlan0: 172.16.21.250/23 (办公 Wi-Fi)                │
│  └─ eth0:  192.168.100.1/24 (直连 Orin)                 │
└─────────────────────────────────────────────────────────┘
                    ↕ RJ45 以太网直连
┌─────────────────────────────────────────────────────────┐
│  Orin (jetson@nano8g)                                   │
│  ├─ eth0:  192.168.100.2/24 (永久配置，NetworkManager)  │
│  └─ wlan0: 172.16.21.112/23 (办公 Wi-Fi，备用)          │
└─────────────────────────────────────────────────────────┘
```

**关键配置**:
- Orin eth0 已通过 `nmcli` 配置为永久 IP: `192.168.100.2/24`，无默认网关
- NUC eth0 需手动配置: `sudo ip addr add 192.168.100.1/24 dev eth0`
- 防火墙已关闭: `iptables -L INPUT/OUTPUT` 均为 `ACCEPT` 策略

#### 2.2.2 通信协议

**应用层协议**: HiL 自定义 UDP 协议 (基于 `hil_transport` 库)

```c
// 报文结构 (HilHeader + Payload)
struct HilHeader {
    uint16_t magic;        // 0x4849 ('HI')
    uint8_t  msg_type;     // MsgType enum
    uint8_t  flags;
    uint16_t source_id;    // 1=Docker, 2=Orin, 3=MapEditor
    uint32_t seq;          // 序列号
    uint64_t ts_us;        // 时间戳 (微秒)
    uint32_t payload_len;
};

// 消息类型 (MsgType enum)
enum class MsgType : uint16_t {
    GLOBAL_TRAJ = 1,    // Docker → Orin: 全局轨迹
    LOCAL_PLAN = 2,     // Docker → Orin: 局部规划轨迹
    GATE_CMD = 3,       // Docker → Orin: 闸机控制
    SPEED_CMD = 4,      // Docker → Orin: 速度指令
    POSE_CMD = 5,       // Docker → Orin: 位姿注入
    CONTROL_CMD = 6,    // Orin → Docker: 控制指令
    VEHICLE_STATE = 7,  // Orin → Docker: 车辆状态
    SYNC = 8            // 双向: 同步/心跳
};
```

**分块传输**: 大报文 (>1400 字节) 自动分块，每块携带 `HilChunkHeader`:
```c
struct HilChunkHeader {
    uint32_t total_chunks;
    uint32_t chunk_index;
    uint32_t msg_id;      // 同一消息的分块 ID
};
```

#### 2.2.3 端口分配

| 端口 | 方向 | 协议 | 用途 | 绑定方 |
|------|------|------|------|--------|
| **5600** | Docker ↔ Orin | UDP | 控制平面 (GLOBAL_TRAJ, POSE_CMD, CONTROL_CMD) | Orin 独占绑定 |
| **5601** | Orin → Docker | UDP | 地图请求 (MAP_REQUEST → 回复 GLOBAL_TRAJ) | Docker `hil_gateway` 或 Map Editor |
| **5603** | Docker/Orin → Map Editor | UDP | 对比镜像 (VEHICLE_STATE, DIAG_SNAPSHOT) | Map Editor 独占绑定 |

**历史问题**: 5501/5503 存在孤儿 socket 记录（无 PID），需注销重新登录才能清除。已迁移到 56xx 规避。

#### 2.2.4 DDS 配置

**CycloneDDS** 用于 Docker 容器内 ROS 2 节点间通信:
- 配置文件: `/home/wayne/.cache/awtest/cyclonedds-wlan.xml`
- 容器内挂载: `/cyclonedds.xml`
- 环境变量: `CYCLONEDDS_URI=file:///cyclonedds.xml`
- 网络接口: `wlan0` (172.16.21.0/23 子网广播)

**关键配置片段**:
```xml
<CycloneDDS>
  <Domain>
    <General>
      <Interfaces><NetworkInterface name="wlan0"/></Interfaces>
      <AllowMulticast>true</AllowMulticast>
    </General>
  </Domain>
</CycloneDDS>
```

### 2.3 功能架构与模块接口

#### 2.3.1 Docker 侧模块

**hil_gateway (ROS 2 节点)**:
- **线程模型**: 单线程，基于 ROS 2 定时器回调
- **定时器**:
  - `timer_resend_`: 周期 30s，重发 GLOBAL_TRAJ (防止 Orin 丢包)
  - `timer_map_req_`: 周期 50ms，处理 MAP_REQUEST 队列
- **订阅**: 
  - `/rtk_nav/full_route` (nav_msgs/Path) → 转换为 GLOBAL_TRAJ
  - `/current_pose` (geometry_msgs/PoseStamped) → 转换为 POSE_CMD
- **发布**: 
  - UDP 5600 → Orin (GLOBAL_TRAJ, POSE_CMD)
  - UDP 5603 → Map Editor (VEHICLE_STATE 镜像)

**RViz2 插件 (rtk_rviz_plugin)**:
- **功能**: OperationMode 按钮、Reset、键盘控制
- **接口**: 通过 ROS 2 action/topic 与 Autoware 控制栈交互
- **线程**: Qt GUI 线程 + ROS 2 回调线程

#### 2.3.2 Orin 侧模块

**hil_main (纯 C++ 程序)**:
- **线程模型**: 单线程，50 Hz 固定周期主循环
- **主循环结构** (hil_orin/src/hil_main.cpp:300+):
  ```cpp
  while (g_running) {
      // 1. 排空接收队列 (最多 4096 包，或 5ms 超时)
      for (int rx_count = 0; rx_count < 4096; ++rx_count) {
          if (!transport.try_recv(header, payload, len)) break;
          // 处理 GLOBAL_TRAJ / POSE_CMD / CONTROL_CMD
      }
      
      // 2. 控制计算 (50 Hz)
      planner.plan(current_state, local_traj);
      speed_controller.update(local_traj, current_speed);
      controller.compute_control(lateral_error, heading_error);
      vehicle_model.integrate(accel, steer, dt);
      
      // 3. 发送状态
      transport.send(VEHICLE_STATE, ...);
      transport.send(CONTROL_CMD, ...);
      
      // 4. 周期控制 (20ms)
      std::this_thread::sleep_until(next_tick);
  }
  ```

**核心算法模块** (hil_core/):
- `TrajectoryStore`: 全局轨迹缓存，支持分段/拼接
- `Planner`: 局部轨迹规划，应用弯道限速 (`apply_curve_speed_limit()`)
- `Controller`: 横向控制 (预瞄跟踪算法)
- `SpeedController`: 纵向控制 (速度 PID + 加速度限制)
- `VehicleModel`: 运动学单车模型积分

#### 2.3.3 Map Editor 模块

**gps_map_editor (Qt/OpenGL 应用)**:
- **线程模型**: 单线程 GUI 事件循环
- **主循环**: `glfwPollEvents()` + 渲染
- **HiL 对比模式**:
  - UDP 监听端口 5603，接收 VEHICLE_STATE
  - 实时绘制 Docker (蓝色) 和 Orin (红色) 轨迹曲线
  - 状态栏显示数据健康度 (source_id=1/2 的接收频率)

---

## 三、动态设计

### 3.1 模块依赖关系

```
[启动顺序]
Docker (hil_gateway) ──┐
                       ├──> Map Editor ──> Orin
[数据依赖]             │
GLOBAL_TRAJ ───────────┘
  ↑
  └─ 由 Docker RTK 规划栈发布到 /rtk_nav/full_route
     hil_gateway 订阅并转换为 UDP 报文
```

**关键依赖**:
1. **Orin 依赖 Docker 的 GLOBAL_TRAJ**: 启动时发送 MAP_REQUEST 请求轨迹
2. **Map Editor 依赖 Docker + Orin 的 VEHICLE_STATE**: 用于实时对比
3. **Docker 依赖 RViz 的 OperationMode**: 用户点击 AUTO 后才会发布 POSE_CMD

### 3.2 调用时序

#### 3.2.1 完整启动时序

```
T=0s   [Host] 运行 hil_interlocked_start.sh
T=1s   清理旧进程 (Docker 容器、Orin hil_main、Map Editor)
T=3s   创建 Docker 容器 autoware_sim (网络: host, DDS: cyclonedds-wlan.xml)
T=5s   启动 Docker 内部 ROS 2 launch (rtk_nav.launch.xml)
         ├─ 加载 lanelet2 地图
         ├─ 启动 RTK 导航栈
         ├─ 启动 hil_gateway (绑定 UDP 5601 监听 MAP_REQUEST)
         └─ 启动 RViz2 (显示 OperationMode 按钮)
T=15s  验证 Docker 就绪 (日志标记: "MAP_REQUEST server listening")
T=18s  启动 Map Editor (加载 .hdmap 地图，绑定 UDP 5603)
T=22s  验证 Map Editor 就绪 (日志标记: "HIL_STARTED")
T=25s  SSH 启动 Orin hil_main_new
         ├─ 绑定 UDP 5600 (接收 GLOBAL_TRAJ, POSE_CMD)
         ├─ 发送 MAP_REQUEST 到 192.168.100.1:5601
         └─ 进入 50 Hz 主循环
T=30s  Orin 收到 GLOBAL_TRAJ 回复 (Docker hil_gateway 或 Map Editor)
T=32s  验证数据流 (检查 Docker mirror + Orin [STATE] 日志)
T=35s  脚本完成，用户操作 RViz (Reset → Initialize → AUTO)
```

#### 3.2.2 运行时数据流时序

**Docker → Orin (控制指令)**:
```
[RTK 规划栈] --/rtk_nav/full_route--> [hil_gateway]
                                           ↓
                                    转换为 GLOBAL_TRAJ
                                           ↓
                                    UDP 5600 --> [Orin]
                                           ↓
                                    [TrajectoryStore]
                                           ↓
                                    [Planner] --局部轨迹--> [Controller]
```

**Docker → Orin (位姿注入)**:
```
[仿真器/实车] --/current_pose--> [hil_gateway]
                                       ↓
                                转换为 POSE_CMD
                                       ↓
                                UDP 5600 --> [Orin]
                                       ↓
                                更新 VehicleState
                                       ↓
                                [Controller] 使用新位姿
```

**Orin → Map Editor (对比数据)**:
```
[Orin hil_main] --50 Hz--> 发送 VEHICLE_STATE
                              ↓
                        UDP 5603 --> [Map Editor]
                                         ↓
                                    [CompareMode]
                                         ↓
                                    绘制轨迹曲线
```

#### 3.2.3 Orin 内部控制时序 (50 Hz)

```
每 20ms 周期:
├─ T+0ms   排空接收队列 (GLOBAL_TRAJ, POSE_CMD)
├─ T+1ms   局部规划: Planner::plan()
│           ├─ 从当前 s 位置提取 [s-10m, s+60m] 轨迹段
│           ├─ 应用弯道限速: v_max = sqrt(a_lat_max * R)
│           └─ 生成局部轨迹点 (步长 0.1s)
├─ T+3ms   纵向控制: SpeedController::update()
│           ├─ 目标速度 = min(地图限速, 弯道限速, 用户输入)
│           ├─ PID 计算加速度
│           └─ 输出 accel_cmd
├─ T+5ms   横向控制: Controller::compute_control()
│           ├─ 计算横向误差 (cross-track error)
│           ├─ 计算航向误差 (heading error)
│           ├─ 预瞄点控制律: steer = k1*e_lat + k2*e_heading
│           └─ 输出 steer_cmd
├─ T+7ms   车辆模型: VehicleModel::integrate()
│           ├─ 积分速度: v += accel * dt
│           ├─ 积分位置: x += v*cos(theta)*dt, y += v*sin(theta)*dt
│           └─ 积分航向: theta += (v/L)*tan(steer)*dt
├─ T+9ms   发送状态: VEHICLE_STATE, CONTROL_CMD
└─ T+20ms  等待下一周期
```

### 3.3 时间同步与数据同步

#### 3.3.1 当前同步机制

**问题**: Docker 与 Orin 无全局时钟同步，依赖以下近似策略:

1. **轨迹同步**: 
   - Docker 每 30s 重发 GLOBAL_TRAJ，Orin 持续接收最新版本
   - Orin 通过 `s` (弧长) 索引轨迹点，而非时间戳
   - **风险**: 若 Orin 运行速度快于 Docker，可能"跑在前面"

2. **位姿同步** (模式 A: `injected`):
   - Docker 通过 POSE_CMD 强制注入位姿到 Orin
   - Orin 忽略内部 VehicleModel 积分结果
   - **优点**: 位置完全一致，便于对比控制指令差异
   - **缺点**: 无法验证 Orin 自身的车辆模型精度

3. **位姿同步** (模式 B: `autonomous`):
   - Orin 使用内部 VehicleModel 积分位姿
   - Docker 不注入位姿，仅下发轨迹
   - **优点**: 验证完整的闭环控制
   - **缺点**: 位置会随时间漂移，难以逐点对比

#### 3.3.2 数据校验设计

**MAP_REQUEST 校验**:
- Orin 启动时发送 MAP_REQUEST (request_id=1)
- Docker/Map Editor 回复 GLOBAL_TRAJ + MAP_META (包含 scene_id + checksum)
- Orin 验证 checksum 确保地图一致
- **当前状态**: checksum 字段已定义，但 Orin 侧未强制校验

**VEHICLE_STATE 频率校验**:
- Map Editor 状态栏显示 Docker/Orin 的接收频率
- 若某一方频率 < 10 Hz，状态栏显示警告
- **当前状态**: 已实现频率统计，但未触发自动告警

**轨迹段对齐**:
- 配对可视化时，按 `s` (弧长) 最近邻匹配 Docker/Orin 轨迹点
- 最大匹配距离阈值: 5.0m (可配置)
- **当前状态**: 已实现配对算法，但可视化阈值过大，难以分辨小偏差

#### 3.3.3 改进方向 (未实现)

1. **时间戳同步**: 
   - 使用 PTP (Precision Time Protocol) 或 NTP 同步系统时钟
   - 在 GLOBAL_TRAJ 中添加时间戳，Orin 按时间戳插值

2. **闭环反馈**:
   - Orin 定期发送 CONTROL_CMD 回 Docker
   - Docker 比较 CONTROL_CMD 与内部规划结果，计算偏差

3. **动态轨迹更新**:
   - Docker 检测到障碍物时，动态更新 GLOBAL_TRAJ
   - Orin 实时接收并重新规划局部轨迹

---

## 四、当前开发状态

### 4.1 已完成功能

✅ **端口迁移** (2026-12-29):
- 5500/5501/5502 → 5600/5601/5603
- 规避孤儿 socket 记录问题
- 所有核心组件已更新并提交

✅ **Orin 命名参数解析**:
- 支持 `--peer-ip`, `--peer-port`, `--mode` 等命名参数
- 保持向后兼容的位置参数格式

✅ **车辆参数统一**:
- `hil_core/config/vehicle_params.conf` 作为单一数据源
- Docker 和 Orin 均可加载同一配置文件

✅ **弯道限速算法**:
- `apply_curve_speed_limit()` 已在 `hil_core` 中实现
- Docker `rtk_planner` 和 Orin `Planner` 均可调用

✅ **Map Editor 实时对比**:
- 监听 UDP 5603，接收 Docker/Orin 的 VEHICLE_STATE
- 绘制轨迹曲线 (颜色区分)
- 显示数据健康度

✅ **互锁启动脚本**:
- `hil_interlocked_start.sh` 自动清理、启动、验证
- 检查端口绑定、DDS 配置、地图文件存在性

### 4.2 部分完成功能

⚠️ **算法同源验证**:
- `hil_core` 已作为独立库存在
- Docker `rtk_planner` 尚未完全切换到调用 `hil_core`
- 存在部分重复实现 (曲线限速逻辑)

⚠️ **轨迹同步精度**:
- 当前依赖 `s` 索引，无时间戳对齐
- 模式 A (injected) 可保证位置一致，但无法验证 Orin 车辆模型
- 模式 B (autonomous) 会累积漂移，难以逐点对比

⚠️ **数据校验机制**:
- MAP_META checksum 字段已定义，但 Orin 侧未强制校验
- Map Editor 频率统计已实现，但未触发自动告警

### 4.3 未完成功能

❌ **MCAP 录制与分析**:
- `mcap_recorder.py` 已实现，但存在 schema 注册 bug (已修复待验证)
- 缺少 Foxglove 可视化模板

❌ **闸机交互**:
- 闸机点位 (5020/7080) 已在地图中标注
- Orin 侧 GATE_CMD 处理逻辑未实现
- Docker 侧闸机状态机未与 hil_gateway 集成

❌ **错误恢复与重连**:
- UDP 丢包后无自动重传机制
- Orin 崩溃后无自动重启
- Docker 容器异常退出后无健康检查

---

## 五、调试指南

### 5.1 大脚本调试 (整体功能验证)

**适用场景**: 快速验证完整 HiL 系统是否正常运行

**前置条件**:
- Docker `aw_dev` 和 `autoware-sim:custom` 镜像已就绪
- Orin 已通过以太网直连 NUC，IP 配置正确
- 地图文件 `demo_waypoints_debug_match1212.hdmap` 存在

**操作步骤**:

```bash
# [Host] 运行互锁启动脚本
bash /home/wayne/hil_interlocked_start.sh

# 预期输出:
# === 步骤 1/7: 清理本地端口 (5600, 5601, 5603) ===
# ✓ 端口 5600 可独占绑定
# ✓ 端口 5601 可独占绑定
# ✓ 端口 5603 可独占绑定
# 
# === 步骤 2/7: 清理 Orin 进程 ===
# Orin 192.168.100.2 可达
# ✓ Orin 进程已清理
# 
# === 步骤 3/7: 重置 Docker 容器 autoware_sim ===
# ✓ 容器运行中
# ✓ ROS 2 Jazzy 可用
# ✓ DDS 配置已挂载
# 
# === 步骤 4/7: 启动 Docker HiL 服务 ===
# ✓ hil_gateway 运行中
# 
# === 步骤 5/7: 验证 Docker 数据准备就绪 ===
# ✓ MAP_REQUEST server 已启动
# ✓ GLOBAL_TRAJ 已缓存
# 
# === 步骤 6/7: 启动 Map Editor ===
# ✓ Map Editor 运行中，地图已加载，监听对比端口 5603
# 
# === 步骤 7/7: 启动 Orin ===
# ✓ Orin hil_main_new 已启动
# 
# === 验证数据流 ===
# ✓ 数据流验证通过 (Docker + Orin 均有输出)
```

**后续操作**:

1. **在 RViz 中操作车辆**:
   - 点击 `Reset` 按钮 → 车辆回到轨迹起点
   - 点击 `Initialize` → 系统初始化完成
   - 点击 `AUTO` → 车辆开始沿轨迹行驶
   - 使用键盘 `↑/↓` 调整目标车速

2. **在 Map Editor 中查看对比**:
   - 蓝色曲线: Docker 参考轨迹
   - 红色曲线: Orin 实际轨迹
   - 状态栏显示 Docker/Orin 数据接收频率

3. **录制 MCAP 数据** (可选):
   ```bash
   # [Host] 启动 MCAP 录制
   python3 /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py \
       5603 /tmp/hil_compare_$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 60
   ```

**故障排查**:

| 症状 | 可能原因 | 解决方案 |
|------|---------|---------|
| 脚本在步骤 1 失败 | 端口 5600/5601/5603 被占用 | 检查 `ss -ulpn \| grep 560`，手动 kill 占用进程 |
| 步骤 4 超时 | DDS 配置错误 | 检查 `/home/wayne/.cache/awtest/cyclonedds-wlan.xml` 是否存在 |
| 步骤 5 超时 | RTK 规划栈未发布轨迹 | 检查 Docker 日志 `tail -100 /tmp/rtk_nav.log` |
| 步骤 7 失败 | Orin 不可达 | `ping 192.168.100.2`，检查以太网连接 |
| RViz 按钮闪烁 | hil_gateway 未启动 | 重启 Docker 容器: `docker restart autoware_sim` |

### 5.2 分步命令行调试 (细节验证)

#### 5.2.1 验证网络连通性

```bash
# [Host] 检查 NUC eth0 配置
ip addr show eth0 | grep "192.168.100"
# 预期: inet 192.168.100.1/24

# [Host] Ping Orin
ping -c 3 192.168.100.2
# 预期: 3 packets transmitted, 3 received, 0% packet loss

# [Orin] 检查 eth0 配置
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 "ip addr show eth0"
# 预期: inet 192.168.100.2/24

# [Orin] Ping NUC
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 "ping -c 3 192.168.100.1"
# 预期: 3 packets transmitted, 3 received, 0% packet loss
```

#### 5.2.2 验证端口绑定

```bash
# [Host] 检查 5600/5601/5603 是否可绑定
python3 -c "
import socket
for port in [5600, 5601, 5603]:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(('0.0.0.0', port))
        print(f'✓ 端口 {port} 可绑定')
    except OSError as e:
        print(f'✗ 端口 {port} 被占用: {e}')
    finally:
        sock.close()
"

# [Host] 查看当前 UDP 监听
ss -ulpn | grep -E ':560[0-3]'
# 预期: 无输出 (所有端口空闲)
```

#### 5.2.3 单独启动 Docker HiL

```bash
# [Host] 创建容器 (如果不存在)
docker run -d --rm --name autoware_sim --network host --entrypoint bash \
  -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  autoware-sim:custom -lc 'sleep infinity'

# [Container] 启动 RTK + hil_gateway
docker exec autoware_sim bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /home/aw/ws/autoware/install/setup.bash
  export CYCLONEDDS_URI=file:///cyclonedds.xml
  ros2 launch rtk_demos rtk_nav.launch.xml \
    map_path:=/home/aw/autoware_data/maps/sample-map-planning \
    waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
    launch_rviz:=true \
    enable_hil:=true \
    hil_target_ip:=192.168.100.2 \
    hil_target_port:=5600 \
    hil_mirror_ip:=127.0.0.1 \
    hil_mirror_port:=5603 \
    hil_state_mirror_hz:=50.0
'

# [Host] 验证 hil_gateway 启动
docker exec autoware_sim pgrep hil_gateway
# 预期: 输出进程 PID

# [Host] 查看日志
docker exec autoware_sim tail -50 /tmp/rtk_nav.log | grep -E "MAP_REQUEST|GLOBAL_TRAJ"
# 预期: "MAP_REQUEST server listening" 和 "Cached + sent GLOBAL_TRAJ"
```

#### 5.2.4 单独启动 Map Editor

```bash
# [Host] 启动 Map Editor
LD_LIBRARY_PATH="/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/.deps/root/usr/lib/x86_64-linux-gnu" \
/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil/gps_map_editor \
  /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  --hil-port 5603 \
  --hil-map-port 5601

# [Host] 验证端口绑定
ss -ulpn | grep 5603
# 预期: udp  0  0  0.0.0.0:5603  0.0.0.0:*

# [Host] 查看日志 (如果重定向到文件)
tail -20 /tmp/gps_map_editor_hil.log
# 预期: "[MAP_LOADED]" 和 "[HIL_STARTED]"
```

#### 5.2.5 单独启动 Orin

```bash
# [Orin] 停止旧进程
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 "pkill hil_main || true"

# [Orin] 启动 hil_main_new
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 "
  nohup /home/jetson/hil_main_new \
    --peer-ip=192.168.100.1 \
    --peer-port=5600 \
    --local-port=5600 \
    --mirror-ip=192.168.100.1 \
    --mirror-port=5603 \
    --freq=50 \
    --a-lat-max=1.0 \
    --mode=injected \
    --config=/home/jetson/vehicle_params.conf \
    > /tmp/hil_orin.log 2>&1 &
"

# [Orin] 验证进程
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 "pgrep hil_main"
# 预期: 输出进程 PID

# [Orin] 查看日志
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 "tail -30 /tmp/hil_orin.log"
# 预期: 
#   [INIT] hil_orin starting...
#   [MAP_REQUEST] Sent to 192.168.100.1:5601
#   [GLOBAL_TRAJ] Received 12346 points
#   [STATE] x=... y=... theta=... v=...
```

#### 5.2.6 验证数据流

```bash
# [Host] 监控 Map Editor 接收的数据
# (需要先启动 Map Editor)
tail -f /tmp/gps_map_editor_hil.log | grep -E "source_id=1|source_id=2"
# 预期: 持续输出 Docker (source_id=1) 和 Orin (source_id=2) 的数据包

# [Host] 检查 Docker mirror 发送
docker exec autoware_sim tail -f /tmp/rtk_nav.log | grep -i "mirror"
# 预期: 周期性输出 "Mirroring VEHICLE_STATE to 127.0.0.1:5603"

# [Orin] 检查 Orin 状态输出
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 "tail -f /tmp/hil_orin.log" | grep "\[STATE\]"
# 预期: 50 Hz 频率输出 [STATE] 日志
```

#### 5.2.7 验证算法一致性

```bash
# [Host] 对比 Docker 和 Orin 的弯道限速
# 1. 查看 Docker 侧日志
docker exec autoware_sim tail -100 /tmp/rtk_nav.log | grep "CURVE_CAP"
# 预期: "[CURVE_CAP] min cap=0.332361 m/s @ s=2466.31"

# 2. 查看 Orin 侧日志
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 "tail -100 /tmp/hil_orin.log" | grep "CURVE_CAP"
# 预期: 相同的 min cap 值和 s 位置

# 3. 对比车辆参数
cat /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_core/config/vehicle_params.conf
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 "cat /home/jetson/vehicle_params.conf"
# 预期: 两个文件内容完全一致
```

#### 5.2.8 录制并分析 MCAP

```bash
# [Host] 启动录制 (确保 Map Editor 已启动并监听 5603)
python3 /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py \
    5603 /tmp/hil_compare_$(date +%Y%m%d_%H%M%S).mcap \
    --stats-seconds 60

# 等待 60 秒后按 Ctrl+C 停止
# 预期输出:
#   [mcap_recorder] listening on 0.0.0.0:5603
#   [mcap_recorder] channel: /hil/compare/docker/vehicle_state
#   [mcap_recorder] channel: /hil/compare/orin/vehicle_state
#   [mcap_recorder] stopped, wrote 6000 packets to /tmp/hil_compare_20261229_xxxxxx.mcap

# [Host] 使用 Foxglove Studio 打开 MCAP
# 1. 下载 Foxglove Studio: https://foxglove.dev/download
# 2. 打开文件: File → Open File → 选择 .mcap 文件
# 3. 添加 Panel: 3D Panel → 添加 /hil/compare/docker/vehicle_state 和 /hil/compare/orin/vehicle_state
# 4. 播放时间轴，观察两条轨迹的差异
```

---

## 六、后续开发计划

### 6.1 优先级 P0 (本周完成)

1. **修复 MCAP 录制 bug**:
   - 验证 `mcap_recorder.py` 的 schema 注册修复
   - 测试 Foxglove 可视化模板

2. **完成算法同源切换**:
   - Docker `rtk_planner` 完全切换到调用 `hil_core`
   - 删除重复的曲线限速实现

3. **增强数据校验**:
   - Orin 侧强制校验 MAP_META checksum
   - Map Editor 添加自动告警 (频率 < 10 Hz 时弹出通知)

### 6.2 优先级 P1 (下周完成)

1. **实现闸机交互**:
   - Orin 侧 GATE_CMD 处理逻辑
   - Docker 侧闸机状态机集成

2. **改进轨迹同步**:
   - 添加时间戳字段到 GLOBAL_TRAJ
   - 实现基于时间的轨迹插值

3. **错误恢复机制**:
   - UDP 丢包自动重传 (基于 seq 序列号)
   - Orin 崩溃自动重启 (systemd service)

### 6.3 优先级 P2 (长期优化)

1. **时间同步**: PTP/NTP 同步系统时钟
2. **动态轨迹更新**: 障碍物检测与实时重规划
3. **性能优化**: 降低 50 Hz 主循环延迟 (< 5ms)

---

## 七、参考文档

- [HIL 启动与调试指南](/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/docs/HIL_STARTUP_AND_DEBUG_GUIDE1228.md)
- [HiL 协议规范](/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_transport/README.md)
- [地图格式说明](/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/docs/HDMAP_FORMAT.md)
- [Git 仓库]:
  - local-rtk: https://github.com/WayneCherish/AutowareForFoda (branch: feature/rtk-navigation)
  - gps_map_editor: https://github.com/WayneCherish/gps_map_editor (branch: dev/gps-map-editor-yaml)

---

**报告生成者**: Codex AI  
**联系方式**: wayne.cherish@gmail.com  
**最后更新**: 2026-12-29 10:30 CST
