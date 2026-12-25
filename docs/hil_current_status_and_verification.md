# HiL 系统当前实现状态与验证操作手册

**生成时间**: 2026-12-24 18:15  
**目标读者**: 用户（wayne）  
**用途**: 验证当前实现状态，为后续开发提供基线

---

## 1. 当前实现状态总结

### 1.1 已完成的模块

| 模块 | 状态 | 位置 | 说明 |
|------|------|------|------|
| **hil_transport** | ✅ 完成 | `local-rtk/hil_transport/` | UDP 协议层，24B 头 + 变长载荷，支持分块传输 |
| **hil_core** | ✅ 完成 | `local-rtk/hil_core/` | 纯 C++17 核心算法库，无 ROS 依赖 |
| **hil_gateway** | ✅ 完成 | `local-rtk/hil_gateway/` | Docker ROS2 → UDP 桥接，订阅 ROS2 topics 转发到 Orin |
| **hil_orin** | ✅ 完成 | `local-rtk/hil_orin/` | Orin 裸机 C++ 程序，接收 UDP，运行 hil_core 算法 |
| **hil_compare_hub** | ✅ 完成 | `local-rtk/hil_orin/tools/` | 对比数据采集工具，接收两端镜像数据，按世界坐标配对 |
| **rtk_waypoint_follower** | ✅ 完成 | `local-rtk/rtk_planner/` | Docker 侧轨迹发布节点，发布 `/planning/trajectory` |
| **gps_map_editor** | ⚠️ 部分完成 | `local/tools/gps_map_editor/` | 支持 HiL 监听、多源对比可视化，但需要验证 |

### 1.2 数据流架构

```
┌─────────────────────────────────────────────────────────────┐
│                        NUC (192.168.100.1)                  │
│  ┌────────────────────────────────────────────────────┐    │
│  │  Docker: autoware_sim (ROS2 Jazzy)                 │    │
│  │  ├─ rtk_waypoint_follower (发布 /planning/trajectory)│   │
│  │  ├─ hil_gateway (订阅 ROS2 → UDP 5500)             │    │
│  │  └─ RViz (可视化)                                   │    │
│  └────────────────────────────────────────────────────┘    │
│                         │ UDP 5500                         │
│                         │ (GLOBAL_TRAJ, SPEED_CMD, GATE_CMD)│
│                         ▼                                  │
│  ┌────────────────────────────────────────────────────┐    │
│  │  gps_map_editor (Host, C++/Qt)                     │    │
│  │  ├─ 加载 .hdmap 地图                                │    │
│  │  ├─ :hil start 5500 (UDP 监听)                      │    │
│  │  ├─ MapRequestServer (5501, 响应 Orin 地图请求)     │    │
│  │  └─ CompareMode (多源对比可视化)                    │    │
│  └────────────────────────────────────────────────────┘    │
└─────────────────────────────────────────────────────────────┘
                         │ UDP 5500
                         │ (双向: VEHICLE_STATE, CONTROL_CMD)
                         ▼
┌─────────────────────────────────────────────────────────────┐
│                    Orin (192.168.100.2)                     │
│  ┌────────────────────────────────────────────────────┐    │
│  │  hil_main_new (裸机 C++, aarch64)                  │    │
│  │  ├─ 接收 GLOBAL_TRAJ (从 map editor 或 Docker)     │    │
│  │  ├─ 运行 hil_core (Planner + Controller)           │    │
│  │  ├─ 模拟车辆运动学                                   │    │
│  │  ├─ 发送 VEHICLE_STATE + CONTROL_CMD 回 NUC        │    │
│  │  └─ Mirror: 复制数据到 hil_compare_hub (5503)      │    │
│  └────────────────────────────────────────────────────┘    │
└─────────────────────────────────────────────────────────────┘
                         │ UDP 5503 (mirror)
                         ▼
┌─────────────────────────────────────────────────────────────┐
│              hil_compare_hub (Host, /tmp/hil_compare_hub_v3)│
│  ├─ 接收 Docker mirror (从 hil_gateway)                    │
│  ├─ 接收 Orin mirror (从 hil_main_new)                     │
│  ├─ 按世界坐标配对 (pos_dist < 1.0m)                       │
│  └─ 输出 CSV: /tmp/hil_compare.csv                         │
└─────────────────────────────────────────────────────────────┘
```

### 1.3 关键参数

**网络配置**:
- NUC eth0: `192.168.100.1/24` (有线直连)
- Orin eth0: `192.168.100.2/24`
- UDP 端口:
  - `5500`: 控制主通道 (Docker ↔ Orin)
  - `5501`: MapRequestServer (map editor 响应 Orin 地图请求)
  - `5503`: 对比镜像 (hil_compare_hub 接收两端数据)

**消息类型**:
```cpp
enum class MsgType : uint16_t {
    GLOBAL_TRAJ = 1,    // Docker/MapEditor → Orin: 全局轨迹
    LOCAL_PLAN = 2,     // (保留)
    GATE_CMD = 3,       // MapEditor/Docker → Orin: 闸机指令
    SPEED_CMD = 4,      // Docker → Orin: 速度指令
    VEHICLE_STATE = 5,  // Orin → Docker/MapEditor: 车辆状态
    CONTROL_CMD = 6,    // Orin → Docker/MapEditor: 控制指令
    CTRL_FRAME = 7,     // (保留)
    SYNC = 8,           // 双向: 心跳
    MAP_META = 9,       // MapEditor → Orin: 地图元数据 (scene_id + checksum)
    MAP_REQUEST = 10,   // Orin → MapEditor: 请求地图
    GATE_POINTS = 11    // MapEditor → Orin: 闸机点位列表
};
```

### 1.4 当前差异分析结果

**首次对比数据** (2026-12-24 17:47):
- **样本数**: 243 对 (仅闭环接缝处)
- **横向偏差 RMS**: 0.325m (超阈值 0.1m)
- **航向偏差 RMS**: 0.10° (优秀)
- **速度差异**: -0.438 m/s (Orin 系统性慢 26%)

**根因** (已确认):
- Docker 使用 Autoware 控制栈 (MPC/LQR)
- Orin 使用 hil_core 纯追逐控制器
- **架构差异**，非实现 bug

**详细报告**: `docs/hil_vs_sil_diff_report_final.md`

---

## 2. 验证操作手册

### 2.1 前置条件检查

#### [Host] 检查网络连通性

```bash
# 检查 NUC eth0 配置
ip addr show enp88s0 | grep "inet "
# 预期: inet 192.168.100.1/24

# Ping Orin
ping -c 4 192.168.100.2
# 预期: 0% 丢包, RTT < 1ms
```

#### [Host] 检查 Docker 容器状态

```bash
docker ps --format '{{.Names}}\t{{.Status}}'
# 预期输出:
# autoware_sim    Up X hours
# aw_dev          Up X hours
# mlp_dev         Up X hours
```

#### [Host] 检查 Orin SSH 连通性

```bash
ssh -o ConnectTimeout=5 jetson@192.168.100.2 'echo ORIN_OK; uname -m'
# 预期: ORIN_OK, aarch64
# 密码: (之前配置的密码)
```

### 2.2 启动 Docker 仿真环境

#### [Host] 启动 autoware_sim 容器 (如果未启动)

```bash
docker start autoware_sim
```

#### [Container: autoware_sim] 启动 RTK 仿真 + RViz

```bash
docker exec -it autoware_sim bash

# 容器内执行:
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 启动 RTK 仿真 (含 HiL gateway)
ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  launch_rviz:=true \
  enable_hil:=true \
  hil_target_ip:=192.168.100.2 \
  hil_target_port:=5500 \
  hil_mirror_ip:=192.168.100.1 \
  hil_mirror_port:=5503
```

**预期输出**:
- RViz 窗口打开，显示地图和车辆模型
- 日志中出现 `hil_gateway starting... Target: 192.168.100.2:5500`
- 日志中出现 `[MIRROR] mirroring to 192.168.100.1:5503`

**验证命令** (容器内新终端):
```bash
docker exec -it autoware_sim bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 检查 gateway 是否运行
ros2 node list | grep hil_gateway
# 预期: /hil_gateway

# 检查轨迹话题
ros2 topic list | grep planning/trajectory
# 预期: /planning/trajectory

# 检查轨迹发布频率
ros2 topic hz /planning/trajectory
# 预期: average rate: 10.0 Hz
```

### 2.3 启动 Map Editor

#### [Host] 编译 Map Editor (如果需要)

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor

# 使用容器编译 (推荐)
docker exec autoware_sim bash -lc '
  cd /home/aw/ws/autoware/src/local/tools/gps_map_editor
  mkdir -p build_hil && cd build_hil
  cmake .. -DCMAKE_BUILD_TYPE=Release
  make -j$(nproc) gps_map_editor
'

# 检查二进制
ls -lh build_hil/gps_map_editor
# 预期: 存在, ~1MB
```

#### [Host] 启动 Map Editor

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor

# 设置库路径
export LD_LIBRARY_PATH="$PWD/.deps/root/usr/lib/x86_64-linux-gnu"

# 启动 (直接带地图参数)
./build_hil/gps_map_editor map/demo_waypoints_debug_match1212.hdmap
```

**预期行为**:
- 窗口打开，显示地图轨迹
- 底部命令行提示符 `gme>`

#### [Host] 在 Map Editor 中启动 HiL 监听

```
gme> :hil start 5500
```

**预期输出**:
```
HiL started: VEHICLE_STATE on port 5500, MapRequestServer on port 5501
```

**验证命令** (Host 新终端):
```bash
# 检查 UDP 端口监听
ss -ulnp | grep -E '5500|5501'
# 预期: 两个端口都在 LISTEN 状态
```

#### [Host] 在 Map Editor 中查看状态

```
gme> :hil status
```

**预期输出** (初始状态，无数据):
```
HiL: 0 packets, last seq 0 | states 0 | lat RMS 0.000 max 0.000 | hdg RMS 0.000 rad | thr 0.300 m PASS
```

### 2.4 启动 Orin 程序

#### [Host] 同步代码到 Orin (如果需要)

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk

# 打包核心代码
tar czf /tmp/hil_core_packages.tar.gz \
  hil_core/ hil_transport/ hil_orin/

# 复制到 Orin
scp /tmp/hil_core_packages.tar.gz jetson@192.168.100.2:~/

# SSH 到 Orin 解压
ssh jetson@192.168.100.2 '
  cd ~
  tar xzf hil_core_packages.tar.gz
'
```

#### [Host] 在 Orin 上编译 (如果需要)

```bash
ssh jetson@192.168.100.2 '
  cd ~/hil_orin
  g++ -std=c++17 -O2 \
    -I ../hil_core/include -I ../hil_transport/include \
    src/hil_main.cpp \
    ../hil_core/src/*.cpp \
    ../hil_transport/src/*.cpp \
    -o ~/hil_main_new -lpthread
'
```

**预期**: 编译成功，生成 `~/hil_main_new`

#### [Host] 启动 hil_compare_hub (先启动 hub，再启动 Orin)

```bash
# 终端 1: 启动对比 hub (接收两端镜像数据)
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
/tmp/hil_compare_hub_v3 120 5503 0.1
# 参数: duration=120s, port=5503, pos_tolerance=0.1m (当前为1.0m，可改)

# 预期输出:
# HiL Compare Hub listening on port 5503
# Waiting for data...
```

#### [Host] 启动 Orin 程序 (前台 SSH)

```bash
# 终端 2: SSH 到 Orin 并运行 (必须前台，后台会被回收)
ssh jetson@192.168.100.2 '
  cd ~
  ./hil_main_new \
    192.168.100.1 5500 5500 192.168.100.1 5503 1.0
'
# 参数说明:
#   peer_ip=192.168.100.1 (NUC)
#   peer_port=5500 (控制通道)
#   local_port=5500 (本地监听)
#   mirror_ip=192.168.100.1 (镜像目标)
#   mirror_port=5503 (镜像端口)
#   curve_a_lat_max=1.0 (弯道侧向加速度限制)
```

**预期输出**:
```
=== hil_orin: bare-metal HiL program ===
Peer: 192.168.100.1:5500
Local port: 5500
Control freq: 50 Hz
Curve a_lat_max: 1.000000 m/s^2
Map editor port (for MAP_REQUEST): 5501
Mirror target: 192.168.100.1:5503
Starting main loop...
[MAP_REQUEST] Sent to 192.168.100.1:5501 request_id=1
[MAP_META] Received: scene_id=xxx checksum=xxx
[GLOBAL_TRAJ] Received: 1236 points, interval=0.2m
Starting control loop...
```

### 2.5 在 RViz 中启动导航

#### [Container: autoware_sim] 方法 1: 使用 RViz 按钮

1. 在 RViz 窗口中，找到 "RTK Navigation Panel"
2. 点击 **START** 按钮
3. 观察车辆开始沿轨迹行驶

#### [Container: autoware_sim] 方法 2: 命令行启动

```bash
docker exec -it autoware_sim bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 启动导航
ros2 topic pub --once /rtk_nav/start std_msgs/msg/Empty "{}"

# 预期: 车辆开始移动
```

#### [Container: autoware_sim] 设置初始位置 (如果需要)

```bash
# 设置起点为地图第 0 个点
ros2 topic pub --once /rtk_nav/set_start std_msgs/msg/Int32 "{data: 0}"

# 预期: 车辆瞬移到轨迹起点
```

### 2.6 观察对比数据

#### [Host] 查看 hil_compare_hub 输出

终端 1 (hub) 会实时输出配对统计:
```
[PAIR] Docker(s=123.4) <-> Orin(s=123.5) | pos_dist=0.23m | lat_delta=0.05m | hdg_delta=0.02rad
[PAIR] Docker(s=123.6) <-> Orin(s=123.7) | pos_dist=0.18m | lat_delta=0.08m | hdg_delta=0.03rad
...
[STATS] Pairs: 45 | Pos: mean=0.25m | Lat: mean=0.06m RMS=0.08m | Hdg: mean=0.02rad
```

#### [Host] 查看 Map Editor 状态

在 Map Editor 命令行:
```
gme> :hil status
```

**预期输出** (有数据后):
```
HiL: 1234 packets, last seq 5678 | states 890 ENU x[-600.123,-450.456] y[-400.789,-300.012] | lat RMS 0.098 max 0.681 | hdg RMS 0.022 rad | thr 0.300 m PASS
```

#### [Host] 在 Map Editor 中查看对比可视化

1. 按 **C** 键切换对比模式显示
2. 观察地图上出现:
   - **蓝色轨迹**: Docker 端数据
   - **红色轨迹**: Orin 端数据
   - **偏差线段**: 垂直于轨迹的短线，长度与偏差成正比

#### [Host] 等待 hub 输出报告

hub 运行 120 秒后自动输出:
```
=== HiL Compare Report ===
Duration: 120s
Total pairs: 243
Coverage: s ∈ [0, 100] (65%), s ∈ [2400, 2500] (35%)

Lateral deviation:
  Mean: 0.292m
  RMS: 0.325m
  Max: 0.987m
  Threshold: 0.1m
  Result: FAIL

Heading deviation:
  Mean: 0.13°
  RMS: 0.10°
  Result: PASS

Speed difference:
  Orin mean: 1.256 m/s
  Docker mean: 1.694 m/s
  Delta: -0.438 m/s

CSV written to: /tmp/hil_compare.csv
```

### 2.7 停止所有进程

#### [Host] 停止 hub

在终端 1 按 `Ctrl+C`

#### [Host] 停止 Orin

在终端 2 按 `Ctrl+C` (或关闭 SSH 窗口)

#### [Container: autoware_sim] 停止仿真

在 RViz 窗口按 `Ctrl+C`，或关闭容器终端

#### [Host] 停止 Map Editor

在 Map Editor 窗口输入:
```
gme> :hil stop
gme> :quit
```

---

## 3. 后续开发计划

### 3.1 短期 (1-2 天)

**P0 - 验证当前实现**:
- [ ] 按上述手册完整执行一遍
- [ ] 记录所有遇到的问题和解决方法
- [ ] 确认三方数据流畅通 (Docker ↔ Orin ↔ Map Editor)

**P1 - 改进配对覆盖度**:
- [ ] 修改 `hil_compare_hub.cpp` 的 `pos_pair_tol_m` 从 1.0m 扩大到 3.0m
- [ ] 重新运行对比，获得中段数据
- [ ] 更新差异分析报告

**P2 - 统一控制器参数**:
- [ ] 修改 Orin `hil_main.cpp` 前瞻距离为固定 20m
- [ ] 观察横向偏差是否改善
- [ ] 记录结果

### 3.2 中期 (1-2 周)

**P3 - 速度同步机制**:
- [ ] 实现 Docker 侧速度指令实时下发到 Orin
- [ ] 避免两车速度差异过大导致配对失败
- [ ] 验证方法: 观察中段配对率是否提升

**P4 - Map Editor 完整功能**:
- [ ] 验证多源对比可视化 (蓝/红轨迹分离显示)
- [ ] 验证偏差线段渲染正确性
- [ ] 实现 `:report csv=<path>` 命令导出对比报告

**P5 - Orin ROS1 适配**:
- [ ] 设计 ROS1 节点封装层 (不修改 hil_core)
- [ ] 实现 ROS1 publisher/subscriber 对接 hil_core API
- [ ] 在 Orin 上编译运行 ROS1 版本
- [ ] 验证与纯 C++ 版本行为一致

### 3.3 长期 (1-2 月)

**P6 - 架构统一评估**:
- [ ] 评估是否让 Docker 侧也使用 hil_core 控制器
- [ ] 如果统一，实现 Docker 侧 hil_core 集成
- [ ] 如果保持差异，完善差异归因文档

**P7 - 实车数据回灌**:
- [ ] 实现 MCAP bag 回放功能
- [ ] 支持 Docker 回放实车数据
- [ ] 支持 Orin 回放实车数据
- [ ] 对比回放结果与实时运行结果

**P8 - 性能优化**:
- [ ] 优化 hil_core 算法性能 (目标: Orin 上 50Hz 稳定运行)
- [ ] 优化 UDP 传输 (减少丢包)
- [ ] 优化 Map Editor 渲染性能 (目标: 60 FPS)

---

## 4. 关键问题记录

### 4.1 已解决的问题

| 问题 | 根因 | 解决方法 |
|------|------|----------|
| Docker 启动失败 "operation not permitted" | 使用默认 entrypoint 切换用户失败 | 添加 `--entrypoint bash` 参数 |
| DDS 节点无法通信 | `CYCLONEDDS_URI` 配置错误 | 容器内使用 `CYCLONEDDS_URI=file:///cyclonedds.xml` |
| Orin 后台进程被回收 | SSH 会话结束后进程被 kill | 使用前台 SSH 或 `setsid` |
| Map Editor 找不到 libpugixml | RUNPATH 路径不匹配 | 设置 `LD_LIBRARY_PATH` |
| 配对永远为 0 | 按弧长 s 配对，闭环地图上 s 跳变 | 改为按世界坐标 (x,y) 配对 |

### 4.2 待解决的问题

| 问题 | 优先级 | 说明 |
|------|--------|------|
| 配对覆盖度低 (仅 10%) | P0 | 两车速度差异导致中段无法配对 |
| 横向偏差 0.325m (超阈值) | P1 | 控制器架构差异，非 bug |
| 地图闸机 POI 未更新 | P2 | 需要更新为 RViz 确认的 5020/7080 |
| Orin ROS1 适配未开始 | P3 | 未来需要封装为 ROS1 节点 |

---

## 5. 经验教训总结

### 5.1 架构设计

1. **核心算法与中间件解耦**: hil_core 设计为纯 C++17，无 ROS 依赖，便于跨平台部署
2. **协议版本化**: 使用 magic + version 字段，便于后续升级
3. **镜像机制**: 通过 mirror 端口复制数据，避免干扰主控制通道

### 5.2 调试技巧

1. **分层验证**: 先验证单模块 (如 hil_transport 单元测试)，再集成
2. **日志充分**: 每个关键步骤输出日志，便于定位问题
3. **前台运行**: Orin 程序必须前台 SSH 运行，后台会被回收
4. **容器环境**: 编译在 aw_dev，运行在 autoware_sim，避免环境混淆

### 5.3 常见陷阱

1. **UDP 丢包**: 局域网内丢包率 < 0.1%，但大载荷 (>64KB) 需要分块
2. **时钟同步**: 两端时钟差异 < 1ms 即可，无需 NTP 同步
3. **坐标转换**: ENU → Web Mercator 转换需要地图 origin 正确
4. **闭环地图**: 起点=终点，按弧长配对会跳变，必须按世界坐标

---

## 6. 参考文档

- `docs/hil_vs_sil_diff_report_final.md` - 差异分析完整报告
- `docs/hil_e2e_verification_manual.md` - 端到端验证手册 (旧版)
- `docs/hil_debug_manual.md` - 调试手册 (阶段 0-3.1)
- `docs/hil_protocol_manual.md` - 协议手册
- `docs/hil_network_setup_journey.md` - 网络配置踩坑记录

---

**文档状态**: 初版，待用户验证后更新  
**下次更新**: 根据验证反馈调整开发计划
