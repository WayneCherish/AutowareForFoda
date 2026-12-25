# orin8g_in_loop 架构说明（纯 C++17，无 ROS）

> 目标：在 Orin Nano 8G（aarch64, Ubuntu 20.04 / JetPack 5.x）上，以纯 C++17 实现
> 控制器在环（HiL）最小闭环：**Docker 注入定位 → 全局地图截取局部轨迹 → 规划车速与方向盘转角 → 输出控制指令**。
> 不使用车辆模型积分推算车辆位姿；车辆几何参数（轴距、最大转角）仅用于曲率/半径/转角换算。

---

## 1. 与现有 `hil_orin` 的关系

| 维度 | 当前 `hil_orin`（开环记录） | `orin8g_in_loop`（本目录，闭环 HiL） |
|------|---------------------------|-------------------------------------|
| 位姿来源 | 内部 `stepKinematics()` 积分 | Docker 通过 `POSE_CMD` 注入 |
| 主循环驱动 | 阻塞 `recv` + 每轮 `sleep_for(20ms)` | 独立 RX 线程 + 固定周期控制线程 |
| 局部轨迹 | `planner.plan()` 内部模型推演出的点列 | 从全局路线按当前 `s` 截取的纯几何点列 |
| 车辆状态上报 | 每轮积分后上报 | 仅转发注入的定位 + 计算出的控制几何 |
| `LOCAL_PLAN` | 忽略 | 忽略（Docker 侧规划结果，不参与 Orin 控制） |

本目录代码与 `hil_orin` 并存，不修改原目录，便于回退对比。

---

## 2. 模块划分与目录结构

```
orin8g_in_loop/
├── include/
│   ├── pose_injector.hpp      # Docker 定位注入与时效管理
│   ├── route_store.hpp        # 全局路线缓存、版本校验、原子切换
│   ├── local_path.hpp         # 位姿投影、局部几何轨迹截取、自车坐标转换
│   ├── path_planner.hpp       # 预瞄点、车速、曲率/半径、方向盘转角
│   ├── control_scheduler.hpp  # 固定周期控制调度（独立于收包）
│   └── diag_snapshot.hpp      # 诊断快照（供地图编辑器对比）
├── src/
│   ├── main.cpp               # 入口：初始化、线程启动、信号处理
│   ├── pose_injector.cpp
│   ├── route_store.cpp
│   ├── local_path.cpp
│   ├── path_planner.cpp
│   ├── control_scheduler.cpp
│   └── diag_snapshot.cpp
├── test/
│   ├── test_local_path.cpp    # 局部轨迹截取单元测试
│   └── test_planner.cpp       # 车速/曲率/转角换算测试
└── docs/
    └── ARCHITECTURE.md        # 本文件
```

---

## 3. 线程模型与调用时序

```
┌─────────────────────────────────────────────────────────────┐
│  RX 线程（独立 std::thread）                                  │
│  - 阻塞 recv，收到包立即解析                                    │
│  - POSE_CMD   → PoseInjector::update()（原子写最新值+时间戳）    │
│  - GLOBAL_TRAJ→ RouteStore::setRoute()（双缓冲+版本原子切换）     │
│  - GATE_CMD   → PathPlanner::markGateOpened()（原子集合）        │
│  - SPEED_CMD  → PathPlanner::setCruiseSpeed()                 │
│  - MAP_META   → RouteStore::setMapMeta()                     │
│  - GATE_POINTS→ PathPlanner::setGatePoints()                 │
│  收包线程绝不执行控制逻辑，只刷新最新值缓存。                       │
└─────────────────────────────────────────────────────────────┘
                          ↓ 原子最新值
┌─────────────────────────────────────────────────────────────┐
│  控制线程（固定周期，默认 50 Hz = 20 ms）                       │
│  while (running) {                                           │
│    1. 读取 PoseInjector 最新定位（带时间戳检查）                   │
│    2. 读取 RouteStore 当前路线（原子快照）                       │
│    3. 生命周期检查：WAIT_MAP / WAIT_POSE / ACTIVE / STALE      │
│    4. LocalPath::extract()：位姿投影 → 截取局部几何轨迹            │
│    5. PathPlanner::plan()：预瞄点 → 车速 → 曲率 → 方向盘转角      │
│    6. 组装 CONTROL_CMD + DIAG_SNAPSHOT                        │
│    7. sendto(控制对端) + sendto(对比镜像)                       │
│    8. sleep_until(next_deadline)  // 绝对时间，避免累积漂移        │
│  }                                                           │
└─────────────────────────────────────────────────────────────┘
```

### 3.1 为什么不用 ROS 的回调/定时器

- Orin 端无 ROS1/ROS2 环境，纯 C++ 必须自建调度。
- ROS 的 `rclcpp::WallTimer` 本质也是独立线程 + `condition_variable::wait_until`，
  这里用 `std::thread` + `std::condition_variable::wait_until` 达到相同效果。
- 收包与控制解耦后，地图切换（大负载、分片重组）不会阻塞控制周期。

### 3.2 周期与超时参数（可配置，默认值）

| 参数 | 默认 | 说明 |
|------|------|------|
| `control_freq_hz` | 50 | 控制线程周期 |
| `pose_send_hz` | 10 | `POSE_CMD` 注入频率（Docker 侧，与 `publish_rate_hz` 对齐） |
| `pose_timeout_ms` | 500 | 定位超时 → STALE |
| `route_timeout_ms` | 2000 | 路线超时 → STALE |
| `preview_time_s` | 1.5 | 预瞄时距（秒），固定值，预瞄距离 = v × 1.5，clamp [4,20] m |
| `local_window_back_m` | 10 | 局部轨迹向后截取长度（已确认） |
| `local_window_fwd_m` | 60 | 局部轨迹向前截取长度（已确认） |
| `diag_send_hz` | 10 | 诊断快照发送频率（降低带宽） |

### 3.3 生命周期状态机

```
WAIT_MAP ──(收到 GLOBAL_TRAJ + MAP_META 校验通过)──▶ WAIT_POSE
WAIT_POSE ──(收到 POSE_CMD 且未超时)──▶ ACTIVE
ACTIVE ──(定位超时 / 路线超时 / 版本不匹配)──▶ STALE
STALE ──(恢复有效输入)──▶ ACTIVE
任意状态 ──(收到 GATE_CMD close 且车辆未停)──▶ 减速停车（仍算 ACTIVE 子状态）
```

`STALE` 时控制输出为 `accel=0, steer=0, gear=0`，并持续发送诊断快照说明原因。

---

## 4. 数据流与消息映射

### 4.1 输入消息（Docker/MapEditor → Orin）

| 消息 | 来源 | 频率 | 用途 |
|------|------|------|------|
| `GLOBAL_TRAJ` | hil_gateway / map_editor | 启动时 + 每 5s 重发 | 全局路线几何 |
| `MAP_META` | map_editor | 随路线 | scene_id + checksum 校验 |
| `POSE_CMD`（新增） | hil_gateway | ≥10 Hz | 注入 Docker 参考车辆位姿 |
| `SPEED_CMD` | hil_gateway | 事件驱动 | 巡航速度上限 |
| `GATE_CMD` | hil_gateway | 事件驱动 | 闸机开/关 |
| `GATE_POINTS` | map_editor | 启动时 | 闸机弧长位置 |

### 4.2 输出消息（Orin → Docker/MapEditor）

| 消息 | 去向 | 频率 | 内容 |
|------|------|------|------|
| `CONTROL_CMD` | 控制对端 + 镜像 | 50 Hz | accel, steer, gear |
| `DIAG_SNAPSHOT`（新增） | 镜像（对比 hub） | 10 Hz | 局部轨迹点列、预瞄点、目标曲率/半径、当前定位、生命周期状态 |

### 4.3 新增消息定义（需同步修改 `hil_transport/protocol.hpp`）

```cpp
// Docker -> Orin: 注入定位
struct HilPoseCmd {
    double x, y, theta;       // 世界坐标位姿
    double v;                 // 当前速度（用于预瞄距离计算，可选）
    int64_t ts_us;            // 定位时间戳（微秒）
    uint32_t seq;
};

// Orin -> 镜像: 诊断快照
struct HilDiagSnapshot {
    // 当前定位（转发注入值）
    double pose_x, pose_y, pose_theta;
    int64_t pose_ts_us;
    // 生命周期
    uint8_t lifecycle_state;  // 0=WAIT_MAP,1=WAIT_POSE,2=ACTIVE,3=STALE
    uint8_t map_ready;
    uint8_t pose_ready;
    // 局部轨迹（自车坐标系，固定点数）
    uint32_t local_point_count;
    // 预瞄与控制几何
    double lookahead_distance;   // m
    double lookahead_x, lookahead_y;  // 自车坐标预瞄点
    double target_speed;         // m/s
    double target_curvature;     // 1/m
    double target_radius;        // m
    double steer_angle;          // rad（方向盘转角）
    double wheelbase;            // m
    int64_t ts_us;
};
```

---

## 5. 核心算法边界

### 5.1 局部轨迹截取（`local_path.hpp`）

输入：全局路线点列（世界坐标）、当前位姿 `(x, y, theta)`。
输出：自车坐标系下的局部几何点列（不含速度、不含模型推演）。

```
1. 位姿投影：在路线上找到最近点索引 i（带前向窗口约束，防止自交跳跃）
2. 计算投影弧长 s_proj
3. 截取窗口：[s_proj - back_m, s_proj + fwd_m] 内的所有路线点
4. 坐标转换：世界坐标 → 自车坐标（以当前位姿为原点，theta 为朝向）
5. 输出点列：{x_ego, y_ego, s_relative, curvature_at_point}
```

**关键**：此处的曲率是路线几何曲率（相邻三点外接圆），与车辆模型无关。

### 5.2 路径规划（`path_planner.hpp`）

输入：局部几何轨迹、当前速度 `v`、预瞄时距 `T`、巡航上限 `v_cruise`、闸机状态。
输出：`ControlTarget { v_target, steer_angle, target_radius, lookahead_point }`。

```
1. 预瞄距离 L = clamp(v * T, L_min, L_max)
2. 在局部轨迹上找弧长 = L 的点作为预瞄点
3. 预瞄点曲率 κ（几何）→ 目标转弯半径 R = 1/κ
4. 方向盘转角 δ = atan(wheelbase / R)   // 阿克曼几何
5. 目标车速：
   - 曲率限速：v_curve = sqrt(a_lat_max / |κ|)
   - 闸机限速：前方有关闭闸机 → v_gate = sqrt(2 * decel * remaining)
   - v_target = min(v_cruise, v_curve, v_gate)
6. 输出 ControlTarget
```

**无车辆模型积分**：不推演下一步位姿，不更新 `current_state.x/y/theta`。

### 5.3 与 `hil_core` 的关系

- 复用 `hil_core/src/vehicle_model.cpp` 中的纯几何函数：
  `steeringFromRadius()`, `radiusFromSteering()`, `lookaheadDistance()`
- **不复用** `stepKinematics()`（车辆模型积分）
- **不复用** `Planner::plan()`（内部含模型推演）
- `hil_core` 的 `TrajectoryStore` 可复用做路线存储，但需扩展版本字段

---

## 6. 与地图编辑器的对比接口

地图编辑器左下角新增"固定比例自车坐标视图"，直接叠加两端数据：

1. **局部几何轨迹**：Docker 和 Orin 各自从同一全局路线 + 各自定位截取的局部点列（自车坐标）。
2. **控制几何**：每端的预瞄点、预瞄距离、目标曲率/半径、方向盘转角。

对比逻辑：
- 位置差：两端投影到同一路线后的 `s` 差、横向差。
- 几何差：预瞄距离差、曲率差、转角差。
- 所有对比基于**同一时刻**的诊断快照（`ts_us` 对齐，容差 ±50 ms）。

---

## 7. 构建与部署

```bash
# x86 本地编译（NUC 上验证逻辑）
g++ -std=c++17 -O2 -I include -I ../hil_transport/include -I ../hil_core/include \
    src/*.cpp ../hil_transport/src/udp_transport.cpp ../hil_core/src/vehicle_model.cpp \
    -o orin8g_in_loop -lpthread

# aarch64 交叉编译（Orin 上）
# 在 Orin 直接 g++ 编译，或通过 Docker 交叉工具链
```

运行参数（命令行或配置文件）：
```
./orin8g_in_loop <control_peer_ip> <control_peer_port> <local_port> \
                 <mirror_ip> <mirror_port> <control_freq_hz>
```

---

## 8. 待确认事项（用户判断后再调整）

## 8. 已确认决策（2026-12-25）

1. **`POSE_CMD` 来源与频率**：来源为 Docker 侧 `hil_gateway` 的 `odomCallback`
   （订阅 `/localization/kinematic_state`）。Docker 端 `rtk_waypoint_follower`
   的 `publish_rate_hz` 默认 10.0 Hz，`hil_gateway` 的 `global_traj_resend_hz` 为 0.2 Hz。
   因此 `POSE_CMD` 按 **10 Hz** 注入，与 Docker 轨迹发布节奏对齐；Orin 控制周期
   50 Hz 高于此，控制线程读最新值缓存即可，无需插值。
2. **全局路线版本控制**：暂不引入显式 `route_id` + `checksum`。当前 `MAP_META`
   已携带 scene_id + checksum，`GLOBAL_TRAJ` 本体不加版本字段。
3. **局部轨迹截取窗口**：向后 10 m、向前 60 m，作为默认值。
4. **预瞄时距**：固定 1.5 s，预瞄距离 = v × 1.5，clamp 到 [4, 20] m。
5. **诊断快照**：分步实现。第一阶段只含预瞄点 + 控制几何（轻量）；最终版本
   包含完整局部轨迹点列（`local_point_count` + 点数组），用于地图编辑器左下角
   固定比例自车坐标视图的直接叠加对比。
