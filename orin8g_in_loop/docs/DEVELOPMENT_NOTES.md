# orin8g_in_loop 开发说明（纯 C++17，无 ROS）

> 本文档记录"零 ROS"方案下，模块间通信、调用时序、调度周期、线程模型的具体实现方式，
> 便于后续维护者理解为何这样设计，以及与 ROS 版本的对应关系。

---

## 1. 为什么不用 ROS

| 维度 | ROS 方案 | 本方案（纯 C++17） |
|------|---------|------------------|
| 运行环境 | 需要 ROS2 Jazzy / ROS1 Noetic | 仅 g++ + pthread，Orin 原生编译 |
| 启动依赖 | roscore / daemon / 参数服务器 | 单二进制，直接运行 |
| 消息传递 | topic/pub-sub + 序列化 | UDP 裸结构体 + 手动 memcpy |
| 定时器 | `rclcpp::WallTimer` | `std::thread` + `condition_variable::wait_until` |
| 回调模型 | 执行器线程池 | 独立 RX 线程 + 控制线程，原子缓存解耦 |

**核心原则**：收包与控制分离。RX 线程只刷新"最新值"原子缓存，控制线程按固定周期读缓存，
两者不互相阻塞。地图切换（大负载分片重组）不会打断控制周期。

---

## 2. 线程模型

```
┌─────────────────────────────────────────────────────────────┐
│  RX 线程（std::thread，阻塞 recv）                            │
│                                                              │
│  while (g_running) {                                         │
│    transport.recv(...)          // 阻塞，有包立即返回          │
│    解析消息类型                                          │
│    更新对应原子缓存：                                        │
│      POSE_CMD    → PoseInjector::update()   // mutex 保护     │
│      GLOBAL_TRAJ → RouteStore::setRoute()   // shared_ptr 切换│
│      SPEED_CMD   → PathPlanner::setCruiseSpeed()             │
│      GATE_CMD    → PathPlanner::markGateOpened()             │
│      GATE_POINTS → PathPlanner::setGatePoints()              │
│  }                                                           │
└─────────────────────────────────────────────────────────────┘
                          ↓ 原子/互斥保护的最新值
┌─────────────────────────────────────────────────────────────┐
│  控制线程（ControlScheduler，固定周期 50 Hz = 20 ms）          │
│                                                              │
│  每周期：                                                    │
│    1. 读 PoseInjector（带超时检查，500 ms）                    │
│    2. 读 RouteStore（shared_ptr 快照，无锁读）                 │
│    3. 生命周期判定：WAIT_MAP / WAIT_POSE / ACTIVE / STALE      │
│    4. LocalPathExtractor::extract()  → 局部几何轨迹            │
│    5. PathPlanner::plan()            → 车速/曲率/转角          │
│    6. 组装 CONTROL_CMD → sendto(控制对端) + sendto(镜像)       │
│    7. 每 100 ms 发一次 DIAG_SNAPSHOT（10 Hz）                  │
│    8. wait_until(next_deadline)  // 绝对时间，无累积漂移       │
└─────────────────────────────────────────────────────────────┘
                          ↑
┌─────────────────────────────────────────────────────────────┐
│  主线程（main）                                               │
│  - 初始化参数、创建线程                                        │
│  - 发送初始 MAP_REQUEST                                       │
│  - while(g_running) sleep(100ms) 等待 SIGINT                  │
│  - 收到信号后：scheduler.stop() → rx_thread.join()            │
└─────────────────────────────────────────────────────────────┘
```

---

## 3. 模块间通信机制

### 3.1 原子/互斥保护的数据流

| 数据 | 写方 | 读方 | 保护机制 |
|------|------|------|---------|
| 注入定位 | RX 线程 | 控制线程 | `PoseInjector` 内 `std::mutex` |
| 全局路线 | RX 线程 | 控制线程 | `RouteStore` 内 `shared_ptr<const RouteSnapshot>` + `std::mutex`（写时加锁，读时原子拷贝 shared_ptr） |
| 巡航速度 | RX 线程 | 控制线程 | `PathPlanner` 内 `std::mutex` |
| 闸机状态 | RX 线程 | 控制线程 | `PathPlanner` 内 `std::mutex` |
| 生命周期 | 控制线程 | 控制线程（自读） | `std::atomic<LifecycleState>` |
| 诊断发送时刻 | 控制线程 | 控制线程（自读） | `std::atomic<int64_t>` |

### 3.2 为什么用 shared_ptr 切换路线

`RouteStore::setRoute()` 构造新的 `RouteSnapshot`，加锁后替换 `current_`（`shared_ptr`）。
控制线程每周期 `current()` 拷贝一份 `shared_ptr`（原子引用计数），之后无锁读数据。
旧快照在控制线程读完后自动释放。这避免了读写锁的开销，也避免了路线更新时控制线程看到半写状态。

### 3.3 与 ROS 回调的对应关系

| ROS 概念 | 本方案实现 |
|---------|----------|
| `create_subscription<Msg>(topic, callback)` | RX 线程 `recv` + `if (msg_type == X) { cache.update(...) }` |
| `create_wall_timer(period, callback)` | `ControlScheduler` 固定周期循环 |
| `rclcpp::spin()` | 主线程 `while(g_running) sleep(100ms)` |
| 执行器线程池 | 不需要：RX 与控制已分离，无重入风险 |

---

## 4. 调用时序与周期

### 4.1 控制线程周期（50 Hz）

```cpp
// control_scheduler.hpp
auto next = steady_clock::now();
while (running_) {
    next += period;           // 20 ms
    callback();               // 执行控制逻辑
    wait_until(lk, next);     // 睡眠到绝对时刻，避免累积漂移
}
```

**关键**：用 `wait_until(next)` 而非 `sleep_for(period)`。
若控制逻辑耗时 2 ms，`sleep_for` 会导致周期变成 22 ms；`wait_until` 保持精确 20 ms。

### 4.2 诊断快照频率（10 Hz）

控制线程每周期检查：
```cpp
if (now - last_diag_send >= 100000) {  // 100 ms = 10 Hz
    last_diag_send = now;
    sendDiagSnapshot(...);
}
```
不单独起线程，避免额外调度开销。

### 4.3 POSE_CMD 注入频率（10 Hz，Docker 侧）

Docker 侧 `hil_gateway` 订阅 `/localization/kinematic_state`（10 Hz），
每次 `odomCallback` 触发时发送 `POSE_CMD`。Orin 控制线程 50 Hz 读最新值，
无需插值：10 Hz 注入 + 50 Hz 读取 = 最多 5 次重复读同一值，控制逻辑对定位延迟不敏感。

### 4.4 GLOBAL_TRAJ 重发频率（0.2 Hz = 5 s）

Docker 侧 `hil_gateway` 缓存路线，每 5 s 重发一次，确保晚启动的 Orin 能收到路线。
Orin 启动时额外发送 `MAP_REQUEST` 到 `peer_port+1`（默认 5501），Docker 侧立即回复。

---

## 5. 生命周期状态机

```
WAIT_MAP ──(收到 GLOBAL_TRAJ)──▶ WAIT_POSE
WAIT_POSE ──(收到 POSE_CMD 且未超时)──▶ ACTIVE
ACTIVE ──(定位超时 500 ms / 路线无效)──▶ STALE
STALE ──(恢复有效输入)──▶ ACTIVE
```

- `WAIT_MAP`：无路线，输出零控制指令
- `WAIT_POSE`：有路线但无定位，输出零控制指令
- `ACTIVE`：正常控制
- `STALE`：运行中失效，输出零控制指令 + 诊断快照说明原因

**注意**：状态机只检查"是否有有效输入"，不检查"输入是否合理"（如定位跳变）。
合理性检查留给地图编辑器对比工具。

---

## 6. 与 `hil_orin`（旧版）的对比

| 维度 | `hil_orin`（旧） | `orin8g_in_loop`（新） |
|------|-----------------|----------------------|
| 位姿来源 | 内部 `stepKinematics()` 积分 | Docker `POSE_CMD` 注入 |
| 主循环 | 阻塞 `recv` + `sleep_for(20ms)` | 独立 RX 线程 + 固定周期控制线程 |
| 局部轨迹 | `planner.plan()` 内部模型推演 | 从全局路线按 `s` 截取纯几何点列 |
| 车辆状态上报 | 每轮积分后上报 | 仅转发注入定位 + 控制几何 |
| `LOCAL_PLAN` | 忽略 | 忽略（Docker 规划结果，不参与 Orin 控制） |

---

## 7. 构建与运行

```bash
# x86 本地编译（NUC 上验证逻辑）
cd orin8g_in_loop
make all

# 运行（参数：对端IP 对端端口 本地端口 镜像IP 镜像端口 控制频率）
./build/orin8g_in_loop 192.168.100.1 5500 5500 192.168.100.1 5502 50

# aarch64 交叉编译（Orin 上直接编译）
# 在 Orin 上：
g++ -std=c++17 -O2 -I include -I ../hil_transport/include -I ../hil_core/include \
    src/*.cpp ../hil_transport/src/udp_transport.cpp ../hil_core/src/vehicle_model.cpp \
    -o orin8g_in_loop -lpthread
```

---

## 8. 后续开发注意事项

1. **不引入 ROS 依赖**：即使只是 `rclcpp::Time`，也改用 `std::chrono`。
2. **收包线程不做控制逻辑**：RX 线程只刷新缓存，任何计算都在控制线程。
3. **路线更新用 shared_ptr 切换**：不要用 `std::vector` 直接替换，避免控制线程读到半写状态。
4. **控制周期用绝对时间**：`wait_until(next)` 而非 `sleep_for(period)`。
5. **诊断快照降频**：10 Hz 足够，避免占用控制周期时间。
6. **参数硬编码在 `main.cpp`**：后续可改为命令行或配置文件，但保持简单。

---

## 9. 已确认决策（2026-12-25）

1. **`POSE_CMD` 来源与频率**：Docker 侧 `hil_gateway` 的 `odomCallback`，10 Hz。
2. **全局路线版本控制**：暂不引入 `route_id` + `checksum`，`MAP_META` 已携带 scene_id + checksum。
3. **局部轨迹截取窗口**：向后 10 m、向前 60 m。
4. **预瞄时距**：固定 1.5 s，预瞄距离 = v × 1.5，clamp [4, 20] m。
5. **诊断快照**：分步实现。第一阶段只含预瞄点 + 控制几何；最终版本包含完整局部轨迹点列。
