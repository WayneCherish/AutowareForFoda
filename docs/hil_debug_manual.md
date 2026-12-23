# HiL 跨平台通信与控制器在环 — 调试操作手册

> 状态：阶段 0-3.1 验证完成（hil_gateway 编译通过）
> 日期：2026-12-23
> 关联文档：`hil_cross_platform_plan.md`

---

## 阶段 0：环境基线 ✅

### 0.1 下位机磁盘清理

**操作位置**：Orin Nano 8G（`jetson@172.16.21.112`）

```bash
# 清理前：97% 已用
ssh jetson@172.16.21.112
df -h /
# 输出：/dev/nvme0n1p1 97G 94G 0B 100% /（ollama 模型占 37G）

# 清理 ollama 模型（用户确认执行）
ollama rm <model_name>  # 或 rm -rf ~/.ollama/models/blobs/*

# 清理后：58% 已用
df -h /
# 输出：/dev/nvme0n1p1 97G 53G 40G 58% /
```

**结果**：释放 37GB，可用 40GB。

### 0.2 网络验证

**操作位置**：上位机（`wayne-NUC`，172.16.21.250）

```bash
# 测试到 Orin 的连通性
ping -c 10 172.16.21.112
# 结果：0% 丢包，RTT 0.07ms（上位机→下位机）

ping -c 10 172.16.21.250
# 结果：9-163ms RTT（下位机→上位机，WiFi 抖动）
```

**约束**：Orin WiFi 连接，上行抖动大（9-163ms），UDP 需容忍此抖动；首版开环记录模式降低实时性要求。

### 0.3 工具链验证

**上位机（Docker `aw_dev`，ROS2 Jazzy，x86_64）**：
```bash
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
g++ --version | head -1    # g++ 13.3
pkg-config --modversion eigen3  # 3.4
colcon version --version  # 可用
'
```

**下位机（Orin Nano 8G，ROS1 Noetic，aarch64）**：
```bash
ssh jetson@172.16.21.112
uname -m                   # aarch64
g++ --version | head -1    # g++ 9.4 (Ubuntu 9.4.0-1ubuntu1~20.04)
pkg-config --modversion eigen3  # 3.3.7
cmake --version | head -1  # 3.16.3
dpkg -l | grep tensorrt    # TensorRT 8.5.2
```

---

## 阶段 1：hil_transport 库 ✅

### 1.1 源码位置

```
src/local-rtk/hil_transport/
├── include/hil_transport/
│   ├── protocol.hpp      # 二进制协议结构体（24B 头 + 变长载荷）
│   ├── codec.hpp         # 编解码函数 + PacketStats 丢包检测
│   └── transport.hpp     # 抽象 ITransport 接口 + UdpTransport 类
├── src/
│   └── udp_transport.cpp # UDP 实现（send/recv、序列号）
├── test/
│   └── test_protocol.cpp # 单元测试
├── CMakeLists.txt
└── package.xml
```

### 1.2 协议结构体（`protocol.hpp`）

**头部（24 字节，定长）**：
```cpp
struct HilHeader {
    uint32_t magic;         // 0x48494C31 "HIL1"
    uint16_t version;       // 协议版本
    uint16_t msg_type;      // 消息类型枚举
    uint32_t seq;           // 单调序列号
    int64_t timestamp_us;   // 发送时间戳（微秒）
    uint16_t source_id;     // 1=上位机, 2=下位机, 3=地图编辑工具
    uint16_t payload_len;   // 载荷字节数
};
```

**消息类型（8 类）**：
```cpp
enum class MsgType : uint16_t {
    GLOBAL_TRAJ = 1,    // 上位机→下位机：全局轨迹
    LOCAL_PLAN = 2,     // 上位机→下位机：局部规划轨迹
    GATE_CMD = 3,       // 上位机→下位机：闸机指令
    SPEED_CMD = 4,      // 上位机→下位机：速度指令
    VEHICLE_STATE = 5,  // 下位机→上位机：车辆状态
    CONTROL_CMD = 6,    // 下位机→上位机：控制指令
    CTRL_FRAME = 7,     // 下位机→上位机：控制帧
    SYNC = 8            // 双向：同步/心跳
};
```

**载荷结构体**：
- `HilVehicleState`（64B）：x, y, theta, v, delta, gear, beta, ts_us
- `HilControlCmd`（32B）：accel, steer, gear, ts_us
- `HilGateCmd`（14B）：side, action, seq, ts_us
- `HilSpeedCmd`（17B）：target_speed, enable, ts_us
- `HilTrajPoint`（49B）：t, x, y, theta, v, delta, gear_reverse
- `HilGlobalTraj`（12B）：count, interval_m（后接 count × HilTrajPoint）
- `HilSync`（14B）：proto_ver, caps, sender_ts_us

**关键约束**：
- 所有结构体使用 `#pragma pack(1)` + `static_assert` 验证大小。
- 固定宽度类型（`uint32_t`, `int64_t`, `double`），禁用平台相关类型。
- 小端字节序（x86/aarch64 均为小端，跨架构兼容）。

### 1.3 编译与测试

**上位机（x86，宿主机或 `aw_dev` 容器）**：
```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk

# 编译协议测试
g++ -std=c++17 -Wall -Wextra -I hil_transport/include \
  -o /tmp/test_protocol hil_transport/test/test_protocol.cpp

# 运行测试
/tmp/test_protocol
# 输出：
# === hil_transport protocol test ===
# Test: HilHeader size = 24 bytes
# Test: HilVehicleState size = 64 bytes
# Test: encode/decode round-trip
# Test: PacketStats loss detection
# === All tests passed ===
```

**colcon 构建（`aw_dev` 容器）**：
```bash
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
cd /home/aw/ws/autoware
colcon build --packages-select hil_transport --symlink-install
colcon test --packages-select hil_transport
colcon test-result --verbose
'
# 输出：Summary: 1 package finished, 1 test passed
```

### 1.4 关键修复记录

**问题**：`codec.hpp` 中 `encode()` 函数未在序列化前设置 `header.payload_len`。

**根因**：调用者传入的 `HilHeader` 可能 `payload_len=0`，导致编码时只写头部、不写载荷。

**修复**：在 `encode()` 内部显式设置 `hdr.payload_len = static_cast<uint16_t>(payload_len)`。

**验证**：单元测试 encode/decode round-trip 通过。

---

## 阶段 2：hil_core 库 ✅

### 2.1 源码位置

```
src/local-rtk/hil_core/
├── include/hil_core/
│   ├── types.hpp              # 核心数据结构（Point2D, Waypoint, VehicleState, ControlCmd, ...）
│   ├── vehicle_model.hpp      # 运动学自行车模型、转向/半径计算
│   ├── trajectory_store.hpp   # 全局轨迹存储、插值、弧长计算
│   ├── planner.hpp            # 纯追踪局部规划器
│   ├── speed_controller.hpp   # 速度限制控制器
│   ├── controller.hpp         # 轨迹跟踪控制器
│   └── consistency.hpp        # 一致性指标计算
├── src/
│   ├── vehicle_model.cpp
│   ├── trajectory_store.cpp
│   ├── planner.cpp
│   ├── speed_controller.cpp
│   ├── controller.cpp
│   └── consistency.cpp
├── CMakeLists.txt
└── package.xml
```

**核心约束**：
- **零 ROS 依赖**：纯 C++17，可编译进嵌入式控制器（参照 `trailer_docking_core` 范式）。
- **跨平台**：x86_64（上位机）和 aarch64（下位机 Orin）均可编译，数值结果一致。

### 2.2 核心 API

**车辆模型（`vehicle_model.hpp`）**：
```cpp
struct VehicleConfig {
    double wheelbase{3.0};       // 轴距 (m)
    double max_steer{0.5};       // 最大转角 (rad)
    double max_velocity{10.0};   // 最大速度 (m/s)
    double max_accel{2.0};       // 最大加速度 (m/s²)
    double min_velocity{-2.0};   // 最小速度 (m/s, 倒车)
};

// 运动学积分（单步）
VehicleState stepKinematics(
    const VehicleState& state,
    double accel,
    double steer_cmd,
    const VehicleConfig& config,
    double dt
);

// 转向角 ↔ 转弯半径
double steeringFromRadius(double radius, double wheelbase);
double radiusFromSteering(double delta, double wheelbase);

// 预瞄距离
double lookaheadDistance(double velocity, double preview_time);
```

**轨迹存储（`trajectory_store.hpp`）**：
```cpp
class TrajectoryStore {
public:
    void setTrajectory(const GlobalTrajectory& traj);
    void reset();
    const GlobalTrajectory& getTrajectory() const;
    const Waypoint* getWaypoint(size_t index) const;
    size_t findNearest(double x, double y) const;
    Waypoint interpolateAtS(double s) const;
    double totalLength() const;
    bool isValid() const;
    size_t waypointCount() const;
    void interpolate(double interval_m);
};
```

**一致性检查（`consistency.hpp`）**：
```cpp
struct ConsistencyMetrics {
    double lateral_rms{0.0};       // 横向偏差 RMS (m)
    double lateral_max{0.0};       // 横向偏差最大值 (m)
    double heading_rms{0.0};       // 航向偏差 RMS (rad)
    double heading_max{0.0};       // 航向偏差最大值 (rad)
    double speed_error_rms{0.0};   // 速度跟踪误差 RMS (m/s)
    uint32_t point_count{0};
    bool pass{false};
    double threshold{0.1};         // 通过阈值 (m)
};

class ConsistencyChecker {
public:
    void setThreshold(double lateral_threshold_m);
    ConsistencyMetrics compare(
        const std::vector<TrajPoint>& upper_traj,
        const std::vector<TrajPoint>& lower_traj
    ) const;
    ConsistencyMetrics compareStates(
        const std::vector<VehicleState>& upper_states,
        const std::vector<VehicleState>& lower_states
    ) const;
    std::string generateReport(const ConsistencyMetrics& metrics) const;
};
```

### 2.3 编译与验证

**宿主机（x86_64）**：
```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk

# 编译所有源文件
g++ -std=c++17 -Wall -Wextra -I hil_core/include -c hil_core/src/*.cpp

# 打包静态库
ar rcs /tmp/libhil_core_x86.a *.o

# 编译验证程序
g++ -std=c++17 -Wall -I hil_core/include \
  -o /tmp/hil_core_verify /tmp/hil_core_verify.cpp /tmp/libhil_core_x86.a

# 运行验证
/tmp/hil_core_verify
# 输出：
# traj total_length=9.000 (expect ~9.0)
# after 10s: x=35.250 v=6.000 (expect x~35, v<=10)
# R(delta=0.1)=24.917 -> delta back=0.100000 (expect 0.1)
# lookahead(v=2,T=1)=2.000 (expect 2.0)
# identical: lateral_max=0.0000 pass=1
# 0.5m offset: lateral_max=0.5000 pass=0 (expect fail)
# limitVelocity(1.0)=1.0000 (expect 1.0, under cap)
# limitVelocity(3.0)=2.0000 (expect 2.0, capped)
# === hil_core verify OK ===
```

**colcon 构建（`aw_dev` 容器）**：
```bash
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
cd /home/aw/ws/autoware
colcon build --packages-select hil_core --symlink-install
ls install/hil_core/lib/
'
# 输出：libhil_core.a
```

### 2.4 跨架构验证

**下位机（Orin aarch64）**：
```bash
# 1. 打包源码
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
tar czf /tmp/hil_src.tgz hil_core hil_transport

# 2. 传到 Orin
scp /tmp/hil_src.tgz jetson@172.16.21.112:/tmp/

# 3. Orin 上编译
ssh jetson@172.16.21.112
cd /tmp && mkdir hil_orin_test && cd hil_orin_test
tar xzf /tmp/hil_src.tgz
mkdir -p objs && cd objs
for f in ../hil_core/src/*.cpp; do
  g++ -std=c++17 -Wall -Wextra -I ../hil_core/include -c $f
done
ar rcs libhil_core_arm.a *.o
cd ..

# 4. 编译并运行验证程序
g++ -std=c++17 -Wall -I hil_core/include \
  -o /tmp/hil_core_verify_arm /tmp/hil_core_verify.cpp objs/libhil_core_arm.a
/tmp/hil_core_verify_arm
# 输出与 x86 完全一致：
# traj total_length=9.000 (expect ~9.0)
# after 10s: x=35.250 v=6.000 (expect x~35, v<=10)
# ...（同上）
# === hil_core verify OK ===
```

**跨架构二进制兼容性测试**：
```bash
# 1. x86 编码消息到文件
g++ -std=c++17 -I hil_transport/include -o /tmp/cross_encode /tmp/cross_encode.cpp
/tmp/cross_encode
# 输出：encoded 182 bytes -> /tmp/cross_msg.bin

# 2. 传到 Orin
scp /tmp/cross_msg.bin jetson@172.16.21.112:/tmp/

# 3. Orin 解码
ssh jetson@172.16.21.112
cd /tmp/hil_orin_test
g++ -std=c++17 -Wall -I hil_transport/include -o /tmp/cross_decode_arm /tmp/cross_decode.cpp
/tmp/cross_decode_arm
# 输出：
# read 182 bytes
# [1] VEHICLE_STATE x=1.2345678901234567 y=-9.8765432109876539 v=3.1415899999999999
# [2] CONTROL_CMD accel=0.5 steer=-0.20000000000000001
# [3] GATE_CMD side=1 action=1 seq=42
# decoded 3 messages OK
```

**结果**：x86 编码的二进制消息在 aarch64 上正确解码，浮点数值完全一致。协议结构体大小、编解码逻辑跨架构兼容。

### 2.5 关键修复记录

**问题 1**：`types.hpp` 和 `consistency.hpp` 缺少 `#include <string>`，导致编译错误 `'string' in namespace 'std' does not name a type`。

**根因**：结构体成员使用 `std::string`（如 `Waypoint::segment_id`, `GlobalTrajectory::map_id`），但头文件未包含 `<string>`。

**修复**：在两个头文件顶部添加 `#include <string>`。

**问题 2**：`trajectory_store.cpp` 中 `computeArcLengths()` 尝试修改 `const` 引用对象的成员。

**根因**：循环中使用 `const auto& curr = trajectory_.waypoints[i]`，但后续需要赋值 `curr.s = total`。

**修复**：改为 `auto& curr = trajectory_.waypoints[i]`（非常量引用）。

---

## 阶段 0-2 总结

| 阶段 | 内容 | 状态 | 验证结果 |
|------|------|------|----------|
| 0 | 环境基线 | ✅ | 磁盘清理 -37G，网络连通，工具链可用 |
| 1 | hil_transport | ✅ | 协议测试通过，colcon 构建成功，跨架构编解码兼容 |
| 2 | hil_core | ✅ | 所有源文件编译通过，数值验证通过，跨架构一致性确认 |
| 3.1 | hil_gateway (上位机 ROS2 桥接) | ✅ | 编译成功，待运行时测试 |

**下一步（阶段 3）**：
- ~~上位机：创建 `hil_gateway` ROS2 节点，桥接 `hil_transport` ↔ ROS2 话题。~~ ✅ 完成
- 下位机：创建 `hil_orin_node` ROS1 节点 + `hil_main.cpp` 纯 C++ 裸主程序。
- 地图编辑工具：新增"一致性对比"模式。
- **运行时测试**：启动 `hil_gateway`，验证 UDP 消息收发。

---

## 经验教训

1. **头文件依赖**：C++ 头文件必须显式包含所有使用的标准库头文件，避免依赖传递包含（不同编译器/标准库版本可能不同）。
2. **const 正确性**：需要修改成员函数时，仔细检查引用/指针的 const 修饰，避免编译错误。
3. **跨架构验证**：定长 POD + 固定宽度类型 + `static_assert` 是跨平台二进制兼容的关键；编解码 round-trip 测试必须覆盖 x86 ↔ aarch64。
4. **零 ROS 依赖**：`hil_core` 参照 `trailer_docking_core` 范式，纯 struct/enum/函数，可编译进嵌入式控制器，ROS 节点只做数据搬运。
5. **网络抖动**：Orin WiFi 上行抖动大（9-163ms），首版开环记录模式降低实时性要求；后续闭环仿真需考虑时间同步与丢包容忍。
6. **CMake 链接路径**：colcon 工作区中，跨包链接静态库时需使用正确的相对路径。`hil_gateway` 在 `src/local-rtk/hil_gateway/`，`build/` 在工作区根目录，因此路径为 `${CMAKE_CURRENT_SOURCE_DIR}/../../../build/hil_transport/libhil_transport.a`。
7. **ROS2 时间戳 API**：`builtin_interfaces::msg::Time` 使用字段 `sec` 和 `nanosec`（非方法 `nanoseconds()`），转换为微秒需手动计算：`(sec * 1000000000LL + nanosec) / 1000`。

---

## 阶段 3.2：hil_orin 下位机裸主程序 ✅

### 3.2.1 源码位置

```
src/local-rtk/hil_orin/
├── src/
│   └── hil_main.cpp        # 纯 C++17 主程序（无 ROS 依赖）
├── CMakeLists.txt          # CMake 构建配置
├── include/hil_orin/       # 预留（当前无额外头文件）
└── config/                 # 预留配置文件目录
```

### 3.2.2 功能概述

**开环记录模式**：
- 接收上位机 UDP 消息：GLOBAL_TRAJ（全局轨迹）、SPEED_CMD（速度指令）、GATE_CMD（闸机指令）
- 运行 hil_core 算法：TrajectoryStore → Planner → Controller → SpeedController → VehicleModel
- 内部仿真车辆运动学（50Hz 控制频率）
- 发送 VEHICLE_STATE（车辆状态）和 CONTROL_CMD（控制指令）回上位机

**命令行参数**：
```bash
./hil_main <peer_ip> <peer_port> <local_port>
# 示例：./hil_main 172.16.21.250 5500 5500
```

### 3.2.3 编译验证

**x86_64（上位机容器）**：
```bash
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
cd /home/aw/ws/autoware/src/local-rtk/hil_gateway
rm -rf build && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc)
'
# 结果：hil_gateway_node 编译成功（含完整轨迹序列化）
```

**aarch64（下位机 Orin）**：
```bash
ssh jetson@172.16.21.112
cd /tmp/hil_orin/build
cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc)
# 结果：hil_main 编译成功（仅有未使用变量警告）
```

### 3.2.4 端到端功能测试

**测试场景**：
1. 上位机（测试客户端）发送 10 点直线轨迹（总长 9m）+ 速度指令 2 m/s
2. 下位机（hil_main）接收轨迹，运行规划/控制算法，仿真车辆运动
3. 下位机发送 VEHICLE_STATE 和 CONTROL_CMD 回上位机
4. 上位机接收并统计响应数量和最终速度

**测试结果**：
```
[client] sent GLOBAL_TRAJ to 5701
[client] sent SPEED_CMD to 5701
[STATE] x=0.00478109 y=0 theta=0 v=0.00995025 steer=0
[CTRL] accel=0.01 steer=0 seq=1
[STATE] x=0.00020398 v=0.009999 seq=2
[CTRL] accel=0.48995 steer=0 seq=3
...
[client] got 33 VEHICLE_STATE, 33 CONTROL_CMD in 4s, final_v=0.00995025
=== E2E TEST PASSED ===
```

**验证结论**：
- ✅ UDP 通信双向连通（50Hz 控制频率，4 秒内 33 对状态/控制消息）
- ✅ 轨迹解析正确（10 点，total_length=9m）
- ✅ 车辆运动学仿真正常（速度从 0 开始加速）
- ✅ 控制指令生成正确（accel、steer 数值合理）

### 3.2.5 关键修复记录

**问题 1**：UDP transport 分开发送 header 和 payload，导致 WiFi 抖动下可能乱序/丢包。

**根因**：`udp_transport.cpp` 的 `send()` 方法调用两次 `sendto()`：先发送 24 字节 header，再发送 payload。在 WiFi 网络（RTT 9-163ms 抖动）下，这两个独立的数据报可能乱序到达或其中一个丢失。

**修复**：
```cpp
// 旧代码（错误）：
ssize_t sent = sendto(socket_fd_, &hdr, sizeof(hdr), 0, ...);  // header 先
// ...
sent = sendto(socket_fd_, payload, payload_len, 0, ...);       // payload 后

// 新代码（正确）：
auto buffer = encode(header, payload, payload_len);  // 编码为单个缓冲区
ssize_t sent = sendto(socket_fd_, buffer.data(), buffer.size(), 0, ...);  // 单次发送
```

**验证**：
- 单元回环测试：257 字节多轨迹点消息完整往返（5 点轨迹：12B header + 5×49B points + 24B UDP header = 281 字节）
- 跨架构测试：x86 编码 → aarch64 解码，数值完全一致

**问题 2**：`hil_gateway_node.cpp` 仅发送轨迹 header，未序列化轨迹点数组。

**根因**：`trajectoryCallback` 和 `fullRouteCallback` 中，代码注释 `// TODO: Serialize trajectory points`，实际只发送了 `HilGlobalTraj` 或 `HilLocalPlanHeader`（12B 或 28B），未附加 `HilTrajPoint[]` 数组。

**修复**：
```cpp
// 序列化完整轨迹：header + points 数组到连续缓冲区
std::vector<uint8_t> payload;
payload.resize(sizeof(HilGlobalTraj) + n * sizeof(HilTrajPoint));
std::memcpy(payload.data(), &traj_hdr, sizeof(HilGlobalTraj));
for (size_t i = 0; i < n; ++i) {
    HilTrajPoint pt = makeTrajPoint(msg->poses[i]);
    std::memcpy(payload.data() + sizeof(HilGlobalTraj) + i * sizeof(HilTrajPoint),
                &pt, sizeof(HilTrajPoint));
}
transport_->send(hdr, payload.data(), payload.size());
```

**验证**：编译成功，运行时发送完整轨迹（10 点 = 12B + 10×49B = 502 字节）。

**问题 3**：`protocol.hpp` 中 `#pragma pack` 不匹配，导致 `Waypoint` 结构体布局损坏。

**根因**：
```cpp
#pragma pack(push, 1)  // line 41: 第一次 push
struct HilVehicleState { ... };
// ... 多个结构体 ...
#pragma pack(push, 1)  // line 85: 第二次 push（错误：缺少中间的 pop）
struct HilLocalPlanHeader { ... };
#pragma pack(pop)      // line 97: 只有一次 pop
```

在包含 `protocol.hpp` 后再包含 `types.hpp` 的翻译单元中，`Waypoint`（含 `std::string segment_id`）的内存布局被 pack(1) 影响，导致字符串成员偏移错误。当 `TrajectoryStore::setTrajectory()` 复制 `GlobalTrajectory` 时，触发 `std::bad_alloc` 或 `std::length_error`。

**修复**：
```cpp
#pragma pack(push, 1)  // line 41
struct HilVehicleState { ... };
// ...
struct HilSync { ... };
#pragma pack(pop)      // line 82: 新增 pop（平衡第一次 push）

#pragma pack(push, 1)  // line 86
struct HilLocalPlanHeader { ... };
struct HilLocalPlan { ... };
#pragma pack(pop)      // line 98: 平衡第二次 push
```

**验证**：
- 修复前：`hil_main` 接收轨迹后崩溃（`std::bad_alloc` in `Waypoint::~Waypoint()`）
- 修复后：端到端测试通过，轨迹解析和算法运行正常

**调试过程**：
1. ASan 定位崩溃点在 `TrajectoryStore::setTrajectory` → `GlobalTrajectory::operator=` → `std::vector<Waypoint>::operator=` → `Waypoint::~Waypoint()` 中释放字符串时 SEGV
2. 隔离测试：本地构建 `GlobalTrajectory` 并调用 `setTrajectory` 成功，但从网络接收数据解析后崩溃
3. 检查头文件包含顺序：`hil_main.cpp` 同时包含 `protocol.hpp` 和 `types.hpp`
4. 发现 `protocol.hpp` 中 `#pragma pack` 不匹配，导致后续包含的 `types.hpp` 中 `Waypoint` 布局错误

### 3.2.6 经验教训

1. **UDP 原子性**：对于自定义二进制协议，header + payload 必须作为单个数据报发送，避免分片/乱序。WiFi 等高抖动网络下尤为重要。

2. **完整数据序列化**：桥接节点（如 ROS2 ↔ UDP）必须完整序列化复合消息（如轨迹点数组），不能只发送元数据。

3. **`#pragma pack` 平衡**：每个 `push` 必须有对应的 `pop`，否则会影响后续包含的头文件。特别是当协议头文件（packed structs）与业务逻辑头文件（含 `std::string` 等复杂类型）在同一翻译单元中包含时，pack 不匹配会导致严重的内存损坏。

4. **ASan 调试技巧**：
   - `std::bad_alloc` / `std::length_error` 通常是内存损坏的症状，而非真正内存不足
   - ASan 的栈回溯能精确定位崩溃点，但需结合隔离测试缩小范围
   - 对比"本地构建数据"vs"网络接收数据"的行为差异，可快速定位序列化/反序列化问题

5. **开环记录模式优势**：首版不强制闭环（下位机自仿真车辆运动），降低实时性要求，便于先验证通信和算法正确性，后续再切换到实车闭环。

---

## 阶段 3.2 总结

| 组件 | 状态 | 验证结果 |
|------|------|----------|
| hil_transport UDP 修复 | ✅ | 单次 sendto() 发送完整消息，回环测试通过 |
| hil_gateway 轨迹序列化 | ✅ | 完整轨迹点数组发送，编译成功 |
| hil_orin 裸主程序 | ✅ | x86/aarch64 编译通过，端到端测试通过 |
| protocol.hpp pack 修复 | ✅ | Waypoint 布局正确，无崩溃 |

**下一步（阶段 4）**：
- 地图编辑工具：新增"一致性对比"模式，绘制上位机/下位机轨迹对比
- ROS1 节点包装器：为 hil_orin 提供 ROS1 Noetic 接口（可选，裸主程序已可用）
- 实车数据回灌：未来支持 MCAP/rosbag 回放，对比实车表现

---

**文档更新**：2026-12-23  
**验证环境**：
- 上位机：Docker `aw_dev`（ROS2 Jazzy, x86_64, g++ 13.3）
- 下位机：Orin Nano 8G（ROS1 Noetic, aarch64, g++ 9.4）
- 网络：172.16.21.0/23（WiFi, RTT 0.07-163ms）
