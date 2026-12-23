# HiL 消息协议维护手册

**版本**：1.0  
**日期**：2026-12-23  
**适用对象**：协议维护人员、算法开发者、系统集成人员

---

## 1. 协议概述

### 1.1 设计原则

- **二进制传输**：所有消息使用紧凑的二进制格式，无文本解析开销
- **定长头部**：24 字节固定头部，包含消息类型、序列号、时间戳
- **变长载荷**：载荷大小由头部 `payload_len` 字段指定
- **单次发送**：header + payload 作为单个 UDP 数据报发送（原子性）
- **跨架构兼容**：使用固定宽度类型（`uint32_t`、`int64_t` 等），小端序

### 1.2 传输层

- **协议**：UDP 单播
- **端口**：默认 5500（可配置）
- **最大载荷**：65536 字节（`TransportConfig::max_payload_size`）
- **超时**：100ms 接收超时（`SO_RCVTIMEO`）

---

## 2. 消息头结构（HilHeader）

**大小**：24 字节（固定）

```cpp
#pragma pack(push, 1)
struct HilHeader {
    uint32_t magic;         // 魔数：0x48494C31 ("HIL1")
    uint16_t version;       // 协议版本：当前为 1
    uint16_t msg_type;      // 消息类型（见第 3 节）
    uint32_t seq;           // 单调序列号（用于丢包检测）
    int64_t timestamp_us;   // 发送时间戳（微秒，Unix epoch）
    uint16_t source_id;     // 来源标识：1=上位机，2=下位机，3=地图编辑器
    uint16_t payload_len;   // 载荷字节数（不含 header）
};
#pragma pack(pop)
```

**字段说明**：
- `magic`：用于快速验证消息有效性，固定为 `0x48494C31`
- `version`：协议版本号，当前为 1，后续扩展时递增
- `seq`：每个发送端独立递增，接收端用 `PacketStats` 检测丢包
- `timestamp_us`：发送端的本地时间戳（微秒），用于延迟测量
- `source_id`：区分消息来源，便于多对多通信场景

---

## 3. 消息类型枚举

```cpp
enum class MsgType : uint16_t {
    GLOBAL_TRAJ = 1,    // 上位机→下位机：全局轨迹
    LOCAL_PLAN = 2,     // 上位机→下位机：局部规划轨迹
    GATE_CMD = 3,       // 上位机→下位机：闸机指令
    SPEED_CMD = 4,      // 上位机→下位机：速度指令
    VEHICLE_STATE = 5,  // 下位机→上位机：车辆状态
    CONTROL_CMD = 6,    // 下位机→上位机：控制指令
    CTRL_FRAME = 7,     // 下位机→上位机：控制帧（预留）
    SYNC = 8            // 双向：同步/心跳
};
```

**扩展规则**：
- 新增消息类型时，在枚举末尾追加，值递增（9, 10, 11...）
- 不要复用已废弃的类型值
- 在 `protocol.hpp` 中定义对应的载荷结构体

---

## 4. 消息载荷结构体

### 4.1 GLOBAL_TRAJ（全局轨迹）

**方向**：上位机 → 下位机  
**载荷大小**：12 字节 + N × 49 字节（N = 轨迹点数）

```cpp
#pragma pack(push, 1)
struct HilGlobalTraj {
    uint32_t count;          // 轨迹点数量
    double interval_m;       // 插值间隔（米）
    // 后接 count 个 HilTrajPoint
};

struct HilTrajPoint {
    double t;                // 累积时间（秒）
    double x, y;             // 位置（米，ENU 坐标系）
    double theta;            // 航向角（弧度，[-π, π]）
    double v;                // 速度（m/s，负值表示倒车）
    double delta;            // 前轮转角（弧度）
    uint8_t gear_reverse;    // 档位：0=前进，1=倒车
};
#pragma pack(pop)
```

**使用示例**：
```cpp
// 发送端
HilGlobalTraj gh{.count = 10, .interval_m = 0.2};
std::vector<HilTrajPoint> points(10);
// ... 填充 points ...
std::vector<uint8_t> payload;
payload.resize(sizeof(HilGlobalTraj) + 10 * sizeof(HilTrajPoint));
std::memcpy(payload.data(), &gh, sizeof(gh));
for (int i = 0; i < 10; ++i) {
    std::memcpy(payload.data() + sizeof(gh) + i * sizeof(HilTrajPoint),
                &points[i], sizeof(HilTrajPoint));
}
transport.send(make_header(MsgType::GLOBAL_TRAJ, 1, seq++, ts), 
               payload.data(), payload.size());

// 接收端
HilGlobalTraj gh;
std::memcpy(&gh, buffer, sizeof(gh));
for (uint32_t i = 0; i < gh.count; ++i) {
    HilTrajPoint pt;
    std::memcpy(&pt, buffer + sizeof(gh) + i * sizeof(HilTrajPoint),
                sizeof(pt));
    // ... 处理 pt ...
}
```

### 4.2 LOCAL_PLAN（局部规划轨迹）

**方向**：上位机 → 下位机  
**载荷大小**：28 字节 + N × 49 字节

```cpp
#pragma pack(push, 1)
struct HilLocalPlanHeader {
    uint32_t count;              // 轨迹点数量
    double planning_horizon;     // 规划时域（秒）
    double current_speed;        // 当前车速（m/s）
    int64_t plan_ts_us;          // 规划时间戳（微秒）
};
// 后接 count 个 HilTrajPoint（同 GLOBAL_TRAJ）
#pragma pack(pop)
```

**说明**：与 GLOBAL_TRAJ 类似，但包含规划元数据，用于短时域轨迹跟踪。

### 4.3 GATE_CMD（闸机指令）

**方向**：上位机 → 下位机  
**载荷大小**：14 字节（固定）

```cpp
#pragma pack(push, 1)
struct HilGateCmd {
    uint8_t side;     // 闸机侧：0=左，1=右
    uint8_t action;   // 动作：0=关闭，1=打开
    uint32_t seq;     // 指令序列号
    int64_t ts_us;    // 时间戳（微秒）
};
#pragma pack(pop)
```

**使用场景**：上位机识别到闸机后，下发开闸指令给下位机。

### 4.4 SPEED_CMD（速度指令）

**方向**：上位机 → 下位机  
**载荷大小**：17 字节（固定）

```cpp
#pragma pack(push, 1)
struct HilSpeedCmd {
    double target_speed;  // 目标速度（m/s，正值前进，负值倒车）
    uint8_t enable;       // 使能：0=禁用（不限速），1=启用
    int64_t ts_us;        // 时间戳（微秒）
};
#pragma pack(pop)
```

**使用场景**：
- 上位机键盘控速：实时下发目标速度
- 场景规划限速：下发最大允许速度

### 4.5 VEHICLE_STATE（车辆状态）

**方向**：下位机 → 上位机  
**载荷大小**：64 字节（固定）

```cpp
#pragma pack(push, 1)
struct HilVehicleState {
    double x, y;          // 位置（米）
    double theta;         // 航向角（弧度）
    double v;             // 速度（m/s）
    double delta;         // 前轮转角（弧度）
    double gear;          // 档位：-1=倒车，0=空挡，1=前进
    double beta;          // 侧偏角（弧度，预留）
    int64_t ts_us;        // 时间戳（微秒）
};
#pragma pack(pop)
```

**使用场景**：下位机回传车辆状态，上位机用于可视化、一致性对比、实车数据回灌。

### 4.6 CONTROL_CMD（控制指令）

**方向**：下位机 → 上位机  
**载荷大小**：32 字节（固定）

```cpp
#pragma pack(push, 1)
struct HilControlCmd {
    double accel;   // 加速度指令（m/s²）
    double steer;   // 转角指令（弧度）
    double gear;    // 档位指令
    int64_t ts_us;  // 时间戳（微秒）
};
#pragma pack(pop)
```

**使用场景**：下位机回传控制指令，上位机用于调试、记录、对比。

### 4.7 SYNC（同步/心跳）

**方向**：双向  
**载荷大小**：14 字节（固定）

```cpp
#pragma pack(push, 1)
struct HilSync {
    uint16_t proto_ver;     // 协议版本
    uint32_t caps;          // 能力位掩码（预留）
    int64_t sender_ts_us;   // 发送端时间戳（微秒）
};
#pragma pack(pop)
```

**使用场景**：定期发送心跳，检测连接状态；或用于时间同步。

---

## 5. 新增消息类型流程

### 5.1 步骤清单

1. **在 `protocol.hpp` 中添加枚举值**
   ```cpp
   enum class MsgType : uint16_t {
       // ... 现有类型 ...
       NEW_MSG = 9  // 新增
   };
   ```

2. **定义载荷结构体**
   ```cpp
   #pragma pack(push, 1)
   struct HilNewMsg {
       uint32_t field1;
       double field2;
       int64_t timestamp_us;
   };
   #pragma pack(pop)
   static_assert(sizeof(HilNewMsg) == 16, "HilNewMsg must be 16 bytes");
   ```

3. **在 `codec.hpp` 中添加编解码支持**（如果结构体变长）
   - 定长结构体：直接使用 `encode()`/`decode()`
   - 变长结构体：参考 `HilGlobalTraj` 的实现模式

4. **在发送端（上位机/下位机）添加发送逻辑**
   ```cpp
   HilNewMsg msg{...};
   auto hdr = make_header(MsgType::NEW_MSG, source_id, seq++, ts);
   transport.send(hdr, &msg, sizeof(msg));
   ```

5. **在接收端添加处理逻辑**
   ```cpp
   if (msg_type == MsgType::NEW_MSG && payload_len >= sizeof(HilNewMsg)) {
       HilNewMsg msg;
       std::memcpy(&msg, payload_buf.data(), sizeof(msg));
       // ... 处理 msg ...
   }
   ```

6. **更新本文档**
   - 在第 3 节添加枚举值说明
   - 在第 4 节添加结构体定义和使用示例
   - 更新版本号和日期

### 5.2 注意事项

- **结构体对齐**：必须使用 `#pragma pack(push, 1)` 确保紧凑布局
- **大小验证**：必须添加 `static_assert(sizeof(Struct) == N)` 验证
- **字节序**：当前实现假设小端序（x86/aarch64 均为小端）
- **变长数组**：参考 `HilGlobalTraj` 模式，header 中记录 `count`，后接 `count` 个元素
- **向后兼容**：新增字段时，旧版本接收端应能忽略（通过 `payload_len` 判断）

---

## 6. 编解码辅助函数

### 6.1 编码（发送端）

```cpp
#include "hil_transport/codec.hpp"

// 定长载荷
HilVehicleState state{...};
auto hdr = make_header(MsgType::VEHICLE_STATE, 1, seq++, ts);
transport.send(hdr, &state, sizeof(state));

// 变长载荷（如轨迹）
std::vector<uint8_t> payload;
payload.resize(sizeof(HilGlobalTraj) + n * sizeof(HilTrajPoint));
std::memcpy(payload.data(), &traj_header, sizeof(traj_header));
// ... 填充 points ...
transport.send(hdr, payload.data(), payload.size());
```

### 6.2 解码（接收端）

```cpp
#include "hil_transport/codec.hpp"

HilHeader header;
std::vector<uint8_t> buffer(65536);
size_t payload_len = 0;

if (transport.recv(header, buffer.data(), buffer.size(), payload_len)) {
    MsgType type = static_cast<MsgType>(header.msg_type);
    
    if (type == MsgType::VEHICLE_STATE && payload_len >= sizeof(HilVehicleState)) {
        HilVehicleState state;
        std::memcpy(&state, buffer.data(), sizeof(state));
        // ... 处理 state ...
    }
}
```

### 6.3 丢包检测

```cpp
#include "hil_transport/codec.hpp"

PacketStats stats;
// 每次发送时
stats.record_sent();

// 每次接收时
stats.record_received(header.seq);

// 查询统计
std::cout << "Sent: " << stats.sent 
          << ", Received: " << stats.received
          << ", Lost: " << stats.lost
          << ", Loss rate: " << stats.loss_rate() * 100 << "%" << std::endl;
```

---

## 7. 调试与测试

### 7.1 单元测试

**位置**：`hil_transport/test/test_protocol.cpp`

**运行**：
```bash
cd hil_transport
mkdir -p build && cd build
cmake .. && make
./test_protocol
```

**验证内容**：
- 结构体大小（`static_assert`）
- 编解码往返一致性
- `PacketStats` 丢包检测逻辑

### 7.2 回环测试

**位置**：`/tmp/test_udp_loop.cpp`（临时测试文件）

**功能**：
- 启动两个 `UdpTransport`（发送端 + 接收端）
- 发送多轨迹点消息，验证完整往返
- 发送控制指令，验证小载荷往返

### 7.3 端到端集成测试

**步骤**：
1. 启动下位机 `hil_main`（Orin 或本地）
2. 启动测试客户端（发送 GLOBAL_TRAJ + SPEED_CMD）
3. 观察下位机是否返回 VEHICLE_STATE + CONTROL_CMD
4. 统计消息数量和最终速度

**示例**：
```bash
# 终端 1：启动下位机
./hil_main 172.16.21.250 5500 5500

# 终端 2：启动测试客户端
./e2e_test_client
# 输出：
# [client] sent GLOBAL_TRAJ
# [client] sent SPEED_CMD
# [STATE] x=0.004 v=0.009 seq=0
# ...
# [client] got 33 VEHICLE_STATE, 33 CONTROL_CMD in 4s
# === E2E TEST PASSED ===
```

### 7.4 跨架构兼容性测试

**步骤**：
1. 在 x86_64 上编码消息到文件
2. 传输到 aarch64（Orin）
3. 在 aarch64 上解码并验证数值

**工具**：`/tmp/cross_encode.cpp`、`/tmp/cross_decode.cpp`

---

## 8. 常见问题与排查

### 8.1 接收端崩溃（`std::bad_alloc`）

**可能原因**：
- `#pragma pack` 不匹配，导致结构体布局损坏
- 载荷长度与实际数据不符
- 内存越界访问

**排查步骤**：
1. 检查 `protocol.hpp` 中所有 `#pragma pack` 是否平衡（push/pop 配对）
2. 用 ASan 编译运行：`g++ -fsanitize=address -g ...`
3. 检查 `payload_len` 是否 >= 结构体大小

### 8.2 消息丢失或乱序

**可能原因**：
- UDP 网络抖动（WiFi 环境常见）
- 发送端分多次 `sendto()`（已修复为单次发送）
- 接收端缓冲区太小

**排查步骤**：
1. 检查 `PacketStats::loss_rate()`
2. 用 `tcpdump` 抓包验证数据报完整性：
   ```bash
   tcpdump -i any udp port 5500 -w /tmp/hil.pcap
   ```
3. 增大 `max_payload_size`（如果消息较大）

### 8.3 时间戳异常

**可能原因**：
- 发送端未设置 `timestamp_us`
- 时区/时钟不同步

**排查步骤**：
1. 检查发送端是否正确填充 `timestamp_us`
2. 使用 `std::chrono::system_clock::now()` 获取 Unix 时间戳
3. 考虑使用 NTP 同步两端时钟

---

## 9. 版本历史

| 版本 | 日期 | 变更内容 |
|------|------|----------|
| 1.0 | 2026-12-23 | 初始版本：8 种消息类型，24 字节头部，UDP 传输 |

**后续扩展计划**：
- 添加 CTRL_FRAME 详细定义（当前预留）
- 支持 TCP 传输（可靠传输场景）
- 支持共享内存传输（低延迟场景）
- 添加消息加密/认证（安全场景）

---

## 10. 相关文档与代码

- **协议定义**：`hil_transport/include/hil_transport/protocol.hpp`
- **编解码**：`hil_transport/include/hil_transport/codec.hpp`
- **传输实现**：`hil_transport/src/udp_transport.cpp`
- **调试手册**：`docs/hil_debug_manual.md`
- **开发计划**：`docs/hil_cross_platform_plan.md`

---

**维护人员**：[填写姓名]  
**联系方式**：[填写邮箱/电话]  
**最后更新**：2026-12-23
