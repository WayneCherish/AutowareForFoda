# HiL Docker-Orin 对比调试状态总结

**时间**: 2026-12-28 18:00 UTC+8  
**状态**: 系统运行中，Orin 控制循环被 LOCAL_PLAN 消息淹没

## 当前状态

### ✅ 已正常工作
1. **网络连通性**: NUC ↔ Orin 双向通信正常 (192.168.100.1 ↔ 192.168.100.2)
2. **Docker 端**: hil_gateway 运行中，发送 GLOBAL_TRAJ/POSE_CMD/LOCAL_PLAN
3. **Orin 端**: 
   - 接收 GLOBAL_TRAJ 成功 (12346 waypoints, 2468.78m)
   - 接收 POSE_CMD 成功 (injected mode, 位置 x=-593.378, y=115.206)
   - 轨迹验证通过: `traj_valid=1`
   - 控制循环启动: `[RX_DIAG] loop=1` 打印一次

### ❌ 问题：控制循环停滞
**症状**:
- `[RX_DIAG]` 只打印一次 (loop=1)
- `[DIAG]` 和 `[STATE]` 从未打印
- 日志被 LOCAL_PLAN 消息淹没 (~150行/秒)
- 进程 CPU 使用率 0.6%，内存稳定

**根本原因**:
Docker 发送 LOCAL_PLAN 速率极高，Orin 的 drain 循环 (`kMaxDatagramsPerCycle=4096`) 持续处理新数据包，永远无法退出循环到达控制代码段和周期性诊断输出。

**代码位置**: `hil_orin/src/hil_main.cpp` 第 320-354 行
```cpp
for (int rx_count = 0; rx_count < kMaxDatagramsPerCycle; ++rx_count) {
    if (!transport.recv(...)) {
        break;  // 永远不会触发，因为 Docker 持续发送
    }
    // ... 处理 LOCAL_PLAN 并打印日志
}
// 控制代码永远不执行
if (traj_store.isValid()) { ... }
```

## 已应用的修复

### 1. 修复 seq_counter 不递增问题 ✅
**问题**: `seq_counter` 只在 `PlanResult::OK` 时递增，导致 `[DIAG]` 和 `[STATE]` 永不打印  
**修复**: 使用独立的 `diag_cycle` 计数器，每次循环都递增  
**状态**: 已编译部署到 Orin

### 2. 改进 RX_DIAG 诊断输出 ✅
**问题**: 无法区分控制循环是否运行  
**修复**: 添加 `loop_cycle` 计数器，独立于数据包接收  
**状态**: 已编译部署到 Orin，确认 `[RX_DIAG] loop=1` 打印

### 3. Inj00ected mode 运动学修复 ✅
**问题**: injected mode 下积分导致位置漂移  
**修复**: injected mode 不调用 `stepKinematics()`，直接采用 Docker 注入的状态  
**状态**: 已应用

## 待修复：Drain 循环饥饿问题

### 方案 A: 减少每周期最大数据包数
```cpp
const int kMaxDatagramsPerCycle = 512;  // 从 4096 降低
```
**优点**: 简单直接  
**缺点**: 可能丢失部分 GLOBAL_TRAJ 分块

### 方案 B: 添加时间限制
```cpp
auto drain_start = std::chrono::steady_clock::now();
const auto drain_timeout = std::chrono::milliseconds(5);  // 最多 5ms

for (int rx_count = 0; rx_count < kMaxDatagramsPerCycle; ++rx_count) {
    if (std::chrono::steady_clock::now() - drain_start > drain_timeout) {
        break;  // 超时退出
    }
    // ...
}
```
**优点**: 保证控制循环及时运行  
**缺点**: 需要额外时间检查开销

### 方案 C: 降低 LOCAL_PLAN 日志级别
```cpp
} else if (msg_type == MsgType::LOCAL_PLAN) {
    // 静默处理，不打印日志
    // std::cout << "[LOCAL_PLAN] Received..." << std::endl;
}
```
**优点**: 减少 I/O 开销  
**缺点**: 不解决根本问题，只是隐藏症状

## 推荐方案

**方案 B (时间限制)** - 最稳健：
1. 保证控制循环每 25ms 至少运行一次 (5ms drain + 20ms sleep)
2. 即使 Docker 发送速率极高，控制算法仍能正常运行
3. 保持对 GLOBAL_TRAJ 分块的处理能力

## 验证步骤

1. 应用方案 B 修复
2. 重新编译 Orin 程序
3. 启动 Docker 和 Orin
4. 观察日志：
   - `[RX_DIAG]` 应该每秒打印一次
   - `[DIAG]` 应该每 2 秒打印一次 (100 cycles @ 50Hz)
   - `[STATE]` 应该每秒打印一次 (50 cycles @ 50Hz)
5. 启动 MCAP recorder 验证数据流

## 相关文件
- 源码: `/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_orin/src/hil_main.cpp`
- Orin 部署: `/home/jetson/silpilhil/hil_orin/src/hil_main.cpp`
- 二进制: `/home/jetson/hil_main_v3`
- 日志: `/tmp/hil_orin_final.log`

## 网络拓扑
```
Docker (autoware_sim, --network host)
  hil_gateway → 192.168.100.2:5500 (Orin)
  mirror → 127.0.0.1:5503 (MCAP recorder)

Orin (bare C++, hil_main_v3)
  listen: 0.0.0.0:5500
  mirror: 192.168.100.1:5503 (MCAP recorder)

NUC MCAP Recorder: 0.0.0.0:5503
```
