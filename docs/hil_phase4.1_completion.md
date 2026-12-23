# HiL Phase 4.1 完成总结：基础框架搭建

**完成日期**：2026-12-23  
**预计工时**：1 天  
**实际工时**：0.5 天

---

## 1. 完成内容

### 1.1 新增模块

#### `CompareMode` (src/core/compare_mode.hpp/.cpp)
- **功能**：管理参考轨迹、缓存接收的车辆状态、计算一致性指标、导出报告
- **核心接口**：
  - `setReferenceFromLane()`：从地图文档加载参考轨迹
  - `pushState()`：线程安全地接收下位机状态
  - `computeMetrics()`：计算横向/航向偏差 RMS、最大值
  - `exportCsv()` / `exportJson()`：生成对比报告
- **数据结构**：
  - `HilVehicleState`：下位机车辆状态（x, y, theta, v, delta, gear, beta）
  - `ConsistencyMetrics`：一致性指标（point_count, lateral_rms, lateral_max, heading_rms, pass）

#### `HilClient` (src/io/hil_client.hpp/.cpp)
- **功能**：UDP 接收线程，解码 `VEHICLE_STATE` 消息
- **设计亮点**：
  - 复用 `hil_transport::UdpTransport`，避免协议重复实现
  - 后台线程运行，通过回调推送状态
  - 原子计数器统计接收包数、序列号
- **核心接口**：
  - `start(port, callback)`：启动接收
  - `stop()`：停止并 join 线程
  - `receivedCount()` / `lastSeq()`：统计信息

### 1.2 构建系统集成

- **CMakeLists.txt 修改**：
  - 新增源文件：`compare_mode.cpp`, `hil_client.cpp`
  - 自动检测 `hil_transport` 路径（相对路径 `../../../local-rtk/hil_transport`）
  - 条件编译定义 `GME_ENABLE_COMPARE_MODE=1`
  - 直接编译 `udp_transport.cpp` 源码（避免依赖预编译 `.a`）

### 1.3 测试验证

- **单元测试**：`tests/compare_mode_test.cpp`
  - 测试 1：初始状态为空
  - 测试 2：从 Lane 加载参考轨迹
  - 测试 3：推送状态并缓存
  - 测试 4：计算一致性指标（lateral_rms ≈ 0.054 m）
  - 测试 5：缓冲区上限 1000 点
  - 测试 6：清空操作
- **编译验证**：
  - x86_64 (g++ 13.3) 通过
  - CMake 配置成功，无警告
  - 全量构建成功（`gps_map_editor`, `gme_core_tests`）

---

## 2. 技术决策

### 2.1 为何复用 `hil_transport`？

**背景**：最初考虑在 `gps_map_editor` 中独立实现 UDP 接收，但这样做会导致：
- 协议定义（`HilHeader`, `HilVehicleState`）重复维护
- 字节序、对齐问题需要在两处验证
- 未来协议升级需要双端同步修改

**决策**：直接引用 `hil_transport` 的头文件并编译其源码，好处：
- **单一真实来源**：协议只在 `hil_transport/protocol.hpp` 定义一次
- **避免漂移**：下位机、上位机、地图编辑器共用同一套结构体
- **简化维护**：新增消息类型只需改 `protocol.hpp`，三端自动同步

**代价**：
- `gps_map_editor` 的 CMake 需要知道 `hil_transport` 路径（已用相对路径解决）
- 编译时间略增（+1 个源文件），但可忽略

### 2.2 为何用回调而非轮询？

**背景**：`HilClient` 运行在后台线程，主线程（渲染循环）需要读取最新状态。

**选项**：
1. **轮询**：主线程定期调用 `getRecentStates()`
2. **回调**：接收线程解析后立即调用回调函数

**决策**：使用回调 + `CompareMode` 内部缓冲区：
- 回调只负责 `pushState()`（加锁、入队）
- 主线程渲染时调用 `getRecentStates()` 或 `computeMetrics()`
- **优点**：接收线程不阻塞，主线程渲染流畅

### 2.3 一致性指标算法的简化

**当前实现**：
- 对每个接收到的状态，暴力查找最近的参考轨迹点
- 计算欧氏距离作为"横向偏差"近似值

**局限**：
- 未考虑轨迹切线方向（真正的横向偏差应投影到法向）
- 暴力查找 O(N×M)，N=状态数，M=参考点数

**后续优化方向**（Phase 4.4）：
- 使用 `hil_core::ConsistencyChecker`（已实现，更精确）
- 或实现弧长对齐算法（按时间戳或弧长参数匹配）

---

## 3. 文件清单

### 新增文件
```
src/core/compare_mode.hpp      # CompareMode 类定义
src/core/compare_mode.cpp      # 实现（179 行）
src/io/hil_client.hpp          # HilClient 类定义
src/io/hil_client.cpp          # 实现（95 行）
tests/compare_mode_test.cpp    # 单元测试
```

### 修改文件
```
CMakeLists.txt                 # 新增源文件、hil_transport 集成
```

---

## 4. 测试用例与结果

### 4.1 编译测试

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor
export LD_LIBRARY_PATH="$PWD/.deps/root/usr/lib/x86_64-linux-gnu"
.deps/root/usr/bin/cmake -S . -B build-debug -DCMAKE_BUILD_TYPE=Debug
.deps/root/usr/bin/cmake --build build-debug -j4
```

**结果**：✅ 成功，无警告

### 4.2 单元测试

```bash
g++ -std=c++17 -Isrc -I../../../local-rtk/hil_transport/include \
    -DGME_ENABLE_COMPARE_MODE=1 \
    tests/compare_mode_test.cpp src/core/compare_mode.cpp \
    -o tests/compare_mode_test
./tests/compare_mode_test
```

**输出**：
```
=== Test CompareMode ===
Test 1 passed: initially empty
Test 2 passed: reference set
Test 3 passed: states pushed
Test 4 passed: metrics computed (lateral_rms=0.0538516 m)
Test 5 passed: buffer capped at 1000
Test 6 passed: clear works
=== All CompareMode tests passed ===
```

**结果**：✅ 全部通过

---

## 5. 下一步（Phase 4.2）

### 5.1 任务清单

- [ ] **端到端测试**：启动 `hil_orin`（或模拟器），发送 `VEHICLE_STATE`
- [ ] **HilClient 集成测试**：在 `gps_map_editor` 中实际接收 UDP 数据
- [ ] **调试工具**：编写简单的 UDP 发送脚本（Python），模拟下位机
- [ ] **日志输出**：在 `gps_map_editor` 中打印接收到的状态数量、丢包率

### 5.2 验收标准

- `hil_client` 成功绑定 UDP 端口 5501
- 接收 100 个 `VEHICLE_STATE` 包，`CompareMode` 缓存更新
- 日志显示接收计数、序列号连续性

---

## 6. 经验教训

### 6.1 做得好的地方

1. **复用而非复制**：直接引用 `hil_transport`，避免协议漂移
2. **条件编译**：`GME_ENABLE_COMPARE_MODE` 宏允许在没有 `hil_transport` 时优雅降级
3. **线程安全**：`CompareMode` 使用 `std::mutex` 保护共享数据
4. **测试先行**：先写单元测试验证核心逻辑，再集成到主程序

### 6.2 需要改进的地方

1. **一致性算法精度**：当前暴力查找 + 欧氏距离太粗糙，Phase 4.4 需改进
2. **错误处理**：`HilClient` 的 `last_error_` 未被充分利用，应传递到 UI
3. **性能监控**：应记录接收频率、处理延迟，便于排查性能问题

---

## 7. 参考资料

- `docs/hil_phase4_plan.md`：Phase 4 详细计划
- `hil_transport/include/hil_transport/protocol.hpp`：协议定义
- `hil_core/include/hil_core/consistency.hpp`：更精确的一致性算法（待集成）

---

**交付状态**：✅ Phase 4.1 完成，基础框架已搭建并通过单元测试  
**下一步**：Phase 4.2（UDP 端到端测试）
