# HiL Phase 4 开发计划：一致性对比可视化

**版本**：1.0  
**日期**：2026-12-23  
**前置条件**：Phase 0-3.2 已完成，UDP 通信链路验证通过

---

## 1. 目标

在地图编辑工具（`gps_map_editor`）中新增"一致性对比"模式，实现：
- **实时数据接收**：通过 UDP 接收上位机轨迹和下位机车辆状态
- **轨迹叠加显示**：在地图界面上同时绘制参考轨迹和实际轨迹
- **偏差可视化**：显示横向偏差、航向偏差，支持阈值告警
- **报告生成**：导出 CSV/JSON 格式的一致性报告

---

## 2. 技术方案

### 2.1 架构设计

```
┌─────────────────────────────────────────┐
│         gps_map_editor (上位机)          │
├─────────────────────────────────────────┤
│  ┌──────────────────────────────────┐   │
│  │  CompareMode (新增)              │   │
│  │  - 订阅 UDP VEHICLE_STATE        │   │
│  │  - 加载参考轨迹 (GLOBAL_TRAJ)    │   │
│  │  - 计算一致性指标                │   │
│  │  - 绘制对比叠加层                │   │
│  └──────────────────────────────────┘   │
│                                         │
│  ┌──────────────────────────────────┐   │
│  │  HilClient (新增，复用 hil_transport) │
│  │  - UDP 接收线程                   │   │
│  │  - 消息解析 (codec)              │   │
│  │  - 数据缓存 (环形缓冲区)         │   │
│  └──────────────────────────────────┘   │
└─────────────────────────────────────────┘
```

### 2.2 核心模块

#### 2.2.1 `CompareMode` (新增)
- **文件位置**：`src/core/compare_mode.hpp/.cpp`
- **职责**：
  - 管理参考轨迹（从文件加载或 UDP 接收）
  - 缓存下位机状态（环形缓冲区，最近 1000 个点）
  - 调用 `hil_core::ConsistencyChecker` 计算指标
  - 生成报告（CSV/JSON）

#### 2.2.2 `HilClient` (新增)
- **文件位置**：`src/io/hil_client.hpp/.cpp`
- **职责**：
  - 封装 `hil_transport::UdpTransport`
  - 后台接收线程，解析 `VEHICLE_STATE`/`CONTROL_CMD`
  - 线程安全的数据推送（回调或队列）

#### 2.2.3 渲染扩展
- **文件位置**：`src/render/renderer.cpp`（扩展现有）
- **新增绘制**：
  - 参考轨迹（绿色实线）
  - 实际轨迹（蓝色虚线）
  - 预瞄点/转弯半径圆（橙色）
  - 偏差带（红色半透明）
  - 实时偏差数值标签

### 2.3 数据流

```
1. 启动模式：
   gps_map_editor --compare map.yaml [--udp-port 5501]

2. 数据接收：
   UDP 5501 ← VEHICLE_STATE (下位机 172.16.21.112:5500)
            ← CONTROL_CMD

3. 实时处理：
   - 每帧更新缓存
   - 计算最新偏差（横向、航向）
   - 更新渲染状态

4. 报告生成：
   :report csv=output.csv  或  :report json=output.json
```

---

## 3. 开发步骤

### Phase 4.1：基础框架搭建（1 天）

- [ ] 创建 `CompareMode` 类骨架
- [ ] 创建 `HilClient` 类（UDP 接收）
- [ ] 扩展 `gps_map_editor` 命令行参数（`--compare`）
- [ ] 集成 `hil_transport` 和 `hil_core` 依赖
- [ ] 编译验证

**测试用例**：
- T4.1.1：启动 `gps_map_editor --compare demo.yaml --udp-port 5501`，无崩溃
- T4.1.2：日志显示 "HilClient listening on port 5501"

### Phase 4.2：数据接收与缓存（1 天）

- [ ] 实现 `HilClient::start()` / `stop()`
- [ ] 实现 `VEHICLE_STATE` 解析（复用 `hil_transport::codec`）
- [ ] 实现环形缓冲区（`std::deque<VehicleState>`，最大 1000 点）
- [ ] 线程安全：使用 `std::mutex` 保护缓存访问
- [ ] 单元测试：模拟 UDP 数据包，验证缓存更新

**测试用例**：
- T4.2.1：发送 100 个 `VEHICLE_STATE` 包，缓存计数 = 100
- T4.2.2：发送 1500 个包，缓存保留最近 1000 个
- T4.2.3：停止后缓存不再更新

### Phase 4.3：轨迹叠加渲染（1.5 天）

- [ ] 扩展 `RenderState`，新增对比模式字段：
  ```cpp
  bool showCompareMode = false;
  std::vector<Vec2> referenceTrajectory;  // 参考轨迹（Web Mercator）
  std::vector<Vec2> actualTrajectory;     // 实际轨迹（Web Mercator）
  std::vector<Vec2> lookaheadPoints;      // 预瞄点
  ```
- [ ] 扩展 `Renderer::drawDocument()`，新增对比叠加层：
  - `drawReferenceTrajectory()`：绿色实线，宽度 3px
  - `drawActualTrajectory()`：蓝色虚线，宽度 2px
  - `drawLookaheadCircle()`：橙色圆，半径 = 预瞄距离
  - `drawDeviationBand()`：红色半透明带，宽度 = 2 × 横向偏差
- [ ] 在 `Application::run()` 主循环中更新渲染状态
- [ ] 键盘快捷键：`C` 切换对比模式显示

**测试用例**：
- T4.3.1：加载参考轨迹，按 `C` 显示绿色实线
- T4.3.2：接收 UDP 数据，蓝色虚线实时更新
- T4.3.3：预瞄点显示在轨迹前方

### Phase 4.4：一致性指标计算（0.5 天）

- [ ] 集成 `hil_core::ConsistencyChecker`
- [ ] 在主循环中定期（每 10 帧）计算指标：
  - 横向偏差 RMS / max
  - 航向偏差 RMS / max
  - 速度跟踪误差
- [ ] 在状态栏显示实时指标：
  ```
  [COMPARE] lateral: 0.045 m RMS, 0.12 m max | heading: 2.1 deg RMS | PASS
  ```
- [ ] 阈值告警：当横向偏差 > 0.1 m 时，状态栏变红

**测试用例**：
- T4.4.1：输入已知偏差轨迹，RMS 计算正确
- T4.4.2：超过阈值时显示 "FAIL"

### Phase 4.5：报告生成（0.5 天）

- [ ] 实现 `CompareMode::exportCsv(path)`：
  ```csv
  timestamp_us,x,y,theta,v,delta,lateral_dev,heading_dev
  1234567890,10.5,20.3,1.57,2.0,0.1,0.045,0.037
  ```
- [ ] 实现 `CompareMode::exportJson(path)`：
  ```json
  {
    "summary": {
      "lateral_rms": 0.045,
      "lateral_max": 0.12,
      "heading_rms_deg": 2.1,
      "pass": true
    },
    "points": [...]
  }
  ```
- [ ] 新增命令：`:report csv=<path>` / `:report json=<path>`
- [ ] 错误处理：文件写入失败时显示错误信息

**测试用例**：
- T4.5.1：生成 CSV，包含表头和 100 行数据
- T4.5.2：生成 JSON，`summary.pass` 字段正确
- T4.5.3：写入只读目录，显示错误消息

### Phase 4.6：集成测试与优化（1 天）

- [ ] 端到端测试：
  1. 启动 `hil_gateway`（上位机）
  2. 启动 `hil_orin`（下位机，或模拟）
  3. 启动 `gps_map_editor --compare`
  4. 验证轨迹实时更新、指标正确、报告生成
- [ ] 性能优化：
  - 渲染：使用 OpenGL VBO 缓存轨迹点
  - 计算：降低指标计算频率（每 30 帧）
  - 内存：限制缓存大小（1000 点 × 64 字节 = 64 KB）
- [ ] 文档更新：
  - `docs/hil_debug_manual.md` 新增 Phase 4 章节
  - `docs/compare_mode_shortcuts.md`（快捷键速查）

**测试用例**：
- T4.6.1：30 分钟连续运行，无内存泄漏、无崩溃
- T4.6.2：CPU 占用 < 30%（`top` 监控）
- T4.6.3：生成的报告可在 Excel 中打开

---

## 4. 交付确认点

### 4.1 功能验收

- [ ] 地图编辑器可加载参考轨迹并显示
- [ ] UDP 接收下位机状态，实时绘制实际轨迹
- [ ] 状态栏显示偏差指标，阈值告警生效
- [ ] 可导出 CSV/JSON 报告

### 4.2 性能验收

- [ ] 帧率 ≥ 30 FPS（`glfwGetTime()` 测量）
- [ ] 内存占用 < 200 MB（含轨迹缓存）
- [ ] UDP 丢包率 < 1%（通过 `PacketStats` 统计）

### 4.3 文档验收

- [ ] 调试手册包含 Phase 4 章节
- [ ] 快捷键速查表已更新
- [ ] 代码注释完整

---

## 5. 风险与应对

| 风险 | 影响 | 应对策略 |
|------|------|----------|
| UDP 丢包导致轨迹不连续 | 可视化卡顿 | 插值补点（线性插值） |
| 轨迹点过多导致渲染慢 | 帧率下降 | 降采样（每 5 点取 1 点） |
| 时钟不同步导致时间戳错乱 | 指标计算失真 | 仅比较相对位置，忽略绝对时间 |
| OpenGL 上下文丢失 | 渲染崩溃 | 重新初始化图形资源 |

---

## 6. 后续扩展（Phase 4+）

- **闭环仿真模式**：上位机根据下位机 `CONTROL_CMD` 回传仿真车辆模型
- **多轨迹对比**：同时显示 3 条轨迹（参考 / 下位机 / 实车回灌）
- **回放功能**：录制 UDP 数据流，离线回放分析
- **自动化测试**：编写 GTest 用例覆盖 `CompareMode` 核心逻辑

---

## 7. 参考文档

- `docs/hil_cross_platform_plan.md` §5（一致性对比与可视化）
- `docs/hil_debug_manual.md`（Phase 0-3.2 调试记录）
- `hil_core/include/hil_core/consistency.hpp`（指标计算接口）
- `hil_transport/include/hil_transport/protocol.hpp`（消息结构定义）

---

**预计工时**：5.5 天  
**开发顺序**：Phase 4.1 → 4.2 → 4.3 → 4.4 → 4.5 → 4.6（严格按序）  
**交付形式**：逐步提交，每个 Phase 完成后交用户验证

---

**下一步**：确认本计划后，开始 Phase 4.1（基础框架搭建）。
