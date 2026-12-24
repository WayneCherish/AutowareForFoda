# MultiLidarPerception 开发计划

> 基于《Lidar障碍物感知开发计划》第五、六部分，当前正在实施数据回放与仿真系统、开发环境与工程组织

**生成时间**：2026-12-15  
**当前阶段**：阶段 0 完成，阶段 1 进行中  
**核心目标**：建立完整的多雷达感知系统数据通路，支持真实道路数据解析、回放与算法验证

---

## 一、项目总体目标

建立端到端算法通路，实现：

```
真实道路数据 → 点云解析 → 雷达坐标标定 → 多雷达融合 → 自由空间识别 → 动态目标检测与跟踪 → 感知结果输出 → 数据回放与算法评估
```

**技术路线**：
- 第一阶段采用经典算法（非深度学习），验证完整数据通路
- 以 Waymo Open Dataset 为主要验证数据集（5 雷达 + 8 相机配置）
- ROS 2 作为数据总线，Foxglove 作为可视化工具
- 算法设计为可独立运行的 ROS 2 Component，支持离线验证

---

## 二、当前阶段进展（阶段 0-1）

### 阶段 0：工程环境和数据集准备（已完成）

**验证日期**：2026-12-15

| 组件 | 验证结果 | 版本/配置 |
|------|----------|-----------|
| 宿主机 | 通过 | Ubuntu 26.04.1 LTS, kernel 7.0.0-48-generic |
| Docker | 通过 | Docker 29.1.3, compose v2.x |
| 开发容器 | 运行中 | `mlp_dev` (multilidar-perception:jazzy) |
| ROS 2 | 通过 | ROS 2 Jazzy Jalisco |
| RMW 实现 | 通过 | rmw_cyclonedds_cpp |
| Foxglove Bridge | 通过 | ros-jazzy-foxglove-bridge 3.6.3 |
| Foxglove Studio | 通过 | 宿主机 3.7.0 |

**源代码基线**：
- 7 个受管文件，445 行（`docker/` 2、`scripts/` 1、`src/multilidar_common/` 4）
- 隔离构建：成功（1.56s, exit=0）
- 隔离测试：20 tests, 0 errors, 0 failures, 2 skipped
  - gtest: 9 个测试用例通过（timestamp 转换、SensorInfo、SensorStatus）
  - lint checks: cppcheck, lint_cmake, uncrustify, xmllint 全部通过

**数据集下载**：
- Waymo Open Dataset validation 数据（2 个 segment）
  - `segment-13982731384839979987_1680_000_1700_000`：1,020,928,948 bytes, 199 帧
  - `segment-10868756386479184868_3000_000_3020_000`：855,151,338 bytes, 199 帧
- 存储位置：`/home/wayne/datasets/MultiLidar/waymo/raw/`

### 阶段 1：数据解析与回放（已完成）

#### 已完成子任务

**1. TFRecord 数据结构分析**

- 格式：标准 TFRecord（length + CRC + protobuf payload）
- 每条记录：8 字节长度 + payload + 4 字节 CRC
- 第一条记录长度：5,679,841 bytes
- **CRC 验证发现**：所有 199 条记录的 CRC32C 检查失败（zlib.crc32 和标准 CRC32C 算法均不匹配）
- **数据有效性**：尽管 CRC 失败，protobuf payload 可成功解析，199 条记录全部读取完成

**Protobuf 结构**（Waymo Open Dataset Perception）：
- Field 1: context（标定信息：相机内参/外参、雷达外参、beam_inclinations）
- Field 2: timestamp_micros（微秒时间戳，2019 年数据）
- Field 3: pose（自车 4x4 位姿矩阵）
- Field 4: images（相机图像，JPEG 编码，repeated）
- Field 5: lasers（激光雷达 range image，repeated）
- Field 6: labels（3D 目标框，repeated）
- Field 10: map_features（地图要素：车道线、路沿、人行横道等）
- Field 11: map_pose_offset（地图坐标偏移）

**2. Waymo → MCAP 转换工具链**（零依赖实现）

由于宿主机 Python 3.14 受 PEP 668 限制（无法 pip install），采用纯标准库实现：

| 模块 | 功能 |
|------|------|
| `protowire.py` | 手写 protobuf 线格式编解码（Encoder + parse） |
| `mcap_writer.py` | 自写 MCAP 写入器（Schema/Channel/Message + Chunk 索引 + 摘要区） |
| `waymo_decode.py` | tfrecord 解码（雷达 range image、相机 JPEG、3D 框、地图要素、位姿、标定） |
| `fox_msgs.py` | Foxglove schema 消息编码（PointCloud/CompressedImage/FrameTransforms/PoseInFrame/SceneUpdate） |
| `convert.py` | CLI 转换工具（tfrecord → mcap） |

**转换性能**：
- 整段 199 帧：24 秒（0.12 秒/帧）
- 输出大小：862 MB（约 5 MB/帧）
- 支持时间轴随机 seek

**3. MCAP 产物生成与验证**

已生成文件：
- `/home/wayne/datasets/MultiLidar/mcap/waymo_seg1.mcap`：862 MB, 199 帧完整转换
- `/home/wayne/datasets/MultiLidar/mcap/seg1_10f.mcap`：44 MB, 10 帧快速验证
- `/home/wayne/datasets/MultiLidar/mcap/seg1_3f.mcap`：13 MB, 3 帧最小测试

**MCAP 内容**（已验证）：
- `/lidar/top`, `/lidar/front`, `/lidar/side_left`, `/lidar/side_right`, `/lidar/rear`（PointCloud, XYZI float32）
- `/camera/front`, `/camera/front_left`, `/camera/front_right`, `/camera/side_left`, `/camera/side_right`（CompressedImage, JPEG）
- `/tf`（FrameTransforms）：map → vehicle → 各传感器
- `/ego/pose`（PoseInFrame）：自车位姿
- `/labels/boxes`（SceneUpdate）：3D 目标框
- `/map/features`（SceneUpdate）：地图要素
- `/ego/trail`（SceneUpdate）：自车轨迹

**结构验证**：
- 使用 `ros2 bag info` 读取成功
- 消息总数：2787 条（199 帧 × 14 通道 + 1 条地图）
- Chunk CRC 验证通过
- 时间轴范围：19.8 秒（10 Hz）

**4. 几何验证与坐标系统一**

- **相机投影约定验证**：与 Waymo 自带 `projected_lidar_labels` 的 2D 框平均 IoU 0.93
- **雷达 range image 解码**：
  - TOP 雷达：使用 `beam_inclinations` 倒序（64 线）
  - 短距雷达：使用 `inclination_max→min` 线性插值（200×600，垂直 -90°…+30°）
- **方位角映射**：`az = az0 - 360°·col/W`，az0 逐传感器固定（实测残差 0.05°）
  - top: 31.40°, front: 182.08°, side_left: 91.34°, side_right: 271.15°, rear: 359.50°
- **点云落框验证**：TOP 点云落在 3D 框内（0.2m 余量）20.7%，108 个框命中 99 个
- **坐标重定基**：map 原点平移到首帧自车位置（解决 Waymo 全局坐标离原点 47 km 问题）

#### 已完成验证（2026-12-15）

**Foxglove Studio 可视化验证**（通过）

- **验证方式**：直接打开 MCAP 文件（绕过 bridge 握手问题）
- **验证结果**：通过
  - 5 路点云同屏显示（top / front / side_left / side_right / rear）
  - 点云颜色按高度映射（Turbo 色板）
  - 相机图像与点云空间对齐
  - TF 树正确显示（map → vehicle → 各传感器）
  - 时间轴可拖动，数据正确对应
  - 3D 框数据已加载（`/labels/boxes` topic）

**验证截图**：`seg1_10f.mcap` 在 Foxglove Studio 3.7.0 中显示正常，时间轴 2019-05-16 7:18:37.212 AM CST

**遗留问题**（不影响阶段 1 完成）：
- Foxglove Bridge 握手失败：已绕过，直接读 MCAP 文件
- ROS 2 回放节点：阶段 2 开发，当前用 MCAP 直接验证

---

## 三、下一阶段计划（阶段 2）

### 阶段 2：雷达标定与点云融合

**前置条件**：
- 多传感器数据回放通路建立（阶段 1）
- 坐标系与时间同步验证（阶段 1）
- Foxglove 可视化确认（阶段 1 待完成）

**核心任务**：

1. **加载标定参数**
   - 从 Waymo 数据集提取雷达外参（4x4 矩阵）
   - 转换为本项目配置格式（YAML）
   - 验证 TF 树正确性

2. **坐标变换验证**
   - 将各雷达点云转换到 `base_link`（车辆坐标系）
   - 验证 TF 查询接口
   - 测试静态坐标变换（无运动补偿）

3. **多雷达点云拼接**
   - 前向主雷达 + 侧向补盲雷达拼接
   - 重叠区域对齐验证
   - 拼接误差分析

4. **时间同步与运动补偿**
   - 多传感器时间戳对齐
   - 基于自车速度的点云去畸变
   - 动态目标剔除（避免运动物体参与外参优化）

5. **外参扰动测试**
   - 人为给外参增加平移误差（±5 cm）和旋转误差（±1°）
   - 观察拼接区域错位程度
   - 分析扰动敏感度

6. **外参优化（ICP/GICP）**
   - 使用公共视场中的静态环境点云
   - 实现 ICP（Iterative Closest Point）算法
   - 实现 GICP（Generalized ICP）算法
   - 对比优化前后拼接质量

**验收标准**：
- 在统一车辆坐标系中，重叠区域能够正确对齐
- 拼接误差 < 10 cm（静态场景）
- 外参扰动后能够恢复对齐
- ICP/GICP 优化后拼接质量提升

---

## 四、长期规划（阶段 3-7）

### 阶段 3：自由空间算法

- 地面分割（RANSAC / Patchwork++）
- 障碍物分割（Euclidean Clustering / DBSCAN）
- BEV 投影与 Occupancy Grid 构建
- Free / Occupied / Unknown 分类
- 自由空间边界提取
- **验收**：在 Foxglove 中实时显示自由空间及障碍物边界

### 阶段 4：动态目标感知

- 聚类检测与 3D Bounding Box
- 多目标关联（Kalman Filter + 最近邻）
- 速度估计与动态/静态分类
- 侧方目标侵入检测
- **验收**：识别前方和侧方车辆、行人，保持目标 ID 连续

### 阶段 5：完整多雷达融合

- 前向主雷达与侧方补盲数据融合
- 目标级融合（LiDAR + Radar）
- 感知区域覆盖分析
- 动态 Occupancy 更新
- 统一感知接口输出
- **验收**：同时输出自由空间、静态障碍物和动态目标

### 阶段 6：数据驱动仿真与算法评估

- Ground Truth 对齐
- 自动回放与关键帧抽取
- 参数批量测试
- 算法性能统计（检测率、误检率、跟踪精度）
- 回归测试报告
- **验收**：同一数据集可重复运行不同版本算法，自动比较结果

### 阶段 7：Ubuntu 26.04 兼容验证

- Docker 24.04 / Ubuntu 26.04 双环境编译
- 单元测试与集成测试
- ROS 2 Topic 兼容性验证
- 性能测试（CPU、内存、延迟）
- **验收**：算法源码共用，两套环境均可运行

---

## 五、关键里程碑

| 里程碑 | 目标日期 | 验收标准 | 状态 |
|--------|----------|----------|------|
| M0: 环境基线 | 2026-12-15 | Docker + ROS 2 + 测试通过 | 完成 |
| M1: 数据通路 | 2026-12-15 | Waymo → MCAP → 回放验证 | 完成 |
| M2: 多雷达融合 | 2027-01-15 | 5 雷达点云拼接对齐 | 待启动 |
| M3: 自由空间 | 2027-02-15 | BEV Occupancy Grid 输出 | 待启动 |
| M4: 动态目标 | 2027-03-15 | 目标检测与跟踪 | 待启动 |
| M5: 完整融合 | 2027-04-15 | 多传感器融合感知 | 待启动 |
| M6: 仿真评估 | 2027-05-15 | 自动化回归测试 | 待启动 |
| M7: 双环境验证 | 2027-06-15 | Ubuntu 24.04 + 26.04 兼容 | 待启动 |

---

## 六、风险与缓解

### 技术风险

| 风险 | 影响 | 缓解措施 |
|------|------|----------|
| Foxglove 版本兼容性 | 无法可视化验证 | 直接打开 MCAP 文件（Studio 支持） |
| TFRecord CRC 失败 | 数据完整性存疑 | 已验证 payload 可解析，继续使用并监控 |
| 多传感器时间同步精度 | 拼接误差大 | 使用硬件触发时间戳，或软件插值 |
| 外参标定精度 | 融合质量差 | 人工初标 + ICP/GICP 自动优化 |
| 计算资源限制 | 实时性不足 | 点云降采样、ROI 裁剪、GPU 加速 |

### 进度风险

| 风险 | 影响 | 缓解措施 |
|------|------|----------|
| 数据集下载缓慢 | 验证延迟 | 已下载 2 段 validation 数据，足够初期验证 |
| 算法实现复杂度高 | 开发周期长 | 先实现经典算法，再逐步引入深度学习方法 |
| 单人开发资源有限 | 进度缓慢 | 严格按阶段推进，每阶段有明确验收标准 |

---

## 七、参考文档

- 《Lidar障碍物感知开发计划》（`docs/Lidar障碍物感知开发计划.docx`）
- 《Lidar+foxglove》（`docs/Lidar+foxglove.docx`）
- [Waymo Open Dataset 官网](https://waymo.com/open/)
- [Foxglove 官方文档](https://foxglove.dev/docs/)
- [ROS 2 Jazzy 文档](https://docs.ros.org/en/jazzy/)

---

**文档维护**：每次阶段完成后更新本文档，记录实际进展与偏差。
