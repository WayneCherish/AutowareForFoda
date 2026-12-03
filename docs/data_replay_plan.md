# 数据采集与回放模块 开发计划

> 分支：`feature/data-replay`（仓库：`ws/autoware/src/local`）
> 基线：`master` / `feature/keyboard-speed`，两分支互不影响
> 目标：不依赖 rosbag / rosbag2，自研一套采集与回放模块，能读取现有 `data-sample` 格式并与 Autoware 联调。

---

## 0. 分支与仓库策略

```
ws/autoware/src/local/           ← 独立 git 仓库（不污染 autoware 官方仓库）
├── master                       基线：keyboard_speed_control + keyboard_speed_controller
├── feature/keyboard-speed       键盘控速分支（现有工作，冻结）
└── feature/data-replay          ← 本计划，新增 data_replay 包，不改键盘包
```

| 规则 | 说明 |
|---|---|
| 新包只加不改 | `data_replay/` 独立目录，键盘包零改动 |
| 跨分支不合并 | 两条线各自演进，需要时再 cherry-pick |
| autoware 官方仓库 | detached HEAD，**不在其上开分支**，避免破坏源码状态 |

---

## 1. 范围与目标

### 1.1 做什么

| 能力 | 说明 |
|---|---|
| 采集 | 订阅指定 ROS 话题，按时间戳落盘为「CSV 索引 + 原格式二进制」 |
| 回放 | 读数据集，按采集时间轴发布消息，并推进 `/clock` |
| 控制 | 暂停 / 倍速 / 跳转 / 单步 |
| 校验 | 数据集完整性检查（帧数、时间连续性、文件缺失） |
| 联调 | 与现有 Autoware 栈配合（`use_sim_time:=true`） |

### 1.2 不做什么

- 不实现 rosbag2 的完整生态（压缩、分片、插件）
- 不追求通用序列化（不自定义 protobuf/flatbuffers）
- 不做多机分布式回放
- 不改动 Autoware 上游代码

### 1.3 设计原则

1. **索引与数据分离**：CSV 存时间/路径/元数据，大文件（PCD/MP4）保持原格式
2. **单一时间源**：一律使用消息 `header.stamp`（采集时刻），`recv_ts` 仅用于延迟分析
3. **流式读取**：大文件不预加载，按索引定位
4. **可人工检查**：CSV 能直接打开看，不需要专用工具

---

## 2. 阶段 0（前置）：补齐 PCD 数据

**当前缺口**：~~`pointcloud_timestamps.csv` 指向 `pointclouds/back/*.pcd`（1503 帧，每帧约 1.2MB）~~（原判断将五路混合索引误作 back 单通道）。实测 CSV 共 1502 行，back/front/left/mid/right 分别 302/298/301/298/303 行；数据包未包含原始 PCD，只有 `pcd_img/` 的 21 张渲染图。

| 任务 | 内容 |
|---|---|
| 0.1 | 从车端导出 `pointclouds/back/*.pcd`（或对应 lidar 通道） |
| 0.2 | ~~校验：帧数 = CSV 行数（1503）、`file_size_bytes` 匹配、`frame_seq` 连续~~（1503 不适用）；按五个话题分别校验文件数、`file_size_bytes` 和 `frame_seq` |
| 0.3 | 抽查 5 帧用 `pcl_viewer` 或 RViz 确认可读、坐标系 `rslidar` 正确 |
| 0.4 | 若短期拿不到原始 PCD：回放降级为「只播 pcd_img 渲染图」，在 manifest 里标注 `pointcloud_mode: image` |

**验收**：~~`ls pointclouds/back/*.pcd | wc -l` = 1503~~（back 实际索引为 302 行）；各通道索引连续，随机 5 帧可正常解析。当前原始 PCD 全缺失，已按 0.4 在 manifest 标注 `pointcloud_mode: image`。

---

## 3. 阶段 1：数据集格式与解析库

### 3.1 格式定义

```
dataset_root/
├── manifest.yaml              # 数据集描述（必须）
├── csv/                       # 时间索引（沿用现有结构）
│   ├── vehicle_driving_status.csv
│   ├── planned_paths.csv
│   ├── obstacles_detail.csv
│   ├── pointcloud_timestamps.csv
│   └── video_timestamps.csv
├── pointclouds/               # 原始 PCD（阶段 0 补齐）
├── videos/                    # 原始 MP4
└── checksums.sha256           # 可选：文件校验
```

### 3.2 manifest.yaml schema

```yaml
dataset: data-sample
version: 1
vehicle_id: vehicle-001
time_range: [1794900489.368, 1794900519.000]
clock_source: header_stamp
topics:
  - name: /vehicle/status/velocity_status
    type: autoware_vehicle_msgs/msg/VelocityReport
    index: csv/vehicle_driving_status.csv
    time_col: record_ts_s
    field_map: {longitudinal_velocity: "【运动-实际车速】_m_s"}
    qos: {reliability: reliable, durability: volatile}
  - name: /planning/trajectory
    type: autoware_planning_msgs/msg/Trajectory
    index: csv/planned_paths.csv
    time_col: path_ts_s
  - name: /perception/object_recognition/objects
    type: autoware_perception_msgs/msg/PredictedObjects
    index: csv/obstacles_detail.csv
    time_col: obs_ts_s
    parser: obstacle_polygon   # x:y;x:y 字符串解析
  - name: /rslidar_points_back
    type: sensor_msgs/msg/PointCloud2
    index: csv/pointcloud_timestamps.csv
    time_col: header_stamp_s
    data_col: pcd_rel_path
    frame_id_col: frame_id
  - name: /cam6/compressed
    type: sensor_msgs/msg/CompressedImage
    index: csv/video_timestamps.csv
    time_col: header_stamp_s
    data_col: {file: mp4_rel_path, seek_col: pts_sec}
```

### 3.3 解析库接口

```cpp
class DatasetReader {
public:
  bool load(const std::string & manifest_path);
  std::vector<Event> nextBatch(double up_to_stamp);   // 时间窗口
  double startStamp() const;
  double endStamp() const;
};

class TopicIndex {
public:
  size_t lowerBound(double stamp) const;   // 二分查找
  const Row & at(size_t i) const;
};
```

| 任务 | 内容 |
|---|---|
| 1.1 | 定义 manifest schema + 校验器 |
| 1.2 | 实现 CSV 解析（UTF-8 BOM、中文列名、双时间戳） |
| 1.3 | 时间索引（排序 + 二分查找） |
| 1.4 | 单测：300 条车辆状态按 stamp 升序读出 |

**验收**：单测通过；~~读完 1503 帧点云索引耗时 < 100ms~~（1503 为原误判）。实测 1502 行五路混合点云索引读取耗时 7.249ms，满足 < 100ms。

---

## 4. 阶段 2：最小可回放（/clock + 车辆状态）

| 任务 | 内容 |
|---|---|
| 2.1 | `clock_publisher`：按采集时间推进 `/clock`（可倍速） |
| 2.2 | `player_node` 最小版：只回放 `/vehicle/status/velocity_status` |
| 2.3 | 时间轴调度：`target = t0 + (stamp - t0)/rate`，不用逐条 sleep 漂移 |
| 2.4 | launch：`play.launch.py` 带 `use_sim_time:=true` |

**验收**：
- `ros2 topic hz /vehicle/status/velocity_status` ≈ 10 Hz
- `/clock` 单调递增，与 CSV 时间一致
- 回放 30 秒数据，wall time 约 30 秒（rate=1.0）

---

## 5. 阶段 3：轨迹与障碍物

| 任务 | 内容 |
|---|---|
| 3.1 | `trajectory_player`：CSV 起/中/终点 → 插值成 `Trajectory` |
| 3.2 | `objects_player`：障碍物行 → `PredictedObjects` |
| 3.3 | 轮廓解析器：`x:y;x:y;...` → `Polygon` |
| 3.4 | 坐标系：统一 `map`，校验 `heading_deg` 转四元数 |

**验收**：RViz 中轨迹与障碍物随时间推进，与回放时间对齐。

---

## 6. 阶段 4：点云与视频

| 任务 | 内容 |
|---|---|
| 4.1 | `pointcloud_player`：PCD → `PointCloud2`，流式读取单帧 |
| 4.2 | `camera_player`：MP4 + `pts_sec` 定位 → `CompressedImage` |
| 4.3 | 视频 seek：`VideoCapture.set(CAP_PROP_POS_MSEC)`，容忍关键帧误差 |
| 4.4 | 背压：点云/视频发布慢时不追帧，丢帧计数 |

**验收**：
- RViz 点云连续显示，无明显卡顿（10 Hz）
- `rqt_image_view` 视频与点云时间差 < 100ms
- CPU 占用可接受（单容器 < 200%）

---

## 7. 阶段 5：采集端

| 任务 | 内容 |
|---|---|
| 5.1 | `recorder_node`：订阅话题 → 写 CSV 索引 + 二进制 |
| 5.2 | 时间戳：一律写 `header.stamp`，另记 `recv_ts` |
| 5.3 | 分片策略：按大小（如 512MB）或时长（如 60s）切分 |
| 5.4 | 优雅退出：SIGINT 时 flush 索引、写 manifest |
| 5.5 | 与回放共用同一 manifest schema |

**验收**：录制 30 秒 → 用阶段 2–4 的 player 回放成功，画面一致。

---

## 8. 阶段 6：控制与工具

| 任务 | 内容 |
|---|---|
| 6.1 | 服务：`/player/pause`、`/player/set_rate`、`/player/seek`、`/player/step` |
| 6.2 | 参数：`loop`、`start_offset`、`end_offset` |
| 6.3 | CLI：`dataset_check`（帧数/时间连续性/文件缺失） |
| 6.4 | 状态话题：`/player/status`（JSON：当前时间、倍速、进度） |

**验收**：倍速 0.5/2.0 生效；seek 到指定时间后消息与 CSV 对齐。

---

## 9. 里程碑总览

| 阶段 | 产出 | 依赖 | 验收要点 |
|---|---|---|---|
| 0 | [x] image 降级（原始 PCD 缺失） | 车端导出 | 总索引 1502 行；back/front/left/mid/right 分别 302/298/301/298/303 行；各通道帧序号连续、时间单调；PNG 21 张 |
| 1 | [x] `dataset_reader` 库 | — | 4/4 测试通过（含真实样例）；1502 行混合点云索引读取 7.249ms；back 过滤后 302 帧 |
| 2 | 最小回放（clock + 车速） | 1 | 10Hz、时钟单调 |
| 3 | 轨迹 + 障碍物 | 2 | RViz 对齐 |
| 4 | 点云 + 视频 | 3 | 无明显卡顿 |
| 5 | 采集端 | 1 | 录完能回放 |
| 6 | 控制与校验工具 | 2–5 | 倍速/seek 生效 |

---

## 10. 风险与对策

| 风险 | 影响 | 对策 |
|---|---|---|
| PCD 原始文件缺失 | 点云无法回放 | 阶段 0 前置；短期降级为 png 渲染图 |
| 两套时间戳混用 | 回放顺序错乱 | 强制只用 `header_stamp`，`recv_ts` 单列统计 |
| MP4 seek 精度 | 视频与点云不同步 | 按关键帧对齐，误差 >100ms 时提示 |
| 不补 `/clock` 开 `use_sim_time` | Autoware 全部卡住 | launch 里必须同时起 clock 和 player |
| QoS 不匹配 | 地图/静态话题收不到 | manifest 里显式声明 QoS，启动时校验 |
| 磁盘 IO 瓶颈 | 点云回放掉帧 | 流式读取 + 预读 1–2 帧 |
| 中文列名/UTF-8 BOM | 解析失败 | 统一按 UTF-8-sig 读取，列名做映射 |

---

## 11. 目录结构（阶段 1 落地后）

```
src/local/data_replay/
├── CMakeLists.txt
├── package.xml
├── config/
│   ├── topics.yaml
│   └── player.yaml
├── include/data_replay/
│   ├── dataset_reader.hpp
│   └── topic_index.hpp
├── src/
│   ├── dataset_reader.cpp
│   ├── clock_publisher.cpp
│   ├── player_node.cpp
│   ├── trajectory_player.cpp
│   ├── objects_player.cpp
│   ├── pointcloud_player.cpp
│   └── camera_player.cpp
├── launch/
│   ├── play.launch.py
│   └── record.launch.py
└── test/
    └── test_dataset_reader.cpp
```

---

## 12. 分支与提交规范

| 项 | 约定 |
|---|---|
| 当前分支 | `feature/data-replay` |
| 提交粒度 | 每个阶段一个或多个 commit，信息格式 `feat(data_replay): 阶段N xxx` |
| 与键盘分支 | 不合并、不改键盘包；需要时单独 cherry-pick |
| 数据文件 | 不进 git（加 `.gitignore`），只存路径约定 |
| 验收留痕 | 每阶段完成在本文档「里程碑」表打勾并记实测值 |

---

## 13. 协作约定（新会话开工前必读）

| 项 | 约定 |
|---|---|
| 沟通语言 | 中文 |
| 命令格式 | 必须可直接复制；区分 🖥 宿主机 / 🐳 容器 |
| 文档粒度 | 每步给具体命令 + 期望输出 + 验收标准，不写“视情况而定” |
| 改动说明 | 每次改代码/配置后列出：改了哪些文件、为什么、如何验证 |
| 分支纪律 | 只在 `feature/data-replay` 提交，绝不改动键盘包或 `feature/keyboard-speed` |
| 数据文件 | PCD/MP4 不进 git，只在 manifest 里约定路径 |
| 依赖约束 | 不引入 rosbag2；优先使用 Autoware 已有依赖 |
| 阶段验收 | 每阶段结束给出可执行验证命令 + 实测结果，未通过不进入下一阶段 |
| 与键盘线关系 | 两条线独立演进；需要复用代码时用 cherry-pick，不做整支合并 |

### 新会话开场模板

```text
项目：Autoware L4 数据采集与回放模块（不使用 rosbag）
代码仓库：/home/wayne/.cache/awtest/ws/autoware/src/local（独立 git 仓库，当前分支 feature/data-replay）
开发计划：/home/wayne/文档/Trae-CN/temp_20261128_01/Autoware_数据采集回放_开发计划.md
数据包：/home/wayne/文档/Trae-CN/temp_20261128_01/data-sample/data-sample
先读开发计划文档（尤其第 13 节协作约定），再按阶段推进。
```

---

## 14. 配套能力：无 RViz 空间可视化（前置 Demo 已完成）

> 详细架构、依赖与阶段划分见
> `/home/wayne/.cache/awtest/ws/autoware/.trae/documents/autoware_spatial_visualization_architecture.md`

| 项 | 内容 |
|---|---|
| 目标 | 浏览器三维界面显示多路激光点云拼接、Lanelet2/PCD 地图、自车轨迹、规划轨迹、感知目标、相机图像空间投影；实时 Autoware 与回放共用标准 ROS 2 话题 |
| 技术路线 | ROS 2 C++ 二进制 WebSocket 桥 + Three.js 前端；不使用 RViz、rosbag、rosbridge JSON/Base64 |
| 当前状态 | 文件型数据闭环已打通并实测：`src/local/spatial_viz_web/` 直接加载数据集，48 帧可播放/拖动，5 路点云约 4.85 万点/帧，浏览器 58–60 FPS；支持点云-图像 RGB 融合上色（按相机内参/外参投影采样，多相机按视线夹角择优） |
| 合成数据 | `src/local/tools/gen_demo_dataset.py`：前 270°、左右后 180°、中 360° 激光 + 前后左右 120° 相机 + 位姿/轨迹/目标，输出到 `spatial_viz_web/public/dataset/`（已 gitignore） |
| 下一步 | 第 2 阶段依赖与配置骨架 → bridge 核心 → 用 WebSocket 数据源替换 `DatasetSource`，渲染层不改 |
| 关键约束 | 传感器图层 ID 用 `lidar:`/`cam:` 前缀避免同名冲突；数据集/回放用版本号或 `replay_epoch` 失效缓存；相机图像需去畸变后再投影，示例中的圆柱面仅为近似 |
