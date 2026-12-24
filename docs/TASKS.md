# 任务交接与状态（TASKS.md）

> 本文件是跨电脑续接工作的唯一入口。每次会话结束前更新「进度 / 待办」，随代码一起提交。
> 新机器 clone 后，先让 AI 读本文件，再读 `docs/` 下对应设计文档。

## 当前目标

Autoware L4 数据采集与回放（不使用 rosbag）：

- 已完成：文件型数据集读取、无 RViz 三维空间可视化、点云-图像融合、前端工程化与协议脚手架；
- **方向调整（2026-12-15）：以 Foxglove + MCAP 为主线**，自研 Web 暂停扩展；
- **数据格式与传感器配置以 `data-sample` 为准**；Waymo 数据仅用于验证 Foxglove 的可视化能力，不做正式契约；
- 进行中：P0 能力验证（Waymo → MCAP），随后 P1 冻结通道契约、P2 做 data-sample 正式适配器；
- 待验证：Autoware 实时话题经 `foxglove_bridge` 可视化、Orin 部署。

## 分支与仓库

- 仓库：`git@github.com:WayneCherish/AutowareForFoda.git`
- 分支：`feature/data-replay`
- 上游：不要向 `/home/wayne/.cache/awtest/ws/autoware` 根仓库提交（那是 Autoware 官方仓库）

## 已完成

| 模块 | 内容 | 验证 |
|---|---|---|
| 数据集读取 | `data_replay`：manifest 校验、CSV/BOM、话题过滤、批次读取 | 4 项单测通过 |
| 空间可视化 | 五路激光拼接、自车轨迹、目标线框、相机曲面 | 浏览器 48 帧可播放/拖动 |
| 图像融合 | 按内参/外参投影采样，多相机按视线夹角择优 | 帧 20 可见点约 56,608 |
| 工程化 | Vite + TS 协议 + Vitest + CI + Dockerfile | `npm run build` 通过 |
| 文档 | 架构、前端设计、部署、维护指南、开发计划 | 见 `docs/` |

## 关键决策

- PCD / PointCloud2 一律为**传感器局部坐标**，渲染端统一做 `map_T_sensor`，桥接层禁止二次变换。
- 图层 ID 契约：`lidar:<name>`、`cam:<name>`，其余固定名（`ego-trail`、`ego-box`、`planning`、`objects`、`grid`）。
- 数据集不进 Git；`manifest.generated_at` 负责缓存失效；接 ROS 后用 `replay_epoch`。
- 前端数据源抽象为 `DatasetSource`，接桥时新增 `WebSocketDatasetSource`，不改 `scene.js`。
- 构建与测试统一用容器内 uid 1000（`docker exec --user aw`）。

## 方向调整：Foxglove（2026-12-15）

评估结论：Foxglove 覆盖约 85% 自研功能，唯一缺口是「相机图像在 3D 空间中的拼接」。
已确认的路线：

- 统一存储格式为 **MCAP**，直接写入，**不经过 rosbag2**；
- MCAP 使用 `foxglove.*` protobuf schema，回放不依赖 ROS；
- 自研 Web 暂停扩展，仅保留作为嵌入式 HMI 的备选；
- 图像融合改为离线把 RGB 烘焙进点云，不再做纹理面片；
- Autoware 实时链路走 `foxglove_bridge`；Orin 只跑 bridge 或提供 MCAP，笔记本远程观看。

## 定位：Waymo 只做能力验证（2026-12-15 确认）

**Waymo 数据不是目标格式，只用来验证 Foxglove 能否覆盖自研可视化能力**：多路点云、多相机、3D 框、自车/规划轨迹、地图要素、时间轴回放。
结论一旦拿到，Waymo 适配器只留在 `tools/`，不进入产品链路，不为其保留 schema 兼容层、不按它的命名建立正式契约。

**正式传感器安装、通道命名、标定外参、落盘格式一律以 `data-sample` 为准。**

### data-sample 权威事实（2026-12-15 实测）

| 项 | 现状 |
|---|---|
| 相机 | 4 路 MP4：`cam6_front` / `cam3_left` / `cam0_right` / `cam5_rear`，1920×1080，约 20 Hz；逐帧 `pts_sec` + `jpeg_bytes` 记录在视频索引 CSV |
| 激光 | 1 路 `/rslidar_points_back`，`frame_id=rslidar`，binary PCD 78,750 点（5×15,750），≈1.2 MB/帧；样例包只给 PCD 预览 PNG（`pointcloud_mode: image`），**无真实 PCD** |
| 话题 | `/vehicle/status/velocity_status`、`/planning/trajectory`、`/perception/object_recognition/objects`（多边形）、`/cam*/compressed`、`/rslidar_points_*` |
| 索引 | `manifest.yaml` + 8 个 CSV（速度宽表、规划路径、障碍物多边形、传感器状态、告警、系统日志、点云/视频时间戳、软件版本） |
| 时间 | `clock_source: header_stamp`，样例 30 s |

### 由 data-sample 推出的契约原则

1. **通道名沿用 data-sample 的 `ros_topic`**（`/rslidar_points_back`、`/cam6/compressed`…），不新造命名空间；多雷达按 `lidar_position`（back/front/left/right…）扩展。
2. **传感器数量与安装位不写死**：以「传感器套件配置」YAML（逻辑通道 ← topic、frame_id、外参文件、标定版本）为唯一来源；Waymo 的 5 雷达只是该配置的一种实例。
3. **schema 字段只覆盖 data-sample 已有的量**（点云 XYZI、JPEG、Box/Polygon、轨迹、速度）；Waymo 独有的 RangeImage / 2D 标注 / elongation 不建正式字段。
4. **坐标系与时间沿用现有约定**：点云为传感器局部坐标，渲染端统一做 `map_T_sensor`；时间用 `header_stamp` 秒→纳秒。

### 分阶段计划（每阶段有验收门）

| 阶段 | 内容 | 验收门 |
|---|---|---|
| P0 能力验证 | Waymo tfrecord → MCAP：点云/图像/TF/框/轨迹/地图要素；`tools/` 下一次性脚本，不工程化 | Foxglove 中 5 路点云同屏、图像朝向与点云一致、框贴合、时间轴可拖；记录性能 |
| P1 契约冻结 | 通道清单表：通道名、schema、frame_id、坐标、时间、QoS 映射；最小实现集 = data-sample 的 4 相机 + 1 雷达 | Waymo 与 data-sample 都能映射到同一张表（Waymo 多出通道标注「仅验证」） |
| P2 正式适配器 | data-sample → MCAP：manifest 驱动，CSV→消息，MP4 按 `pts_sec` 抽帧转 JPEG，PCD 直读；缺 PCD 时输出显式告警而非伪造点云 | 同一帧的点数/图像/目标框与现有自研查看器显示一致 |
| P3 传感器安装对齐 | 确认正式套件（雷达数量、安装位、内外参、时间同步）后，只改套件配置与标定文件 | 新采一段数据，零代码改动即可转换并回放 |
| P4 实时链路 | `foxglove_bridge` 配置、Lanelet2→SceneUpdate、布局文件、Orin 资源测试 | 实车话题在 Foxglove 中可看，CPU/RSS 达标 |
| P5 自研 Web 去留 | 确认「图像 3D 空间拼接」用离线烘焙解决后，再决定是否下线自研前端与 36 字节协议 | 决策记录写入本文件 |

### 待定的技术依赖

- MCAP 写入：venv 内安装 `mcap` 库，或按规范自写最小 writer（Header/Schema/Channel/Message + Chunk 索引 + Footer）。系统 Python 3.14 受 PEP 668 限制，尚未安装，方案待定后再动。
- `foxglove.*` schema proto：GitHub raw 可达，可直接下载后本地编译，不需要额外镜像。

## P0 进展：Waymo → MCAP 工具链（2026-12-15）

代码在 `tools/waymo2mcap/`（一次性验证脚本，不进产品链路）。宿主 Python 3.14 没有 protobuf 运行时、没有 numpy、pip 受 PEP 668 限制，也没有 mcap 库，因此全部零依赖实现：

| 文件 | 作用 |
|---|---|
| `protowire.py` | 手写 protobuf 线格式编解码（写 foxglove 消息、读 Waymo proto） |
| `mcap_writer.py` | 自写 MCAP：Header/Schema/Channel/Message + Chunk + MessageIndex + ChunkIndex + Statistics + SummaryOffset，chunk CRC 真实计算，可按时间 seek |
| `foxproto/foxglove/schemas.proto` + `foxglove.desc` | 本地 `protoc` 编译的 FileDescriptorSet，作为 schema 内嵌进 MCAP（Foxglove 用内嵌描述符解码） |
| `waymo_decode.py` | tfrecord → 雷达/相机/3D 框/地图要素/位姿/标定（无 TensorFlow） |
| `fox_msgs.py` | PointCloud / CompressedImage / FrameTransforms / PoseInFrame / SceneUpdate 编码 |
| `convert.py` | CLI：tfrecord → mcap |

### 解码关键结论（实测验证集帧 0，10 Hz、199 帧）

- **相机投影约定**：`p_cam = Rᵀ(p_vehicle − t)`，`u = fu·(−y_cam)/x_cam + cu`，`v = fv·(−z_cam)/x_cam + cv`。与 Waymo 自带 `projected_lidar_labels` 的 2D 框平均 IoU **0.93**，其余 47 种轴/符号组合 ≤ 0.06。
- 相机坐标系为 **x 前 / y 左 / z 上**，与车体系同向（不是 OpenCV 的 z 前）。
- **雷达 range image**：row 0 对应最高仰角。TOP 用 `beam_inclinations` 倒序（+2.26°→−17.7°）；短距 4 路无 beam 表，按 `inclination_max→min`（+30°→−90°）线性插值。
- **方位角**：`az = az0 − 360°·col/W`，az0 逐传感器固定、段内稳定（top 31.40°、front 182.08°、side_left 91.34°、side_right 271.15°、rear 359.50°），由 `camera_projection` 真值反推，残差 0.05°。
- **几何自检**：TOP 点云落在 3D 框内（0.2 m 余量）20.7%，108 个框命中 99 个；俯视渲染确认车道线、车辆框与点簇对齐。

### 产物与命令

```bash
python3 tools/waymo2mcap/convert.py <tfrecord> -o out.mcap \
    [--max-frames N] [--max-range 米] [--point-stride K] [--no-images] [--no-map]
```

- 整段 199 帧：**862 MB / 24 s**（0.12 s/帧），5 MB/帧，另外 1 段可同法转换。
- 通道：`/lidar/{top,front,side_left,side_right,rear}`（PointCloud，XYZI float32，传感器局部坐标）、`/camera/*`（CompressedImage jpeg 透传）、`/tf`（FrameTransforms）、`/ego/pose`、`/labels/boxes`、`/map/features`、`/ego/trail`（SceneUpdate）。
- TF 链：`map → vehicle → <各雷达/相机>`；地图要素发布在 `map`（Waymo 只在每段首帧给地图），点云不做隐式变换。
- 结构自检已通过：magic/footer/summary 顺序、消息数（199 帧 → 2787 条）、100 个 chunk 的 CRC 全部正确、各通道消息可按字段号解回。
- **MCAP 写入踩坑（已修，靠 libmcap 参考文件反查）**：`Chunk.records` 必须带 **u64 长度前缀**；`ChunkIndex.message_index_offsets` 是 `map<u16, u64>`（键为 channel_id，不是 u32）；chunk CRC 只覆盖 records 字节（不含长度前缀）；`compressed_size`/`uncompressed_size` 都取 records 长度。修好后用容器内 `libmcap` 的 C++ 读取器（`/tmp/ref_mcap <file> read`）回读：43 条消息、0 problems。
- **坐标重定基**：Waymo 全局坐标离原点约 47 km，Foxglove 默认机位停在原点会看到空白。转换时把 `map` 原点平移到这一段首帧自车位置（TF、ego pose、轨迹、地图要素一起平移），打开即可看到数据。
- **未完成**：在 Foxglove Studio 里目视确认回放效果（需人工打开 `waymo_seg1.mcap`）。

## data-sample → MCAP（已实现，2026-12-15）

工具：`tools/datasample2mcap/`（复用 `tools/waymo2mcap` 的 `mcap_writer` / `protowire` / `fox_msgs`，未改动后者）

```bash
python3 tools/datasample2mcap/convert.py <dataset_root> -o out.mcap \
    [--max-frames N] [--lidar auto|pcd|virtual|none] [--virtual-points 4000] \
    [--cameras all|front] [--no-video] [--strict-pcd]
```

### 实测数据事实（`/home/wayne/文档/Trae-CN/temp_20261128_01/data-sample/data-sample`）

- `vehicle_driving_status.csv`：299 行 / 119 列 / 10 Hz，含 `loc_map_x/y/z_m`（局部地图坐标，已接近原点）、`loc_math_angle_deg`、`can_wheel_speed_mps`、经纬高；**整段车速为 0，车辆静止**。
- `obstacles_detail.csv`：329 行，`polygon_or_bbox` 是 `x:y;x:y;x:y;x:y` 四角（地图坐标），类别只有"左侧车道外/右侧车道外"两种。
- `planned_paths.csv`：55 行，**起点/中点/终点/`sampled_xy_points` 全为空**，只有速度标量为 0 → 轨迹通道为空（仅建通道）。
- `video_timestamps.csv` + `videos/`：4 路 1920×1080、9.95 fps，cam6=前 / cam3=左 / cam0=右 / cam5=后，按 `header_stamp_s` 作时间戳。
- `pointcloud_timestamps.csv`：1502 行 5 路（back/front/left/mid/right），两类规格 5×15750=78750 点、96×900=86400 点，`binary` 格式；**PCD 文件全部缺失**，`pointcloud/` 下只有 21 张前视渲染 PNG（2D，不可当点云）。

### 通道契约（与 Autoware 话题名对齐）

`/localization/kinematic_state`、`/vehicle/status/velocity`、`/planning/speed_cmd`、`/control/speed_target`（均为 `foxglove.Odometry`，速度放 `twist.linear.x`，供 Plot 画曲线）；`/perception/object_recognition/objects`、`/planning/trajectory`、`/ego/trail`（SceneUpdate）；`/sensing/camera/{front,left,right,rear}/image`（CompressedImage）；`/sensing/lidar/{back,front,left,mid,right}/pointcloud`（PointCloud）；`/tf`（`map→base_link`）。

### 点云 provider（可切换）

- `--lidar auto`：按 `pcd_rel_path` 找真实 PCD（存在且非空才用），否则退化为虚拟点云；`pcd` 强制真实，`virtual` 强制虚拟，`none` 关闭。
- `PcdFileSource`：按 `FIELDS/SIZE/TYPE/COUNT` 通用解析 ascii 与 binary，缺 `intensity` 填 1.0；不支持 `binary_compressed`（LZF）。
- `VirtualPointCloudSource`：用 CSV 的 `total_points` 做对数截断（默认 ≤4000 点/帧），按 `frame_seq` 确定性生成地面环 + 前方立方体轮廓，坐标在 `base_link`。
- **诚实性**：启动 stderr 警告 + 输出同目录 `.json` sidecar（`pointcloud_source` / `pointcloud_virtual` / `pointcloud_note` / 各通道消息数），topic 名与真实一致，避免切换时改 layout。
- 真实 PCD 到位后只需 `--lidar auto`（或指向含 pcd 的目录），不改代码。

### 真实点云已部分到位（2026-12-24）

- 位置：`/home/wayne/文档/Trae-CN/temp_20261128_01/data-sample-update/pointclouds/`，57 个 PCD，**仅 front 一路**、平铺存放（CSV 期望 `pointclouds/front/...`）。
- 其中 **50 个属于本数据集**（时间戳 1794900489~1794900518，与 CSV 索引逐一对上）；另外 7 个时间戳为 1797941392~1797941393，属另一段采集，**没有对应 CSV 索引，未转换**。
- 格式：`FIELDS x y z intensity`、全 float32、`DATA binary`、78750 点/帧、1,260,188 字节；**含 NaN 无效点**（实测单帧 78750 → 有效 74018，丢 4732），已在 `sanitize_xyzi()` 中过滤，避免 Foxglove 包围盒/着色统计失效。
- 坐标实测：x 3.96~80.8 m（全在前方）、y ±70 m、z −2.32~2.44 m，符合前视雷达。
- 转换用合并视图 `/tmp/ds_merged`（csv/videos 指向 update 目录、manifest 指向原数据集、`pointclouds/front` 符号链接到平铺目录），`--lidar auto` 自动走 `PcdFileSource`。
- 产物：`data-sample-realpcd.mcap`（294 MB / 3165 条，libmcap 0 problems）：front 点云 50 帧真实数据，其余 4 路雷达 0 条（无文件即跳过，不用虚拟点云冒充）；`data-sample-realpcd_50f.mcap` 为 5 秒冒烟版。

### 已知假设与遗留

- **无相机/雷达外参**：所有传感器通道 `frame_id` 统一用 `base_link`，`/tf` 只有 `map→base_link`；外参文件到位后需新增静态 TF 并改 `frame_id`。
- 自建 `foxglove.Odometry` 描述符（本地 `foxglove.desc` 里没有该消息），追加进同一 FileDescriptorSet。
- `--max-frames` 以自车采样为基准截断，其他流按 `<=` 该时刻截断。
- 校验：`libmcap` C++ 读取器 `messages=4617 problems=0`；自写解析 `disorder=0`。
- 产物：`/home/wayne/datasets/MultiLidar/mcap/data-sample.mcap`（328 MB / 4617 条）、`data-sample_50f.mcap`（58 MB）。

## 待办

1. **P0 收尾**：Foxglove Studio 打开 `waymo_seg1.mcap`，确认点云/图像/框/轨迹对齐与时间轴拖动；确认后即转 P1。
2. **P1**：冻结 MCAP 通道契约表（以 data-sample 话题为准）。
3. **P2**：data-sample 转换器已跑通，待补：真实 PCD、相机/雷达外参、`foxglove.ImageAnnotations` 2D AR 标注、2D 障碍物投影。
4. 离线图像融合烘焙 RGB 点云（复用现有算法）。
5. Autoware 实时：`foxglove_bridge` 启动配置、Lanelet2 转换、布局文件。
6. Orin：bridge 资源占用、远程观看、ARM64 桌面版可用性实测。
7. 评估是否下线 `spatial_viz_bridge` 计划与自研 36 字节协议（P5）。

## 验证命令

```bash
# C++ 构建与测试（容器，uid 1000）
docker exec --user aw -e DATA_REPLAY_SAMPLE_ROOT=/tmp/data_replay_sample \
  -w /home/aw/ws/autoware aw_dev bash -lc \
 'source /opt/ros/jazzy/setup.bash && \
  colcon build --packages-select data_replay --cmake-args -DCMAKE_BUILD_TYPE=Release && \
  colcon test --packages-select data_replay && colcon test-result --verbose'

# 前端
cd spatial_viz_web && npm ci && npm run typecheck && npm test && npm run build

# 演示数据与服务
python3 tools/gen_demo_dataset.py
python3 -m http.server 8099 --bind 127.0.0.1 --directory spatial_viz_web/dist
```

## 文档索引

| 文件 | 内容 |
|---|---|
| `docs/architecture.md` | 系统架构、与 ROS/Autoware 的关系、阶段结论 |
| `docs/web_design.md` | 前端分层、数据契约、帧生命周期、融合算法、演进方向 |
| `docs/web_deployment.md` | 维护、编译、跨平台（x86/ARM64）部署 |
| `docs/dev_guide.md` | 容器、编译、单项测试、功能验收、VS Code/Trae 配置 |
| `docs/development_plan.md` | 分阶段开发计划与验收记录 |
