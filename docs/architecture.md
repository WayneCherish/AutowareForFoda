# Autoware 无 RViz 空间可视化：架构与实施计划

## Context

当前 `data_replay` 只完成数据集 Reader，尚无 player；样例数据没有原始 PCD、Lanelet2/PCD 地图及完整 TF/标定。新功能需要显示动态点云、两类地图、自车位姿/实际轨迹、规划轨迹和感知目标，同时保证实时 Autoware 与数据回放共用接口，并可迁移到 ARM64 Orin。

已确认的首选方案：**ROS 2 C++ 二进制桥接后端 + Three.js 浏览器前端**。Orin 默认无桌面运行，浏览器负责 WebGL2 渲染；不使用 RViz、ROS 1 或 rosbridge JSON/Base64。首期验收单路约 8 万点、10 Hz，协议和配置可扩多路。

## 1. 架构边界与结构关系

```text
实时 Autoware ─┐
               ├─ 标准 ROS 2 话题 + TF → spatial_viz_bridge → HTTP/WebSocket → Three.js
data_replay  ──┘                              ├─ 动态场景二进制流
                                              └─ 静态地图分块/缓存
```

| 模块 | 责任 | 明确不负责 |
|---|---|---|
| `data_replay` | 按原开发计划发布 `/clock`、标准 Autoware/ROS 消息和回放 TF | 不读取浏览器请求，不包含 Web/Three.js，不依赖 bridge |
| Autoware | 提供实时感知、规划、定位、地图和 TF；复用 map loader 与 Lanelet2 MarkerArray 转换节点 | 上游源码零修改，不启动 RViz |
| `spatial_viz_bridge` | 订阅、QoS、TF 查询、消息归一化、二进制编码、背压、地图分块和静态站点服务 | 不直接读 CSV/PCD/MP4，不实现感知/规划，不修改控制链 |
| `spatial_viz_web` | 协议解析、Three.js 场景、图层/相机、时间缓冲、连接与缺数状态 | 不直接访问 ROS/DDS，不直接解析数据集，不伪造缺失数据 |

新增顶层目录：

- `src/local/spatial_viz_bridge/`：独立 `ament_cmake` 包，含 `include/`、`src/`、`config/`、`launch/`、`test/`。
- `src/local/spatial_viz_web/`：独立 TypeScript/Vite/Three.js 工程，含协议解析器、场景层、组件和测试；无 ROS 依赖。
- `src/local/docker/spatial-viz/`：多阶段构建与 ARM64 部署配置；不修改 Autoware 上游 Docker 文件。

复用现有实现：

- `data_replay/include/data_replay/dataset_reader.hpp` 的 `DatasetReader::load/nextBatch` 只供后续 player 使用，可视化端不链接 Reader。
- `core/autoware_core/map/autoware_lanelet2_map_visualizer/src/lanelet2_map_visualization_node.cpp` 已将 `LaneletMapBin` 转为 `visualization_msgs/MarkerArray`，作为无 RViz 的 headless map provider 直接复用。
- `autoware_map_launch/launch/map_loader/lanelet2_map_loader.launch.xml` 和 `pointcloud_map_loader.launch.xml` 负责地图加载，bridge 只消费输出消息。

## 2. ROS 2 数据契约

话题名全部通过 YAML/remap 配置，不假定所有 Autoware 版本使用固定全局名。

| 图层 | 默认输入 | 类型 | 建议 QoS |
|---|---|---|---|
| 动态点云 | `/rslidar_points_back`，列表可扩展 | `sensor_msgs/msg/PointCloud2` | `best_effort/volatile/KeepLast(1)` |
| PCD 地图 | `/map/pointcloud_map` | `sensor_msgs/msg/PointCloud2` | `reliable/transient_local/1` |
| Lanelet2 地图 | `/map/vector_map_marker` | `visualization_msgs/msg/MarkerArray` | `reliable/transient_local/1` |
| 感知目标 | `/perception/object_recognition/objects` | `autoware_perception_msgs/msg/PredictedObjects` | 与发布端匹配，默认 `reliable/volatile/1` |
| 规划轨迹 | `/planning/trajectory` | `autoware_planning_msgs/msg/Trajectory` | `reliable/volatile/1` |
| 自车位姿 | `/localization/kinematic_state` | `nav_msgs/msg/Odometry` | `reliable/volatile/1` |
| 时间 | `/clock`、`/tf`、`/tf_static` | `rosgraph_msgs/Clock`、TF2 标准消息 | 按 ROS 2 标准约定 |

- 实际自车轨迹由 Odometry 在前端环形缓冲中累积，与 `/planning/trajectory` 分层显示。
- 点云优先解码 FLOAT32 XYZ，可选 FLOAT32 intensity；按 `point_step/row_step/field offset` 读取，不支持布局要报告，不能按固定结构强转。
- TF 按消息时间戳查询 `map_T_sensor/base_link`。点云发送原始 XYZI 与变换矩阵，由 GPU 应用矩阵，避免后端逐点变换。
- 感知目标支持 bounding box、polygon、分类、ID、朝向和速度；预测路径作为后续扩展。
- 不使用到包时间替代 `header.stamp`。检测 `/clock` 回退或 seek 时递增 `replay_epoch`，客户端清除旧动态缓冲，静态地图保留。

## 3. 传输、缓存和资源控制

### 动态流

- WebSocket 文本消息只用于 `hello/subscribe/ack/error/status`。
- 二进制消息采用：`uint32_le JSON头长度 + UTF-8 JSON头 + 连续payload`。
- JSON 头携带协议版本、消息类型、stream ID、epoch、序列号、`stamp_ns`、frame ID、编码、点数和 `map_T_source`；payload 为小端 Float32/整数数组，前端直接映射到 TypedArray。
- 不直接映射 C++ 结构体，不引入 FlatBuffers/flatc；版本 major 不兼容时拒绝连接，minor 向后兼容。
- 每客户端、每动态 stream 使用有界 latest-only 队列和总字节上限；慢客户端丢旧帧，不阻塞 ROS executor，并上报丢帧/队列指标。

### 静态地图

- 地图按内容哈希生成 `map_id`，Lanelet2 按稳定 marker/图元批次，PCD 按空间网格和点数上限分块。
- 清单经 WebSocket 获取，块通过 `/v1/maps/{map_id}/{chunk_id}` HTTP 获取，使用 ETag/Cache-Control，重连不重复下载未变化块。
- 后端地图缓存和浏览器保留块均有容量上限；按相机距离/视锥加载，释放不可见块。首期提供基础空间分块，城市级多层 LOD/压缩单独列为后续性能增强。
- 地图数据不进入动态 WebSocket 队列，避免大地图阻塞 10 Hz 点云。

单路 78,750 点 XYZI Float32 每帧约 1.26 MB，10 Hz 约 101 Mbps，尚未计协议开销。必须提供点数上限、抽样/外部降采样配置；五路不承诺在普通 Wi-Fi 下无压缩运行。

## 4. 依赖与配置先行

### 后端依赖

`rclcpp`、`sensor_msgs`、`nav_msgs`、`visualization_msgs`、`rosgraph_msgs`、`autoware_perception_msgs`、`autoware_planning_msgs`、`tf2`、`tf2_ros`、Boost.Beast/Asio、`yaml-cpp`、`nlohmann_json`、OpenSSL libcrypto。

- 已确认 `aw_dev` 容器存在 Beast 和 nlohmann/json 头文件，不存在 FlatBuffers，符合精简方案。
- PCL/pcl_conversions 只加入后续真实 PCD player，不加入 bridge。
- Lanelet2 解析和 `autoware_map_msgs` 由现有 map provider 承担，bridge 只依赖 MarkerArray。

### 前端依赖

Node.js 20 LTS、TypeScript、Vite、Three.js；Vitest 和 Playwright 仅用于开发/测试。锁定依赖版本，运行资产全部本地化，不使用 CDN。Node 只存在于构建机或 Docker build stage，Orin 运行阶段不需要 Node。

### 首批配置文件

- `spatial_viz_bridge/config/bridge.yaml`：监听地址/端口、静态站点目录、访问令牌、允许的 Origin、话题列表/QoS、map/base frame、TF 超时、动态队列字节数、点云限频/最大点数、地图网格/块大小/缓存上限、时间容差。
- `spatial_viz_bridge/launch/spatial_viz.launch.py`：声明参数文件和 web root，仅启动 bridge；地图 provider 与 replay 分别由各自 launch 管理。
- `spatial_viz_web/public/runtime.json`：前端图层和相机默认值；服务地址由同源运行时配置提供，不写死构建机地址。
- `docker/spatial-viz/Dockerfile` 与 `compose.yaml`：前端构建、后端构建、运行配置、只读地图挂载和资源限制。

配置加载后先执行 schema/范围校验和依赖能力检查，再进入业务开发；不合法配置在启动时明确失败，不用静默默认值掩盖错误。

## 5. 当前数据缺口的处理

- `pointcloud_mode: image` 的 PNG 只能作为二维参考图，不能反投影或伪造 PointCloud2；首期三维界面将点云层标为“数据未提供”。
- 没有地图时仅对应图层显示未提供；没有 Odometry/TF 时不绘制原点自车、不启用跟随、不叠加坐标系未知的数据。
- 测试可以使用明确命名的合成 ROS 消息验证协议与渲染，但生产界面必须区分测试源和真实源。
- 为显示真实样例自车轨迹，后续 `data_replay` 增加 Odometry 映射子任务：使用车辆 CSV 的地图坐标、航向和时间戳发布 Odometry/TF；坐标与航向约定必须先由数据所有者确认，不能猜测转换。
- 真实 PCD、Lanelet2/PCD 地图和外参到位后，只改 manifest/标定/地图配置，不改 bridge 和前端代码。

## 6. 分阶段实施（每阶段通过后再进入下一阶段）

0. **可视化前置验证（已完成，2026-12-02）**：不等待 ROS 桥，先用“文件型数据集 + Three.js”打通加载、时间轴拖动、三维拼接、目标框与轨迹显示，验证坐标/外参/数据契约和渲染性能。成果见第 9 节，后续把文件数据源替换为 WebSocket 数据源，渲染层不改。
1. **架构与契约评审**：以本文为准冻结包边界、输入消息、协议版本和性能基线；本阶段不修改业务代码。
2. **依赖与配置骨架**：新增两个包的构建清单、YAML schema/示例、前端锁文件、协议类型定义和 Docker 骨架；验证 x86 与 ARM64 依赖可得性，不实现渲染业务。
3. **bridge 核心**：实现配置加载、ROS 订阅、PointCloud2/Odometry/Trajectory/PredictedObjects/MarkerArray 适配、TF、HTTP/WS、协议、背压和地图分块；添加 C++ 单元测试及合成 ROS 集成测试。
4. **Three.js 前端**：把前置 Demo 的渲染层接入协议数据源，补 Lanelet2/PCD 地图、双轨迹、连接状态、WebSocket 二进制解析和背压指标；添加前端单测和浏览器交互测试。
5. **回放联调**：按原计划依次完成 `data_replay` 阶段 2→3→4，再补 Odometry/TF 映射；实时与回放运行同一 bridge/前端，无数据源条件分支。播放控制服务不属于首期可视化范围。
6. **真实地图与 Orin 验证**：接入实际 Lanelet2/PCD 地图及标定，进行 ARM64 原生构建、远程浏览器、长稳和资源测试；性能未通过只调配置/传输/缓存，不改变 ROS 数据契约。

## 7. Orin 部署约束与首期性能门槛

- Release 构建；目标为 `linux/arm64`，先确认基础镜像 digest 提供 ARM64，不能默认 x86 镜像可运行。
- 默认 bridge、map providers、可选 player 在 Orin 运行；浏览器可在外部笔记本运行。无需 RViz、CUDA、X11/Wayland 或目标机 Node。
- 初始资源预算：bridge + player CPU 不超过 200%、RSS 不超过 2 GiB；map loader 和浏览器单独计量。动态客户端队列初值 8 MiB，地图后端缓存初值 256 MiB，均可配置。
- 有线千兆网络、单路约 8 万点 10 Hz：浏览器目标不低于 30 FPS，消息戳到画面延迟 p95 小于 150 ms，非人为限速丢帧率小于 1%。
- 连续运行 2 小时：动态队列和地图缓存达到上限后 RSS 稳定，无持续增长；断线重连、seek、地图更新均无旧帧残留或重复下载。
- 五路点云调优、压缩/多级 LOD、多路视频、Lanelet2 语义交互、TLS/RBAC 和多车协同不纳入首期性能承诺；协议保留扩展能力。

## 8. 验证方案与验收边界

1. **单元测试**：二进制头大小端/截断/版本、PointCloud2 字段布局、Marker 图元转换、目标分类与姿态、轨迹缓冲、TF 失败路径、队列上限和地图块哈希。
2. **ROS 集成测试**：合成节点同时发布 10 Hz 点云、地图、TF、Odometry、规划轨迹和目标；验证 QoS、时间戳、时钟回退、慢客户端和地图重连。
3. **浏览器验收**：实际打开页面，确认 canvas 正常、各图层可见、自由/跟随相机可用、目标随时间推进、无 WebGL/协议错误；缺数提示使用中性表述。
4. **真实样例验收**：只验收当前已提供的数据层；PCD、地图、Odometry/TF 未补齐的项目明确标为待补，不把合成测试当作真实数据验收通过。
5. **实时/回放一致性**：同一前端和 bridge 配置分别连接两种源，消息类型与渲染结果走完全相同的代码路径。
6. **ARM64 验收**：在 Orin 原生构建/运行，使用远程浏览器完成上述性能和长稳测试，记录 CPU、RSS、带宽、FPS、p95 延迟及丢帧实测值。

主要风险为 TF/外参不准确、巨大地图内存峰值、任意 PointCloud2 布局、TCP 慢客户端和远程访问安全。对应策略是启动诊断、分块与缓存上限、严格解码、有界背压，以及首期仅限可信网络并支持访问令牌/Origin 校验。

## 9. 前置 Demo：文件型数据闭环（已实现并实测）

### 9.1 落地文件

| 文件 | 作用 |
|---|---|
| `src/local/tools/gen_demo_dataset.py` | 合成数据集：5 路激光（前 270°、左右后 180°、中 360°）、4 路 120° 相机、自车位姿/参考轨迹/动态目标；射线投射 + OBB 求交生成点云，软件光栅生成相机图 |
| `src/local/spatial_viz_web/public/index.html` | 查看器页面与图层/时间轴 UI |
| `src/local/spatial_viz_web/public/js/dataset.js` | 数据集访问层（manifest/index/LRU 缓存/预取/版本化 URL），后续替换为 WebSocket 数据源 |
| `src/local/spatial_viz_web/public/js/pcd.js` | 二进制 PCD 解析（按 FIELDS/SIZE/TYPE/COUNT 计算偏移） |
| `src/local/spatial_viz_web/public/js/scene.js` | Three.js 场景：点云拼接、自车、轨迹、目标框、曲面图像屏 |
| `src/local/spatial_viz_web/public/js/main.js` | 时间轴播放/拖动、图层开关、状态栏 |

数据输出到 `spatial_viz_web/public/dataset/`（45 MB，已 gitignore），由静态服务器同源提供，避免跨域与额外后端。

### 9.2 实测结果

- 48 帧 @10 Hz（4.8 s），5 路激光约 4.85 万点/帧（front 14,323 / mid 12,021 / left 8,172 / right 7,580 / back 6,440），4 路相机 640×360。
- 浏览器（宿主机 Chromium）实测 58–60 FPS；时间轴任意拖动到第 36 帧后可见点 58,438，仍 60 FPS；控制台无错误。
- 点云按高度着色，可辨认道路、两侧建筑墙面、车辆/行人目标；目标线框带 ID 标签；自车历史轨迹与参考轨迹分层显示。
- 相机图像以曲面屏放置在各自外参位姿上（水平 120°、垂直 88.5°），默认关闭，勾选后以 30% 不透明度叠加，可按单相机开关。

### 9.3 涉及技术与算法

| 环节 | 技术/算法 |
|---|---|
| 激光仿真 | 方位/俯仰离散采样、射线-平面求交、OBB 射线求交（slab 法）、最近命中取遮挡、按材质赋反射强度 |
| 点云传输/解析 | binary PCD（FIELDS/SIZE/TYPE/COUNT + DATA binary）、小端 Float32 偏移解析、TypedArray 直读 |
| 坐标变换 | 传感器外参（x,y,z,yaw）→ 自车位姿（x,y,yaw）→ map 帧；x 前/y 左/z 上 → Three.js（x, z, −y）；点云在 CPU 端一次性变换后上传 GPU |
| 图像空间化 | 针孔模型 f = (W/2)/tan(HFOV/2)、垂直 FOV 由宽高比推导、以圆柱面近似 120° 视场的投影面、UV 与方位角映射 |
| 图像合成 | 透视投影 + 画家算法按深度排序 + 面片多边形填充（仅用于生成测试数据） |
| 回放 | 时间索引定帧、rAF 时间累积播放、倍速、任意 seek、相邻帧预取、LRU 缓存 |
| 渲染 | Three.js Points/BufferGeometry、顶点色高度渐变、线框 Box、Sprite 标签、透明曲面 Mesh、OrbitControls 跟随相机 |

### 9.4 本次暴露的问题与方案调整

1. **传感器同名冲突**：激光与相机都叫 front/left/right/back，图层开关互相串扰。调整：图层 ID 统一加类型前缀（`lidar:` / `cam:`），配置与前端都以此为契约。
2. **数据集缓存失效**：同名文件重新生成后浏览器仍读旧点云。调整：manifest 增加 `generated_at`，所有数据 URL 附加版本参数；接入 ROS 后由 `replay_epoch` 承担同类职责。
3. **相机图像遮挡**：4 路 120° 图像在空间上接近全包围，默认反而看不清点云。调整：图像默认关闭、曲面半径 6 m、不透明度 0.3，并提供逐相机开关；后续真实相机需按标定做去畸变后再投影。
4. **点云密度与角分辨率**：首版 4,300 点/帧不足以辨认结构。调整：按传感器 FOV 配置方位/俯仰步数，本次提升到约 4.85 万点/帧；真实数据由传感器直接给出，不需要此参数。
5. **渲染层与数据源解耦**：Demo 直接读文件；后续仅替换 `DatasetSource` 为 WebSocket 实现，`scene.js` 的渲染逻辑与图层契约保持不变，避免推倒重来。
6. **拖动时间轴残留旧帧**：切帧是异步加载，旧点云/图像在新数据到达前仍留在场景里。调整：跳帧（帧差大于 1）时先清空动态图层（点云几何、图像纹理、目标框、参考轨迹），再填充新帧；图层开关状态单独记录，重建后按用户选择恢复，避免清空把已关闭的图层重新打开。接入 ROS 后由 `replay_epoch` 触发同样的清空逻辑。
7. **点云随时间整体漂移/剪切**：生成器最初把点云写成世界坐标，查看器又按“外参 + 自车位姿”变换一次，自车运动被叠加两次，建筑与地面环随帧漂移、看起来像在横向滑动。调整：严格约定 **PCD/PointCloud2 一律为传感器局部坐标**，由渲染端统一做 `map_T_sensor` 变换；生成器改为写局部坐标。校验方法：把各帧点云变换到 map 后，统计 z>3 m 的点落在静态建筑 AABB 内的比例，修复后帧 0/20/30/47 均为 100%（修复前会随位移下降）。真实数据同样按此契约校验，桥接层不得做隐式二次变换。

### 9.5 工程结构、构建与复现

前端已改为 Vite 工程（`package.json` + 锁文件 + TypeScript 协议模块），Three.js 从 npm 依赖引入，不再手工 vendor：

```text
spatial_viz_web/
├── index.html            # Vite 入口
├── src/                  # main.js / scene.js / dataset.js / pcd.js / protocol.ts
├── public/dataset/       # 生成的数据（gitignore）
├── dist/                 # 构建产物（gitignore，CI 或 Docker 生成）
└── package.json / package-lock.json / tsconfig.json / vite.config.js
protocol/                 # 文本消息 JSON Schema + 双端共用 fixtures
.github/workflows/ci.yml  # C++（colcon）与前端（npm）两个 job
docker/Dockerfile         # web 构建 → ROS 构建 → runtime 三阶段
```

🖥 生成数据（约 1.5 分钟，输出 45 MB，写入 `public/dataset`）：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local
python3 tools/gen_demo_dataset.py
```

🖥 安装依赖并构建前端：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/spatial_viz_web
npm ci
npm run typecheck
npm test
npm run build
```

🖥 开发模式（Vite 热更新，自动服务 `public/dataset`）：

```bash
npm run dev
```

🖥 或直接预览构建产物，打开 `http://127.0.0.1:8099/index.html`：

```bash
python3 -m http.server 8099 --bind 127.0.0.1 \
  --directory /home/wayne/.cache/awtest/ws/autoware/src/local/spatial_viz_web/dist
```

验收：右上角可见点约 4.8 万，播放/暂停/拖动时间轴正常，勾选任一相机出现半透明曲面图像，融合模式点云呈图像颜色，控制台无报错。

🖥 C++ 侧构建与测试（保持不变）：

```bash
docker exec -w /home/aw/ws/autoware aw_dev bash -lc \
 'source /opt/ros/jazzy/setup.bash && colcon build --packages-select data_replay --cmake-args -DCMAKE_BUILD_TYPE=Release && colcon test --packages-select data_replay && colcon test-result --verbose'
```

🖥 镜像构建（上下文为 `src/local`）：

```bash
docker build -f docker/Dockerfile -t spatial-viz:dev .
```

### 9.6 点云与图像的空间拼接逻辑

拼接分两层，共用同一套标定参数（外参 `x,y,z,yaw` 与相机内参 `f_px`、`width/height`），渲染端只做一次坐标变换：

**第一层：几何拼接（点云到 map 帧）**

1. 点云按契约存传感器局部坐标，先按外参旋转平移：`p_ego = R(yaw_sensor)·p_sensor + t_sensor`；
2. 再按自车位姿变换到地图：`p_map = R(yaw_ego)·p_ego + t_ego`；
3. x 前 / y 左 / z 上 转 Three.js（x, z, −y）。

**第二层：颜色拼接（图像给点云上色）**

对每个点 `p_map` 与每路相机（相机世界位姿 `c = t_ego + R(yaw_ego)·t_cam`，光轴 `yaw = yaw_ego + yaw_cam`）：

```text
depth = cos(yaw)·dx + sin(yaw)·dy              # 沿光轴深度
u = W/2 + f_px·( sin(yaw)·dx − cos(yaw)·dy )/depth
v = H/2 − f_px·( pz − cz )/depth
```

`u,v` 落在图像范围内且 `depth > 0.4 m` 视为该相机可见；多相机同时可见时，取视线与光轴夹角最小的一路（`depth / |p−c|` 最大）。采样得到 sRGB 像素后经查表转线性空间写入顶点色，未被任何相机覆盖的点用暗色保留几何。

**第三层：图像在三维中的摆放（可独立开关）**

每路相机图像以圆柱面（半径 6 m，方位 −60°~+60°，垂直范围由宽高比推出）贴在相机位姿上，作为空间参考；它与点云上色使用同一内外参，因此两者在空间上互相对齐。

**当前限制（真实数据接入时必须处理）**

- 无深度遮挡测试：被建筑挡住的目标点可能采样到背景像素，需结合深度图、语义分割或遮挡检测；
- 相机必须先去畸变（本 Demo 使用理想针孔合成图）；
- 多相机曝光/白平衡不一致时需做增益归一化，当前仅做固定增益；
- 逐 CPU 逐点投影，单帧约 5 万点 × 4 相机可接受；五路点云或更高帧率时应改为 GPU shader 或降低融合频率；
- 与 ROS 桥对接时，点云和图像须使用同一 `stamp` 与同一 TF 树，禁止在桥内做隐式二次变换。

### 9.7 仍未覆盖（保持原计划）

- ROS/WebSocket 桥、真实 PointCloud2 解码、TF 动态查询、Lanelet2/PCD 地图、真实相机去畸变与投影、Orin ARM64 实测。
- 本 Demo 为合成数据，不代表真实标定与传感器时间同步精度；真实数据到位后按第 2、3 节契约接入，不改渲染层。
