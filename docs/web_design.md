# spatial_viz_web 设计与开发原理

面向维护者的前端说明。系统级架构、ROS 接入规划见 `autoware_spatial_visualization_architecture.md`；本文只讲 `spatial_viz_web` 内部如何组织、为什么这样设计。

---

## 1. 目标与边界

- 在浏览器里完成点云、地图、自车轨迹、感知目标、相机图像的三维展示，替代 RViz 的日常回放查看；
- 当前数据源是本地文件（`public/dataset`），但接口按“可替换数据源”设计，后续接 ROS WebSocket 桥不改渲染层；
- 不承担感知/规划计算，只做解码、坐标变换、渲染与交互；
- 目标运行环境包含嵌入式（Orin）上的远程浏览器访问，因此避免重依赖、避免逐帧重建场景。

## 2. 分层结构

```text
dataset/ 文件（manifest、帧索引、PCD、JPG）
        │
        ▼
dataset.js  DatasetSource      数据源抽象：加载清单、取帧数据、LRU 缓存
        │  pcd.js  parsePCD   二进制 PCD → Float32Array
        ▼
main.js 回放状态机            时钟、倍速、seek、UI 绑定、快捷键
        │
        ▼
scene.js SpatialView          Three.js 场景、图层、坐标变换、点云/图像融合
        │
        ▼
WebGL 画布                     Points / Line / Sprite / 半透明曲面

protocol.ts                  二进制帧与文本消息编解码（为 WebSocket 数据源准备）
```

依赖方向单向向下：渲染层不知道数据来自文件还是网络，只依赖 `DatasetSource` 的接口。

## 3. 模块职责

| 文件 | 关键接口 | 职责 |
|---|---|---|
| `src/main.js` | `setIndex()`、rAF `tick` | 回放时钟、交互事件、状态栏与图层列表 |
| `src/dataset.js` | `load()`、`frame(i)`、`egoAt()`、`objectsAt()`、`planningAt()`、`sensors(type)`、`pointcloud()`、`image()`、`pixels()` | 读取 manifest 与帧索引；按需加载数据并缓存；URL 附加版本参数 |
| `src/pcd.js` | `parsePCD(buffer)` | 解析 binary PCD 头、字段偏移、Float32 直读 |
| `src/scene.js` | `buildLayers()`、`setFrame()`、`setLayerVisible()`、`setColorMode()`、`_applyFusion()`、`visiblePoints()` | 建场景、逐帧更新、坐标变换、融合上色、清理与预取 |
| `src/protocol.ts` | `encodeFrame()`、`decodeFrame()`、`validateTextMessage()` | 36 字节二进制头 + JSON 元数据 + payload；文本控制消息校验 |
| `src/styles/app.css` | — | 布局与 HUD 样式 |

## 4. 数据契约

### 4.1 manifest 与帧索引

`manifest.json` 提供数据集元信息：名称、帧率、起始时间戳、`generated_at`（缓存版本）、传感器列表（类型、外参 `x/y/z/yaw_deg`、相机 `fov_deg/f_px`、颜色）。

`frames.json` 每帧给出各路点云文件、图像文件与点数；`ego.json`、`objects.json`、`planning.json` 以帧下标对齐。

### 4.2 文件布局

```text
dataset/
├── manifest.json
├── index/{frames,ego,objects,planning}.json
├── pointclouds/<sensor>/<frame:06d>.pcd
└── images/<camera>/<frame:06d>.jpg
```

### 4.3 坐标系与变换

- PCD / PointCloud2 一律为**传感器局部坐标**，x 前、y 左、z 上；
- 先按外参变换到自车：`p_ego = R(yaw_sensor)·p_sensor + t_sensor`；
- 再按位姿变换到地图：`p_map = R(yaw_ego)·p_ego + t_ego`；
- 转 Three.js 右手系：`(x, z, −y)`。

点云被重复变换（例如生成器写世界坐标、渲染端又变换一次）会表现为整体漂移或墙面剪切，这是必须遵守的硬契约。

### 4.4 图层 ID 契约

图层名统一带类型前缀：`lidar:<sensor>`、`cam:<camera>`，其余为 `ego-trail`、`ego-box`、`planning`、`objects`、`grid`。前端图层列表与后续桥接层的订阅名共用同一套 ID。

## 5. 一帧的生命周期

```text
播放/拖动
  → main.setIndex(target)         更新帧号、时间戳、滑块
  → scene.setFrame(target)
      token++                    作废仍在途的旧请求
      跳帧（|Δ|>1）? → _clearDynamic()   清空点云几何、图像纹理、目标框
      同步更新：自车位姿、轨迹、参考轨迹、目标框
      并发加载：5 路 PCD、4 路图像（融合模式再加像素）
      token 匹配才写入场景，否则丢弃
      预取下一帧
  → 状态栏显示可见点数
```

关键设计：

- **token 竞态控制**：快速拖动时只有最后一次请求能落地，避免旧帧覆盖新帧；
- **跳帧先清空**：异步加载期间不残留上一帧内容；顺序播放不清空，避免闪烁；
- **同步数据先行**：位姿、目标、轨迹来自 JSON，立即更新；点云、图像异步补齐；
- **图层开关单独记录**：清空后按用户选择恢复，不会把关闭的图层重新打开。

## 6. 渲染原理

| 元素 | 实现 | 说明 |
|---|---|---|
| 点云 | `THREE.Points` + `BufferGeometry` + 顶点色 | 每帧重建几何体并 `dispose()` 旧几何，避免显存泄漏 |
| 自车 | 线框 `BoxGeometry` + 历史轨迹 `Line` | 轨迹按历史帧累加，`drawRange` 控制长度 |
| 目标 | 线框盒 + `Sprite` 文字标签 | 按对象 ID 缓存，缺失目标隐藏而非删除 |
| 相机图像 | 圆柱面片 + `Texture` | 半径 6 m、方位 ±60°、不透明度可调，默认关闭 |
| 地面网格 | `GridHelper` | 提供尺度参考 |

### 6.1 点云配色

- 按高度：分段色标（蓝→青→黄→红），用顶点色写入；
- 按传感器：每路固定颜色；
- 图像融合（RGB）：见 6.2。

### 6.2 点云与图像融合

对每个 map 点与每路相机（光轴 `yaw = yaw_ego + yaw_cam`）：

```text
depth = cos(yaw)·dx + sin(yaw)·dy
u = W/2 + f_px·( sin(yaw)·dx − cos(yaw)·dy ) / depth
v = H/2 − f_px·( pz − cz ) / depth
```

- `depth > 0.4 m` 且 `u,v` 在图像内才可见；
- 多相机可见时取视线与光轴夹角最小者（`depth/|p−c|` 最大）；
- 像素 sRGB 经 256 项查表转线性空间，乘 1.35 增益后写入顶点色；
- 无相机覆盖的点保留暗色，维持几何轮廓。

局限：没有深度遮挡测试，被遮挡点可能采到背景像素；真实相机需先去畸变；逐点 CPU 计算在五路点云或高帧率下应改为 GPU shader 或 Web Worker。

## 7. 回放时钟

- `requestAnimationFrame` 累加 `dt·rate`，每满 `1/fps` 推进一步，末帧循环；
- `dt` 上限 0.5 s，避免切后台回来后大跳；
- 暂停、单步、拖动 slider、空格/方向键都走同一个 `setIndex`；
- 倍速只改变累加系数，不影响帧数据本身。

## 8. 缓存与性能

- 图像、点云、融合像素各自 LRU（像素缓存上限 12 张），避免长时间回放后内存膨胀；
- 预取下一帧，播放时命中缓存；
- 所有几何数据用 `Float32Array`，避免逐点对象分配；
- 帧切换只重建动态几何，场景、材质、标签复用；
- 实测：48 帧、约 4.85 万点/帧，宿主机本地 50–60 FPS；融合模式逐点投影约增加数毫秒。

## 9. 交互状态

- 图层开关：`layerState` 持久记录，清空/重建后恢复；
- 相机默认关闭：4 路 120° 曲面接近全包围，会遮挡点云；
- 跟随自车：相机目标随自车位姿平移，方向仍由 OrbitControls 控制；
- 点大小、图像不透明度可实时调整，不触发数据重载。

## 10. 迁移到 ROS WebSocket 数据源

保持 `scene.js` 不变，新增一个同接口的 `WebSocketDatasetSource`：

| 接口 | 文件源 | WebSocket 源 |
|---|---|---|
| `load()` | 读 manifest | 握手 + `subscribe`，等待首个 `status` |
| `egoAt/objectsAt/planningAt` | 读 JSON | 最近一帧的控制消息缓存 |
| `pointcloud/image/pixels` | fetch 文件 | 二进制帧 payload 解码 |
| 时间轴 | 本地帧索引 | 桥广播的帧序号 / 本地环形缓冲 |

配套策略：

- `protocol.ts` 解码二进制帧，按 `streamId` 分发；
- `replay_epoch` 作为缓存键：epoch 变化时清空 LRU 与当前帧；
- 背压：点云只保留最新帧，图像可丢帧；seek 发送控制消息，不等旧帧；
- 帧到达后调用同一个 `setFrame(index)`，渲染路径完全复用。

## 11. 构建与测试

```bash
npm ci
npm run typecheck   # tsc --noEmit，含 protocol.ts 严格类型
npm test            # vitest：协议编解码、版本、截断、文本消息校验
npm run build       # vite build → dist/
```

- Three.js 由 npm 锁定版本引入，不再手工 vendor；
- `protocol.test.ts` 使用 `protocol/fixtures` 中的双端共享样例；
- CI 中 C++ 与前端分两个 job，前端产物作为构建工件上传。

## 12. 已知限制与演进

| 限制 | 演进方向 |
|---|---|
| 无遮挡检测 | 深度图 / 语义分割 / 可见性缓冲 |
| 逐点 CPU 融合 | GPU shader、Worker、降低融合频率 |
| 图像未去畸变 | 标定参数 + 重映射纹理 |
| 仅 binary PCD | 增加 ascii、压缩 PCD、PointCloud2 直读 |
| 全量重建几何 | 增量更新、对象池 |
| 地图为占位 | Lanelet2/PCD 地图分块加载 |

## 13. 代码阅读路线

1. `main.js`：先看 `setIndex` 与 `tick`，理解帧如何推进；
2. `dataset.js`：看数据如何按帧取用与缓存；
3. `scene.js`：按 `setFrame → _updateCloud → _applyFusion` 顺序读；
4. `pcd.js`：需要改点云格式时再看；
5. `protocol.ts`：接 WebSocket 前再看。
