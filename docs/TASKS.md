# 任务交接与状态（TASKS.md）

> 本文件是跨电脑续接工作的唯一入口。每次会话结束前更新「进度 / 待办」，随代码一起提交。
> 新机器 clone 后，先让 AI 读本文件，再读 `docs/` 下对应设计文档。

## 当前目标

Autoware L4 数据采集与回放（不使用 rosbag）：

- 已完成：文件型数据集读取、无 RViz 三维空间可视化、点云-图像融合、前端工程化与协议脚手架；
- 进行中：接入 ROS 的 WebSocket 桥（`spatial_viz_bridge`，尚未创建）；
- 待验证：ARM64 Orin 上实际部署与性能。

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

## 待办

1. 创建 `spatial_viz_bridge`：订阅 PointCloud2 / 图像 / TF，编码 `protocol/` 定义的二进制帧，WebSocket 推送。
2. 前端增加 `WebSocketDatasetSource` 与 seek/订阅控制消息，复用现有渲染路径。
3. 五路点云同时开启时的性能评估（当前融合为逐点 CPU 计算）。
4. 真实相机去畸变与多相机曝光归一化。
5. Orin ARM64 镜像构建与浏览器实测。
6. CI 增加集成测试与 ARM64 job。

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
