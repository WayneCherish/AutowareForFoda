# data-sample MCAP Foxglove 验证指南

**生成时间**：2026-12-15  
**MCAP 文件**：`/home/wayne/datasets/MultiLidar/mcap/data_sample.mcap` (328 MB)  
**验证工具**：Foxglove Studio 3.7.0（宿主机 `/usr/bin/foxglove-studio`）

---

## 一、MCAP 内容概览

**时间范围**：2026-11-17 07:28:09 ~ 07:28:39（30.3 秒）  
**消息总数**：4617 条  
**自车采样**：299 帧（约 10 Hz）  
**点云来源**：虚拟占位几何（原始 PCD 缺失，确定性生成，不代表真实场景）

### 通道清单（17 个 topic）

| Topic | 类型 | 消息数 | 说明 |
|-------|------|--------|------|
| `/sensing/lidar/{front,back,left,mid,right}/pointcloud` | PointCloud | 各 ~300 | 5 路雷达虚拟点云（XYZI, base_link 坐标系） |
| `/sensing/camera/{front,left,right,rear}/image` | CompressedImage | 各 ~300 | 4 路相机 JPEG 图像 |
| `/tf` | FrameTransforms | 299 | map → base_link TF |
| `/ego/trail` | SceneUpdate | 299 | 自车历史轨迹（LINE_STRIP） |
| `/localization/kinematic_state` | Odometry | 299 | 定位输出（pose + twist.linear.x=车速） |
| `/vehicle/status/velocity` | Odometry | 299 | 底盘轮速反馈 |
| `/planning/speed_cmd` | Odometry | 299 | 规划目标车速 |
| `/control/speed_target` | Odometry | 299 | 控制目标车速 |
| `/perception/object_recognition/objects` | SceneUpdate | 119 | 障碍物多边形 + 标签 |
| `/planning/trajectory` | SceneUpdate | 0 | 规划轨迹（本段数据为空） |

---

## 二、Foxglove Studio 打开步骤

### 2.1 启动 Foxglove Studio

**[Host]** 终端执行：
```bash
foxglove-studio &
```

等待 GUI 启动（约 3-5 秒）。

### 2.2 打开 MCAP 文件

1. 点击 **"Open a new data source"**
2. 选择 **"MCAP file"**
3. 浏览到 `/home/wayne/datasets/MultiLidar/mcap/data_sample.mcap`
4. 点击 **Open**

Foxglove 会加载所有 17 个 topic，左侧面板显示 topic 列表。

### 2.3 创建 3D 视图（点云 + 轨迹 + 障碍物）

1. 点击顶部 **"+ Add layout"** 或 **"3D"** 按钮
2. 在 3D 面板左侧的 **Query** 里勾选：
   - `/sensing/lidar/front/pointcloud`
   - `/sensing/lidar/back/pointcloud`
   - `/sensing/lidar/left/pointcloud`
   - `/sensing/lidar/mid/pointcloud`
   - `/sensing/lidar/right/pointcloud`
   - `/ego/trail`
   - `/perception/object_recognition/objects`
3. 在 **Panels** 里选择 **"3D"**
4. 调整视角：
   - 滚轮缩放
   - 鼠标左键拖拽旋转
   - 鼠标右键拖拽平移

**预期显示**：
- 5 路点云同屏显示（地面同心环 + 立方体轮廓，虚拟几何）
- 自车轨迹（青色 LINE_STRIP，从起点延伸到当前位置）
- 障碍物多边形（彩色填充 + 文字标签，显示 ID / 类型 / 速度）

### 2.4 创建图像视图（相机）

1. 点击 **"+ Add panel"** → **"Image"**
2. 在 **Topic** 下拉选择 `/sensing/camera/front/image`
3. 调整窗口大小，观察前方相机画面

**可重复添加 4 个图像面板**，分别选择 front / left / right / rear。

### 2.5 创建 TF 视图

1. 点击 **"+ Add panel"** → **"TF"**
2. 观察 TF 树：`map → base_link`

### 2.6 创建 Plot 视图（车速对比）

1. 点击 **"+ Add panel"** → **"Plot"**
2. 在 **Topics** 里勾选：
   - `/localization/kinematic_state`
   - `/vehicle/status/velocity`
   - `/planning/speed_cmd`
   - `/control/speed_target`
3. 在 **Y 轴字段** 选择 `twist.linear.x`（车速标量）
4. 观察 4 条车速曲线的时序对比

**预期显示**：
- 定位车速、底盘轮速、规划目标车速、控制目标车速随时间变化
- 可以看到规划→控制→实际响应的延迟与偏差

### 2.7 时间轴控制

底部工具栏：
- **播放按钮**：开始回放
- **暂停按钮**：暂停
- **拖动滑块**：跳转到指定时间
- **倍速按钮**（1x / 2x / 0.5x）：调整回放速度

---

## 三、验证要点清单

### 3.1 点云显示

- [ ] 5 路点云同屏显示，颜色按高度映射（或强度）
- [ ] 地面同心环可见（半径 3-45 米，10 圈）
- [ ] 立方体轮廓可见（车头前方 6 个，每个 12 条棱）
- [ ] 点云坐标系：x 前 / y 左 / z 上（base_link）

### 3.2 轨迹与障碍物

- [ ] 自车轨迹连续（青色 LINE_STRIP）
- [ ] 障碍物多边形填充（彩色）
- [ ] 障碍物文字标签显示（ID、类型、速度）
- [ ] 障碍物半秒内无更新会自动消失（lifetime=0.5s）

### 3.3 相机图像

- [ ] 4 路相机图像正确加载（front / left / right / rear）
- [ ] 图像时间戳与点云时间戳对齐（拖动时间轴时同步更新）

### 3.4 车速对比（核心验证）

- [ ] Plot 面板显示 4 条车速曲线
- [ ] 定位车速与底盘轮速基本一致（真实数据）
- [ ] 规划目标车速超前于实际车速（预见性）
- [ ] 控制目标车速介于规划与实际之间

**这是时间轴对比分析的核心场景**：通过 Plot 面板并排显示两种方法的输出（例如规划车速 vs 实际控制车速），观察延迟、超调、稳态误差。

### 3.5 TF 树

- [ ] TF 树显示 `map → base_link`
- [ ] 无断链或孤立坐标系

---

## 四、已知限制与注意事项

### 4.1 虚拟点云说明

**原始 PCD 缺失**，当前点云为确定性生成的虚拟几何：
- 地面同心环（10 圈，半径 3-45 米）
- 立方体轮廓（6 个，车头前方）
- 点数按对数缩放，最多 4000 点/帧

**不代表真实场景**，仅用于验证数据通路与 Foxglove 显示能力。

真实 PCD 到位后，用 `--lidar auto` 自动切换到真实点云：
```bash
python3 tools/datasample2mcap/convert.py <dataset_root> -o out.mcap --lidar auto
```

### 4.2 规划轨迹为空

`/planning/trajectory` topic 消息数为 0，原因：
- CSV 中 `planned_paths.csv` 的路径点列（start_x_m / mid_x_m / end_x_m）为空
- 转换器跳过几何为空的轨迹

不影响其他通道验证。

### 4.3 Foxglove Bridge 未使用

本验证直接用 MCAP 文件，**不经过 bridge**：
- Bridge 3.6.3 与 Studio 3.7.0 握手失败（已知问题）
- MCAP 文件方式已足够验证数据正确性

如需实时数据流（例如 ROS 2 回放节点 → Foxglove），需解决 bridge 握手问题。

---

## 五、问题反馈

验证后请反馈：
1. **点云是否显示正确**（5 路同屏、虚拟几何可见）
2. **轨迹与障碍物是否对齐**（地图坐标系一致）
3. **车速对比是否清晰**（4 条曲线可区分、时序关系合理）
4. **相机图像是否与点云时间同步**
5. **时间轴拖动是否流畅**（无明显卡顿或数据丢失）

如有显示异常或数据错误，请截图 + 说明具体 topic 与时间戳，我会排查转换器逻辑。

---

## 六、参考文档

- MCAP 规范：https://mcap.dev/spec
- Foxglove Studio 文档：https://foxglove.dev/docs/studio/
- data-sample 数据集结构：`/home/wayne/文档/Trae-CN/temp_20261128_01/data-sample/data-sample/manifest.yaml`
- 转换器源码：`/home/wayne/.cache/awtest/ws/autoware/src/local/tools/datasample2mcap/`

---

**验证完成后**：请在 `开发状态.md` 中记录验证结果，或直接反馈给我。
