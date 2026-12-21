# 闸机感知模块开发计划

> 目标：用前视摄像头自动识别闸机开关状态，替代人工点击 RViz 面板按钮放行。  
> 部署路径：Python 原型 → ONNX 导出 → C++ TensorRT（Orin）。  
> 安全原则：感知只加速确认，不替代人工兜底；状态翻转需连续多帧一致，防止单帧抖动误放行。

## 1. 现状与接口

### 1.1 现有闸机接口

`rtk_waypoint_follower` 订阅 `/gate/open`（`std_msgs/String`），收到 `"left"` 或 `"right"` 后将对应闸机加入 `opened_gates_` 集合，允许轨迹通过。

地图 YAML 中用 `type: gate_wait` + `gate_id: left|right` 定义闸机等待点：

```yaml
- id: gate_left_in
  type: gate_wait
  gate_id: left
  note: 场站大门左侧闸机（进入）
- id: gate_right_out
  type: gate_wait
  gate_id: right
  note: 场站大门右侧闸机（出门）
```

当前工作流：车辆接近闸机 → RViz 面板按钮变红 → 操作员点击 → 发布 `/gate/open` → 车辆继续。

### 1.2 新增感知节点职责

- 订阅前视摄像头图像（`/gate/perception/image_in` 或实车摄像头话题）。
- 检测闸机区域并分类开/关状态。
- 时序状态机：连续 N 帧一致才确认状态翻转。
- 确认开启后发布 `/gate/open`，与现有接口完全兼容。
- 发布调试信息（检测框可视化、状态 JSON）供 RViz/命令行验证。

## 2. 技术方案选型

### 2.1 方案对比

| 方案 | 思路 | 优势 | 劣势 | 适用场景 |
|------|------|------|------|----------|
| **A. 纯 YOLO 逐帧分类** | 每帧检测闸机并分类开/关 | 实现最简单，无时序依赖 | 单帧抖动、遮挡易误判 | 原型验证、数据极少时 |
| **B. YOLO 检测 + 状态机时序融合** | 检测闸机 → 跟踪 → 连续 N 帧一致才确认翻转 | 抗抖动、可解释、ONNX/TRT 友好 | 需少量数据训练 | **推荐：封闭场景、安全优先** |
| C. 端到端视频模型（LSTM/VideoMAE） | 视频流直接输入输出状态 | 时序能力强 | 数据需求大、ONNX 导出复杂、TRT 部署难 | 数据充足、追求极致精度 |
| D. 传统 CV（背景差分+形态学） | 利用闸机运动特征 | 无需训练 | 鲁棒性差、光照敏感 | 固定摄像头、极简场景 |

**选择 B**：闸机是结构固定的封闭场景设备，外观变化小；检测 + 状态机做"连续确认 + 迟滞"能直接满足安全要求（宁可多等几帧，不可误放行）；且检测模型导出 ONNX → TensorRT 是 Orin 上最成熟的路线。

### 2.2 模型与跟踪策略

- **检测模型**：YOLO11n 或 YOLOv8n（轻量、Orin 友好）。
- **类别设计**：
  - 推荐 4 类：`gate_left_open` / `gate_left_closed` / `gate_right_open` / `gate_right_closed`（区分左右闸机，与地图 `gate_id` 对齐）。
  - 简化 2 类：`gate_open` / `gate_closed`（单闸机或不区分位置）。
- **跟踪**：简单 IoU/质心跟踪即可，不需要 ByteTrack 这种重型多目标跟踪（闸机位置固定，不会频繁遮挡/交叉）。
- **状态机**：每个 `gate_id` 独立维护，连续 `confirm_frames`（默认 5）帧一致才翻转。

## 3. 数据与训练

### 3.1 数据需求

| 项目 | 推荐值 | 说明 |
|------|--------|------|
| 图像数量 | 每类 ≥ 300 张 | 4 类各 ≥ 200 张；2 类各 ≥ 300 张 |
| 分辨率 | ≥ 1280×720 | 训练时统一缩放到 640×640 |
| 场景覆盖 | 白天/夜晚/逆光/雨天 | 封闭场景环境相对固定，但需覆盖主要光照 |
| 视角 | 车载前视摄像头实际视角 | 与实车部署时一致 |
| 距离 | 5–30 m | 覆盖从接近到通过闸机的典型距离 |

详细采集与标注规范见 [dataset_guide.md](dataset_guide.md)。

### 3.2 训练流程

```bash
# 1. 准备数据集（见 dataset_guide.md）
# 2. 训练（宿主机 GPU 或云端）
cd gate_perception/training
python3 train_gate_yolo.py --data datasets/gate.yaml --epochs 80 --imgsz 640

# 3. 导出 ONNX
python3 export_onnx.py --weights runs/gate/weights/best.pt

# 4. 验证 ONNX 数值一致性（可选）
python3 -c "
import onnxruntime as ort
import numpy as np
sess = ort.InferenceSession('best.onnx')
dummy = np.random.randn(1, 3, 640, 640).astype(np.float32)
out = sess.run(None, {'images': dummy})
print('ONNX 输出 shape:', out[0].shape)
"
```

训练产出：`runs/gate/weights/best.pt` → 导出 `best.onnx`。

## 4. Python 原型节点

### 4.1 节点结构

```
gate_perception/
├── scripts/
│   └── gate_detector_node.py      # Python 原型（ultralytics）
├── src/
│   └── gate_detector_trt_node.cpp # C++ TensorRT 版本（Orin 部署）
├── launch/
│   └── gate_perception.launch.py
├── config/
│   └── gate_perception.param.yaml
└── training/
    ├── train_gate_yolo.py
    └── export_onnx.py
```

### 4.2 核心逻辑

1. **图像订阅**：`sensor_msgs/Image`，QoS `sensor_data`（best-effort，低延迟）。
2. **模型推理**：ultralytics YOLO `.predict()`，返回检测框 + 类别 + 置信度。
3. **类别解析**：`gate_left_open` → `(gate_id="left", state="open")`。
4. **状态机**：`GateState.observe(label, conf)` → 连续 `confirm_frames` 帧一致才翻转。
5. **发布放行**：确认 `open` 后发布 `/gate/open`，`data = gate_id`。
6. **调试输出**：
   - `/gate/perception/debug`（`sensor_msgs/Image`）：检测框叠加图。
   - `/gate/perception/status`（`std_msgs/String`）：1 Hz JSON 状态。

### 4.3 安全设计

- **低置信度帧不参与确认**：`conf < min_confidence` 的帧直接忽略，不打断已有候选。
- **连续确认**：状态翻转需连续 `confirm_frames`（默认 5）帧一致，防止单帧抖动。
- **候选打断**：若候选状态被反向帧打断，重新计数。
- **人工兜底**：感知失效时，操作员仍可通过 RViz 面板或命令行手动放行。

## 5. C++ TensorRT 部署（Orin）

### 5.1 编译条件

- 需要 TensorRT（`find_package(TensorRT)`）。
- 开发机无 TRT 时，CMakeLists 会自动跳过 C++ 节点，不影响 Python 原型编译。

### 5.2 Engine 构建

在 Orin 上：

```bash
# 1. 安装 TensorRT（JetPack 自带）
# 2. 用 trtexec 从 ONNX 构建 engine
/usr/src/tensorrt/bin/trtexec \
  --onnx=best.onnx \
  --saveEngine=gate_best.engine \
  --fp16 \
  --workspace=1024

# 3. 验证 engine
/usr/src/tensorrt/bin/trtexec \
  --loadEngine=gate_best.engine \
  --iterations=100
```

### 5.3 C++ 节点推理流程

1. **预处理**：resize 640×640 → BGR→RGB → /255 → CHW 布局。
2. **TRT 推理**：`enqueueV3()` 异步推理。
3. **后处理**：解码输出 `[1, 6, 8400]` → NMS → 检测框 + 类别。
4. **状态机**：与 Python 版一致，连续确认后才发布。

### 5.4 性能指标（预期）

| 指标 | Orin AGX | 说明 |
|------|----------|------|
| 推理延迟 | < 30 ms | YOLO11n + FP16 |
| 端到端延迟 | < 50 ms | 摄像头 → 检测 → 状态机 → 发布 |
| 帧率 | ≥ 20 FPS | 满足实时性要求 |

## 6. 集成与测试

### 6.1 Launch 集成

在 `rtk_nav.launch.xml` 中可选拉起感知节点：

```xml
<arg name="launch_gate_perception" default="false"/>
<arg name="gate_model_path" default=""/>
<arg name="gate_camera_topic" default="/gate/perception/image_in"/>

<group if="$(var launch_gate_perception)">
  <include file="$(find-pkg-share gate_perception)/launch/gate_perception.launch.py">
    <arg name="model_path" value="$(var gate_model_path)"/>
    <arg name="image_topic" value="$(var gate_camera_topic)"/>
  </include>
</group>
```

### 6.2 测试步骤

1. **离线测试**：用录制的视频/图片跑 Python 节点，验证检测精度。
2. **仿真测试**：在 `rtk_simulation` 中模拟摄像头话题，验证状态机和放行逻辑。
3. **实车测试**：
   - 先关闭自动放行，只记录感知状态，人工对比准确性。
   - 逐步放宽确认阈值（`confirm_frames` 从 10 降到 5）。
   - 最终启用自动放行，保留人工兜底。

### 6.3 验收标准

- 检测精度：开/关分类准确率 ≥ 95%（验证集）。
- 误放行率：0%（宁可多等，不可误放）。
- 响应时间：闸机开启后 ≤ 1 秒内确认并发布放行。
- 鲁棒性：遮挡、光照变化下不崩溃，可降级为人工模式。

## 7. 风险与对策

| 风险 | 影响 | 对策 |
|------|------|------|
| 数据不足导致精度低 | 误判率高 | 优先采集 ≥ 500 张/类；用预训练模型 fine-tune |
| 夜间/逆光效果差 | 漏检 | 采集时覆盖主要光照；训练时增强 HSV；部署时图像预处理 |
| 闸机样式特殊 | 泛化差 | 封闭场景样式固定，影响小；若非常规，考虑从头训练 |
| Orin 上 TRT 版本不匹配 | engine 加载失败 | 在目标 Orin 上构建 engine，不在开发机交叉编译 |
| 摄像头安装角度变化 | 检测框偏移 | 定期标定；训练时增强旋转/平移 |

## 8. 后续扩展

- **多闸机支持**：当前已支持 `left`/`right` 区分；若闸机数量更多，可扩展类别名。
- **时序跟踪**：若单帧检测不稳定，可加入简单跟踪（IoU 匹配）减少抖动。
- **半开状态**：若误判多，可增加 `gate_*_half_open` 类别或用时序状态机处理过渡态。
- **与点云融合**：若后续有激光雷达，可用 3D 框辅助确认闸机位置。

## 9. 参考文档

- [dataset_guide.md](dataset_guide.md)：数据集制作与标注规范。
- [gate_perception_manual.md](gate_perception_manual.md)：逐步调试手册（待编写）。
- `docs/rtk_stage4_manual.md`：RTK 导航阶段 4 调试手册（闸机接口参考）。
- `docs/keyboard_dev_tutorial.md`：键盘控速节点开发教程（节点结构参考）。
