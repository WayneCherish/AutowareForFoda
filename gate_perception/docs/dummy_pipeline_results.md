# Dummy 数据集流水线验证结果

> 日期：2026-12-21  
> 目标：使用合成数据集打通"数据生成 → 模型训练 → ONNX 导出 → 检测验证"全流程，为后续真实数据采集和模型迭代奠定基线。

## 1. 实验配置

### 1.1 硬件环境
- **CPU**：Intel Core i5-1135G7 @ 2.40GHz（8 核，30GB RAM）
- **GPU**：无（纯 CPU 训练）
- **Python**：3.14.4
- **框架**：ultralytics 8.4.251, torch 2.16.0+cu132, onnx 1.24.0, onnxruntime 1.32.0

### 1.2 数据集
- **生成器**：`training/generate_dummy_dataset.py`
- **类别**：4 类（`gate_left_open`, `gate_left_closed`, `gate_right_open`, `gate_right_closed`）
- **样本数**：120 张（每类 30 张，train 96 / val 24，80/20 分割）
- **分辨率**：640×480
- **特征**：
  - 左闸机（L 标记，蓝底）/ 右闸机（R 标记，橙底）
  - 开启状态：绿色竖杆（↑）
  - 关闭状态：红色横杆（—）
  - 位置、大小、背景渐变随机变化

### 1.3 模型
- **基础模型**：YOLOv11n（预训练权重 `/tmp/yolo11n.pt`，2.6M 参数，6.4 GFLOPs）
- **输入**：640×640 RGB，归一化 [0,1]
- **输出**：`[1, 8, 8400]`（4 box coords + 4 class scores × 8400 anchors）

## 2. 训练过程

### 2.1 训练命令
```bash
python3 -c "
from ultralytics import YOLO
model = YOLO('/tmp/yolo11n.pt')
results = model.train(
    data='/tmp/gate_dummy_dataset/gate.yaml',
    epochs=20, imgsz=640, batch=8, device='cpu',
    project='/tmp/gate_training', name='dummy_v3', workers=0
)
print('mAP50:', results.box.map50)
print('mAP50-95:', results.box.map)
"
```

### 2.2 训练曲线（关键指标）
| Epoch | mAP50 | mAP50-95 | Precision | Recall |
|-------|-------|----------|-----------|--------|
| 1     | 0.027 | 0.012    | 0.175     | 0.333  |
| 5     | 0.688 | 0.638    | 0.497     | 0.838  |
| 10    | 0.958 | 0.923    | 0.956     | 0.917  |
| 12    | 1.000 | 0.973    | 0.974     | 1.000  |
| 20    | 1.000 | 0.977    | 0.972     | 1.000  |

**最终指标**：
- **mAP50 = 1.000**（所有类别的 AP@IoU=0.5 均达到 1.0）
- **mAP50-95 = 0.977**
- **Per-class mAP50**：
  - `gate_left_open`: 1.000
  - `gate_left_closed`: 1.000
  - `gate_right_open`: 1.000
  - `gate_right_closed`: 1.000

**训练时间**：约 8 分钟（CPU，20 epochs）  
**推理速度**（CPU，640×640）：0.6ms 预处理 + 32ms 推理 + 9ms 后处理 ≈ 42ms/帧

### 2.3 模型产物
- **PyTorch**：`/tmp/gate_training/dummy_v3/weights/best.pt`（5.5 MB）
- **ONNX**：`/tmp/gate_training/dummy_v3/weights/best.onnx`（10.2 MB）
  - 输入：`images [1, 3, 640, 640] tensor(float)`
  - 输出：`(1, 8, 8400)`
  - Opset：12，已用 onnxslim 简化

## 3. 检测验证

### 3.1 单张图片验证（每类 1 张 val 图）
| 类别 | 图片 | PT 检测 | ONNX 检测 | 一致性 |
|------|------|---------|-----------|--------|
| gate_left_open | gate_0024.jpg | ✓ conf=0.96 | ✓ conf=0.96 | ✓ |
| gate_left_closed | gate_0054.jpg | ✓ conf=0.97 | ✓ conf=0.97 | ✓ |
| gate_right_open | gate_0084.jpg | ✓ conf=0.98 | ✓ conf=0.98 | ✓ |
| gate_right_closed | gate_0114.jpg | ✓ conf=0.98 | ✓ conf=0.99 | ✓ |

**结论**：4 类全部正确分类，置信度 ≥ 0.96，PT 与 ONNX 结果一致。

### 3.2 端到端流水线测试（状态机验证）
测试场景：模拟车辆接近闸机的视频流，连续帧喂入检测结果，验证状态机逻辑。

**测试用例 1**：连续检测 `gate_left_open`，应确认放行
- 输入：20 帧（混合 left/right open/closed）
- 结果：帧 3 确认放行 `left`，帧 15 确认放行 `right`
- 验证：连续 3 帧一致才翻转状态 ✓

**测试用例 2**：低置信度帧不应触发放行
- 输入：5 帧，全部 conf=0.5 < min_confidence=0.8
- 结果：0 次放行 ✓

**测试用例 3**：确认过程中被其他状态打断，应重新计数
- 输入序列：`open, open, closed, open, open, open`（conf=0.9）
- 结果：帧 5 放行（连续 3 个 `open`），中间 `closed` 打断后重新计数 ✓

**所有测试通过**。

### 3.3 可视化输出
- **单图检测**：`/tmp/gate_inference_test_v3/PT_gate_*.jpg`、`ONNX_gate_*.jpg`
- **总览图**：`/tmp/gate_inference_test_v3/overview_final.jpg`（4 类 × PT/ONNX 对比）

## 4. 关键发现

### 4.1 数据生成器迭代
- **v1 问题**：左右闸机视觉特征过于相似（仅横杆位置差异），模型难以区分
- **v2 改进**：增加 L/R 字母标记、左蓝右橙配色，模型可分性显著提升
- **v3 结果**：mAP50 从 0.689（v2, 8 epochs）→ 1.000（v3, 20 epochs）

### 4.2 类别数与输出形状
- 4 类模型输出 `[1, 8, 8400]`：4 box + 4 class scores
- C++ TensorRT 节点需从引擎实际输出维度动态读取 `num_classes` 和 `num_anchors`，避免硬编码
- 类别名约定：`gate_<pos>_<state>`（如 `gate_left_open`），状态机按 `pos` 分组

### 4.3 部署路径
1. **Orin 实车**：ONNX → TensorRT engine（`trtexec --onnx=best.onnx`）
2. **C++ 推理**：`gate_detector_trt_node.cpp` 加载 `.engine` 文件，订阅 `/gate/perception/image_in`，发布 `/gate/open`
3. **集成点**：`rtk_waypoint_follower` 在 `gate_wait` 航点阻塞，等待 `/gate/open` 信号

## 5. 后续工作

### 5.1 真实数据采集
- **场景**：封闭园区闸机（左/右、开/关）
- **设备**：前视摄像头（1080p@30fps）、RTK 定位
- **标注**：CVAT / Label Studio，导出 YOLO 格式
- **数据量**：每类 ≥ 200 张（覆盖不同光照、角度、距离）

### 5.2 模型优化
- **数据增强**：随机亮度、对比度、运动模糊、遮挡模拟
- **模型压缩**：INT8 量化（TensorRT）、剪枝
- **多尺度训练**：imgsz=416/640/1280 随机切换

### 5.3 集成测试
- **仿真环境**：在 `aw_dev` 容器内回放 MCAP 数据，验证节点联动
- **实车测试**：Orin 部署，低速场景（≤ 5 km/h）验证检测延迟、状态机稳定性
- **回归测试**：建立 golden trace，每次模型更新后对比检测结果

## 6. 复现命令

```bash
# 1. 生成数据集
/tmp/gate_test_venv/bin/python3 \
  /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/training/generate_dummy_dataset.py \
  --output /tmp/gate_dummy_dataset

# 2. 训练（CPU，约 8 分钟）
/tmp/gate_test_venv/bin/python3 -c "
from ultralytics import YOLO
YOLO('/tmp/yolo11n.pt').train(
    data='/tmp/gate_dummy_dataset/gate.yaml',
    epochs=20, imgsz=640, batch=8, device='cpu',
    project='/tmp/gate_training', name='dummy_v3', workers=0
)
"

# 3. 导出 ONNX
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/training
/tmp/gate_test_venv/bin/python3 export_onnx.py \
  --weights /tmp/gate_training/dummy_v3/weights/best.pt

# 4. 验证检测（见 /tmp/verify_v3.py）
/tmp/gate_test_venv/bin/python3 /tmp/verify_v3.py

# 5. 状态机测试（见 /tmp/test_pipeline.py）
/tmp/gate_test_venv/bin/python3 /tmp/test_pipeline.py
```

## 7. 总结

使用合成数据集成功打通了"数据生成 → 训练 → 导出 → 检测 → 状态机"全流程，验证了：

1. **数据生成器可用**：L/R 标记 + 配色区分有效，模型可学到 4 类
2. **训练流程正确**：20 epochs 达到 mAP50=1.0（合成数据较简单，真实数据需更多 epochs）
3. **ONNX 导出一致**：PT 与 ONNX 推理结果完全一致，可安全用于 TensorRT 部署
4. **状态机逻辑正确**：连续确认、低置信度过滤、中断重计数均符合预期

**下一步**：采集真实闸机数据，重复上述流程，迭代模型直至满足实车部署需求。
