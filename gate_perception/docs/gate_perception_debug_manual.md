# 闸机感知模块调试手册（闭环验证版）

> 日期：2026-12-21  
> 目标：提供命令行级别的调试步骤，区分宿主机和容器，给出测试方案和预期结果。  
> 命令标记：🖥 宿主机执行；🐳 在容器内执行；🚗 Orin 实车执行。  
> **需要特殊反馈的地方用 ⚠️ 重点标注。**

---

## 0. 环境检查

### 0.1 宿主机环境

🖥 宿主机：

```bash
# 检查 Python 虚拟环境
ls -la /tmp/gate_test_venv/bin/python3
# 期望：存在

# 检查关键依赖
/tmp/gate_test_venv/bin/python3 -c "
import ultralytics, torch, onnxruntime, cv2, numpy
print('ultralytics:', ultralytics.__version__)
print('torch:', torch.__version__)
print('onnxruntime:', onnxruntime.__version__)
print('opencv:', cv2.__version__)
"
# 期望输出：
# ultralytics: 8.4.251
# torch: 2.16.0+cu132
# onnxruntime: 1.32.0
# opencv: 4.x.x

# 检查 GPU（可选，CPU 也能训练）
/tmp/gate_test_venv/bin/python3 -c "import torch; print('CUDA available:', torch.cuda.is_available())"
# 期望：False（CPU）或 True（GPU）
```

**验收标准**：所有依赖版本正确，GPU 状态符合预期。

### 0.2 容器环境

🐳 `aw_dev` 容器：

```bash
# 检查容器状态
docker ps --filter name=aw_dev --format '{{.Names}}\t{{.Status}}'
# 期望：aw_dev  Up X days

# 检查 ROS2 环境
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
echo "ROS_DISTRO=$ROS_DISTRO"
'
# 期望：ROS_DISTRO=jazzy

# 检查 gate_perception 包
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash 2>/dev/null || true
ros2 pkg list | grep gate_perception
'
# 期望：gate_perception

# 检查 cv_bridge
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
export PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages:$PYTHONPATH
python3 -c "import cv_bridge; print(\"cv_bridge OK\")"
'
# 期望：cv_bridge OK

# ⚠️ 检查 ultralytics（容器内可能缺失）
docker exec aw_dev bash -lc '
python3 -c "import ultralytics; print(ultralytics.__version__)" 2>&1
'
# 期望：8.4.x 或 ModuleNotFoundError
# ⚠️ 如果缺失，见 §7.1 解决方案
```

**验收标准**：ROS2 环境正确，gate_perception 包可见，cv_bridge 可用。ultralytics 可选（缺失时需在宿主机完成推理验证）。

---

## 1. 数据生成与验证

### 1.1 生成 dummy 数据集

🖥 宿主机：

```bash
# 生成合成数据集
/tmp/gate_test_venv/bin/python3 \
  /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/training/generate_dummy_dataset.py \
  --output /tmp/gate_dummy_dataset

# 期望输出：
# 生成 dummy 数据集：120 张图像（80% 训练）
# 输出目录：/tmp/gate_dummy_dataset
#   gate_left_open: 24 train + 6 val
#   gate_left_closed: 24 train + 6 val
#   gate_right_open: 24 train + 6 val
#   gate_right_closed: 24 train + 6 val
```

**验收标准**：生成 120 张图像，4 类各 30 张，train/val 分割 80/20。

### 1.2 验证数据集质量

🖥 宿主机：

```bash
# 检查类别分布
cd /tmp/gate_dummy_dataset
echo "=== train ==="
for f in labels/train/*.txt; do awk '{print $1}' "$f"; done | sort | uniq -c
echo "=== val ==="
for f in labels/val/*.txt; do awk '{print $1}' "$f"; done | sort | uniq -c

# 期望输出：
# === train ===
#      24 0
#      24 1
#      24 2
#      24 3
# === val ===
#       6 0
#       6 1
#       6 2
#       6 3

# 检查图像分辨率
/tmp/gate_test_venv/bin/python3 -c "
import cv2
img = cv2.imread('/tmp/gate_dummy_dataset/images/train/gate_0000.jpg')
print(f'图像尺寸: {img.shape}')  # 期望 (480, 640, 3)
"

# 检查标签格式
head -3 /tmp/gate_dummy_dataset/labels/train/gate_0000.txt
# 期望：0 0.xxxxxx 0.yyyyyy 0.zzzzzz 0.wwwwww（YOLO 格式：class cx cy w h，归一化）
```

**验收标准**：类别分布正确（每类 24/6），图像 640×480，标签格式正确。

### 1.3 查看数据集预览（可选）

🖥 宿主机：

```bash
# 生成预览网格图
/tmp/gate_test_venv/bin/python3 -c "
import cv2
import numpy as np
from pathlib import Path

img_dir = Path('/tmp/gate_dummy_dataset/images/train')
images = sorted(img_dir.glob('*.jpg'))[:16]  # 取前 16 张
tiles = []
for img_path in images:
    img = cv2.imread(str(img_path))
    img = cv2.resize(img, (160, 120))
    tiles.append(img)

# 4x4 网格
grid = np.vstack([np.hstack(tiles[i*4:(i+1)*4]) for i in range(4)])
cv2.imwrite('/tmp/gate_dataset_preview.jpg', grid)
print('预览图: /tmp/gate_dataset_preview.jpg')
"

# 查看（如果宿主机有 GUI）
eog /tmp/gate_dataset_preview.jpg 2>/dev/null || echo "用文件管理器打开 /tmp/gate_dataset_preview.jpg"
```

**验收标准**：预览图中可见 L/R 标记、蓝/橙配色、绿/红横杆。

---

## 2. 模型训练

### 2.1 训练模型（CPU）

🖥 宿主机：

```bash
# 训练（CPU，约 8 分钟）
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/training
/tmp/gate_test_venv/bin/python3 -c "
from ultralytics import YOLO
model = YOLO('/tmp/yolo11n.pt')  # 预训练权重
results = model.train(
    data='/tmp/gate_dummy_dataset/gate.yaml',
    epochs=20,
    imgsz=640,
    batch=8,
    device='cpu',
    project='/tmp/gate_training',
    name='dummy_v3',
    workers=0,
    verbose=False
)
print('=== 训练完成 ===')
print('mAP50:', results.box.map50)
print('mAP50-95:', results.box.map)
"
```

**期望输出**（最后几行）：

```
=== 训练完成 ===
mAP50: 1.0
mAP50-95: 0.976980198019802
```

**验收标准**：
- mAP50 ≥ 0.95（合成数据较简单，应接近 1.0）
- mAP50-95 ≥ 0.90
- 训练时间 < 15 分钟（CPU）

⚠️ **如果 mAP50 < 0.9**：
- 检查数据集类别分布是否正确（§1.2）
- 增加 epochs（如 30）
- 检查图像是否清晰（L/R 标记是否可见）

### 2.2 查看训练曲线（可选）

🖥 宿主机：

```bash
# 查看结果文件
ls -la /tmp/gate_training/dummy_v3/
# 期望：
# weights/best.pt
# weights/last.pt
# results.csv
# results.png

# 查看最终指标
tail -5 /tmp/gate_training/dummy_v3/results.csv
```

**验收标准**：results.csv 存在，最后一行 mAP50_5 列接近 1.0。

---

## 3. ONNX 导出与验证

### 3.1 导出 ONNX

🖥 宿主机：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/training
/tmp/gate_test_venv/bin/python3 export_onnx.py \
  --weights /tmp/gate_training/dummy_v3/weights/best.pt

# 期望输出：
# ONNX 导出完成: /tmp/gate_training/dummy_v3/weights/best.onnx
# ONNX 输入: images [1, 3, 640, 640] tensor(float)
# ONNX 输出 shapes: [(1, 8, 8400)]
```

**验收标准**：
- ONNX 文件存在（约 10 MB）
- 输入形状 `[1, 3, 640, 640]`
- 输出形状 `[1, 8, 8400]`（4 box + 4 class scores × 8400 anchors）

### 3.2 验证 ONNX 推理

🖥 宿主机：

```bash
# 纯 ONNX 推理测试（不依赖 ultralytics）
/tmp/gate_test_venv/bin/python3 \
  /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/tests/test_onnx_inference.py

# 期望输出：
# 加载 ONNX: /tmp/gate_training/dummy_v3/weights/best.onnx
#   输入: images [1, 3, 640, 640]
#   输出: output0 [1, 8, 8400]
# 
# 读取图片: /tmp/gate_dummy_dataset/images/val/gate_0024.jpg, shape=(480, 640, 3)
#   预处理后: (1, 3, 640, 640), dtype=float32, range=[0.000, 1.000]
# 
# 推理完成，输出 shape: (1, 8, 8400)
# 
# 检测结果:
#   类别: gate_left_open (id=0)
#   置信度: 0.989
#   边界框: (166.0, 301.9, 255.6, 432.1)
# 
# 可视化: /tmp/onnx_test_result.jpg
# 
# ✓ ONNX 推理测试完成
```

**验收标准**：
- 推理成功，输出形状 `[1, 8, 8400]`
- 检测类别正确（`gate_left_open`）
- 置信度 ≥ 0.9
- 可视化图片生成

⚠️ **如果推理失败**：
- 检查 onnxruntime 是否安装：`/tmp/gate_test_venv/bin/python3 -c "import onnxruntime"`
- 检查 ONNX 文件是否存在：`ls -la /tmp/gate_training/dummy_v3/weights/best.onnx`

---

## 4. 检测验证

### 4.1 验证 4 类检测（PT vs ONNX 一致性）

🖥 宿主机：

```bash
/tmp/gate_test_venv/bin/python3 \
  /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/tests/verify_detection.py

# 期望输出：
# === 4类检测验证（每类1张val图）===
# 
# ✓ gate_left_open (gate_0024.jpg)
#   PT:   ['gate_left_open']
#   ONNX: ['gate_left_open']
# 
# ✓ gate_left_closed (gate_0054.jpg)
#   PT:   ['gate_left_closed']
#   ONNX: ['gate_left_closed']
# 
# ✓ gate_right_open (gate_0084.jpg)
#   PT:   ['gate_right_open']
#   ONNX: ['gate_right_open']
# 
# ✓ gate_right_closed (gate_0114.jpg)
#   PT:   ['gate_right_closed']
#   ONNX: ['gate_right_closed']
# 
# === 总结 ===
# 分类正确率: 全部正确
# 总览图: /tmp/gate_inference_test_v3/overview_final.jpg
```

**验收标准**：
- 4 类全部正确分类（✓）
- PT 与 ONNX 检测结果一致
- 置信度 ≥ 0.95

⚠️ **如果分类错误**：
- 检查训练是否充分（mAP50 是否 ≥ 0.95）
- 检查数据集 L/R 标记是否清晰
- 增加训练 epochs

### 4.2 查看检测可视化

🖥 宿主机：

```bash
# 查看总览图
eog /tmp/gate_inference_test_v3/overview_final.jpg 2>/dev/null || \
  echo "用文件管理器打开 /tmp/gate_inference_test_v3/overview_final.jpg"

# 期望：4 行（每类一行），每行 2 张图（左 PT，右 ONNX）
# 每张图应有准确的检测框和类别标签
```

**验收标准**：检测框准确定位闸机，类别标签正确，PT/ONNX 结果一致。

---

## 5. 状态机测试

### 5.1 端到端流水线测试

🖥 宿主机：

```bash
/tmp/gate_test_venv/bin/python3 \
  /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/tests/test_state_machine.py

# 期望输出：
# ============================================================
# 测试 1：连续检测到 gate_left_open，应确认放行 left
# ============================================================
#   帧 3: 确认放行 left
#   帧 15: 确认放行 right
# 
# 总检测帧数: 20
# 放行事件: [(3, 'left'), (15, 'right')]
# ✓ 测试 1 通过
# 
# ============================================================
# 测试 2：低置信度帧不应触发放行
# ============================================================
# 低置信度帧放行次数: 0
# ✓ 测试 2 通过
# 
# ============================================================
# 测试 3：确认过程中被其他状态打断，应重新计数
# ============================================================
#   帧 0: 输入 open, 状态 unknown, 候选 open(1)
#   帧 1: 输入 open, 状态 unknown, 候选 open(2)
#   帧 2: 输入 closed, 状态 unknown, 候选 closed(1)
#   帧 3: 输入 open, 状态 unknown, 候选 open(1)
#   帧 4: 输入 open, 状态 unknown, 候选 open(2)
#   帧 5: 输入 open, 状态 open, 候选 unknown(0)
# 
# 放行事件: [5]
# ✓ 测试 3 通过
# 
# ============================================================
# 所有测试通过，端到端流水线验证完成
# ============================================================
```

**验收标准**：
- 测试 1：连续 3 帧一致后放行
- 测试 2：低置信度（< 0.8）不放行
- 测试 3：中断后重新计数

⚠️ **如果测试失败**：
- 检查 `confirm_frames` 参数（默认 5，测试用 3）
- 检查 `min_confidence` 参数（默认 0.5，测试用 0.4）

---

## 6. 容器内节点接线测试

### 6.1 检查节点可执行文件

🐳 `aw_dev` 容器：

```bash
docker exec aw_dev bash -lc '
ls -la /home/aw/ws/autoware/install/gate_perception/lib/gate_perception/
'
# 期望：
# gate_detector_node.py -> /home/aw/ws/autoware/src/local-rtk/gate_perception/scripts/gate_detector_node.py
```

**验收标准**：节点文件存在，符号链接正确。

### 6.2 测试节点启动（dry-run）

🐳 `aw_dev` 容器：

```bash
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 创建测试参数文件
cat > /tmp/test_gate_params.yaml << EOF
gate_detector:
  ros__parameters:
    model_path: "/nonexistent/model.pt"
    image_topic: /gate/perception/image_in
    gate_open_topic: /gate/open
    confirm_frames: 5
    min_confidence: 0.5
    class_names: [gate_left_open, gate_left_closed, gate_right_open, gate_right_closed]
EOF

# 尝试启动节点（期望因模型不存在或 ultralytics 缺失而报错）
timeout 3 ros2 run gate_perception gate_detector_node.py \
  --ros-args --params-file /tmp/test_gate_params.yaml 2>&1 | head -10
'
```

**期望输出**（两种情况之一）：

**情况 A**（ultralytics 缺失）：

```
[FATAL] [gate_detector]: ultralytics 未安装：pip install ultralytics（见 docs）
```

**情况 B**（ultralytics 存在，模型不存在）：

```
[FATAL] [gate_detector]: model_path 未配置：指向训练产出的 .pt/.onnx 模型
```

**验收标准**：节点能启动并解析参数，但因模型不存在或依赖缺失而退出（证明参数解析正确）。

⚠️ **如果节点无法启动**：
- 检查 ROS2 环境：`source /opt/ros/jazzy/setup.bash`
- 检查 gate_perception 是否编译：`ros2 pkg list | grep gate_perception`
- 检查参数文件格式：YAML 缩进正确

### 6.3 检查话题列表

🐳 `aw_dev` 容器：

```bash
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
timeout 3 ros2 topic list 2>&1 | head -10
'
# 期望输出（无节点运行时）：
# /parameter_events
# /rosout
```

**验收标准**：ROS2 环境正常，能列出话题。

---

## 7. 故障排查

### 7.1 ⚠️ 容器内缺 ultralytics（关键）

**症状**：

```
ModuleNotFoundError: No module named 'ultralytics'
```

**影响**：
- 无法在容器内运行 `gate_detector_node.py`
- 无法验证 ROS2 节点 + 模型推理的完整联动

**解决方案**：

**方案 A**：容器内安装（需要网络）

```bash
docker exec aw_dev /opt/autoware-venv/bin/pip install ultralytics onnxruntime
```

**方案 B**：离线安装（下载 wheel 后拷贝）

```bash
# 🖥 宿主机下载
/tmp/gate_test_venv/bin/pip download ultralytics onnxruntime -d /tmp/wheels/

# 拷贝到容器
docker cp /tmp/wheels/ aw_dev:/tmp/wheels/

# 🐳 容器内安装
docker exec aw_dev /opt/autoware-venv/bin/pip install /tmp/wheels/*.whl
```

**方案 C**：分层验证（推荐）

- **宿主机**：完成数据生成、训练、导出、推理验证（已验证）
- **容器**：验证 ROS2 节点接线、话题订阅/发布、参数解析（已验证）
- **Orin 实车**：ONNX → TensorRT engine，C++ 节点加载推理（待实车测试）

**当前状态**：采用方案 C，宿主机完成所有推理验证，容器内只验证接线。

### 7.2 模型加载失败

**症状**：

```
[FATAL] model_path 未配置
```

**解决**：

```bash
# 检查模型文件是否存在
ls -la /tmp/gate_training/dummy_v3/weights/best.pt

# 检查 launch 参数
ros2 launch gate_perception gate_perception.launch.py \
  model_path:=/tmp/gate_training/dummy_v3/weights/best.pt
```

### 7.3 检测不到闸机

**症状**：状态话题显示 `state: unknown`。

**解决**：

```bash
# 检查图像话题是否有数据
ros2 topic hz /gate/perception/image_in

# 降低置信度阈值
ros2 launch gate_perception gate_perception.launch.py \
  model_path:=/path/to/best.pt \
  min_confidence:=0.3

# 检查模型是否针对当前场景训练
# （用实际摄像头视角的数据重新训练）
```

### 7.4 误放行

**症状**：闸机关闭时仍发布 `/gate/open`。

**解决**：

```bash
# 增加确认帧数
ros2 launch gate_perception gate_perception.launch.py \
  confirm_frames:=10

# 提高置信度阈值
ros2 launch gate_perception gate_perception.launch.py \
  min_confidence:=0.7
```

### 7.5 ONNX 推理失败

**症状**：

```
onnxruntime.capi.onnxruntime_pybind11_state.Fail: [ONNXRuntimeError] ...
```

**解决**：

```bash
# 检查 ONNX 文件
ls -la /tmp/gate_training/dummy_v3/weights/best.onnx

# 重新导出
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/training
/tmp/gate_test_venv/bin/python3 export_onnx.py \
  --weights /tmp/gate_training/dummy_v3/weights/best.pt

# 检查 onnxruntime 版本
/tmp/gate_test_venv/bin/python3 -c "import onnxruntime; print(onnxruntime.__version__)"
```

---

## 8. 完整闭环验证清单

- [x] 数据生成脚本可用（§1.1）
- [x] 数据集质量检查通过（§1.2）
- [x] 训练流程正确，mAP50 ≥ 0.95（§2.1）
- [x] ONNX 导出成功（§3.1）
- [x] ONNX 推理验证通过（§3.2）
- [x] 4 类检测验证通过（§4.1）
- [x] 状态机测试通过（§5.1）
- [x] 容器内节点接线正确（§6.1-6.3）
- [ ] 容器内模型推理（缺 ultralytics，见 §7.1）
- [ ] Orin TensorRT 推理（待实车）
- [ ] 真实数据训练（待采集）

---

## 9. 快速参考命令

### 9.1 一键运行所有测试

🖥 宿主机：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception

# 运行所有测试脚本
/tmp/gate_test_venv/bin/python3 tests/check_node_syntax.py
/tmp/gate_test_venv/bin/python3 tests/check_cpp_node.py
/tmp/gate_test_venv/bin/python3 tests/test_onnx_inference.py
/tmp/gate_test_venv/bin/python3 tests/test_state_machine.py
/tmp/gate_test_venv/bin/python3 tests/verify_detection.py
```

### 9.2 环境变量配置

```bash
# 可选：自定义模型和数据集路径
export GATE_MODEL_DIR=/tmp/gate_training/dummy_v3
export GATE_DATASET_DIR=/tmp/gate_dummy_dataset

# 测试脚本会自动读取这些变量
/tmp/gate_test_venv/bin/python3 tests/verify_detection.py
```

### 9.3 查看模型产物

```bash
ls -lh /tmp/gate_training/dummy_v3/weights/
# 期望：
# best.pt    5.3M
# best.onnx  11M
```

---

## 10. 下一步

1. **采集真实数据**：封闭园区闸机，每类 ≥200 张，覆盖不同光照/角度/距离
2. **标注数据**：CVAT / Label Studio，导出 YOLO 格式
3. **重新训练**：用真实数据替代 dummy 数据集
4. **Orin 部署**：ONNX → TensorRT engine，C++ 节点加载推理
5. **集成测试**：在 `aw_dev` 容器回放 MCAP，验证 `/gate/perception/image_in` → `/gate/open` → `rtk_waypoint_follower` 联动

---

## 11. 参考文档

- [gate_perception_plan.md](gate_perception_plan.md)：技术方案与设计原理
- [dataset_guide.md](dataset_guide.md)：数据集制作与标注规范
- [dummy_pipeline_results.md](dummy_pipeline_results.md)：dummy 数据集流水线验证结果
- `docs/rtk_stage4_manual.md`：RTK 导航调试手册（闸机接口参考）

---

**文档版本**：v1.0  
**最后更新**：2026-12-21  
**维护者**：Wayne Chen

---

## 8. 容器内 ONNX 推理闭环（实测验证版）

> 日期：2026-12-21  
> 容器：`aw_dev`（`ghcr.io/autowarefoundation/autoware:universe-devel-jazzy`）  
> 容器 Python：`/opt/autoware-venv/bin/python3`（3.12.3）  
> 本章所有命令均在 🖥 宿主机执行，通过 `docker exec` 进入容器。

### 8.1 容器依赖安装（离线/镜像源）

⚠️ **关键约束**：
- 容器 venv 的 numpy 必须 < 2.0（cv_bridge 编译依赖 NumPy 1.x）
- 容器 venv 不能装 opencv-python 5.x（与系统 OpenCV 4.6 / cv_bridge 冲突）
- ultralytics 需要 torch，容器内网络通常无法下载；改用 ONNX Runtime 回退路径

**步骤 1：安装 onnxruntime（清华镜像）**

```bash
docker exec aw_dev /opt/autoware-venv/bin/pip install \
  -i https://pypi.tuna.tsinghua.edu.cn/simple \
  --trusted-host pypi.tuna.tsinghua.edu.cn \
  --timeout 60 \
  onnxruntime==1.20.1
```

**期望输出**：`Successfully installed onnxruntime-1.20.1 ...`

**步骤 2：降级 numpy（如果 pip 自动装了 2.x）**

```bash
docker exec aw_dev /opt/autoware-venv/bin/pip install \
  -i https://pypi.tuna.tsinghua.edu.cn/simple \
  --trusted-host pypi.tuna.tsinghua.edu.cn \
  'numpy<2.0'
```

**步骤 3：卸载 opencv-python（如果存在）**

```bash
docker exec aw_dev /opt/autoware-venv/bin/pip uninstall -y opencv-python 2>/dev/null || true
```

**步骤 4：验证依赖**

```bash
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
/opt/autoware-venv/bin/python3 -c "
import numpy; print(\"numpy\", numpy.__version__)
import cv2; print(\"cv2\", cv2.__version__)
from cv_bridge import CvBridge; print(\"cv_bridge OK\")
import onnxruntime as ort; print(\"ort\", ort.__version__)
try:
    from ultralytics import YOLO; print(\"ultralytics available\")
except ImportError:
    print(\"ultralytics not available (using ONNX fallback)\")
"
'
```

**期望输出**：
```
numpy 1.26.4
cv2 4.6.0
cv_bridge OK
ort 1.20.1
ultralytics not available (using ONNX fallback)
```

### 8.2 拷贝模型和测试数据到容器

```bash
# 拷贝 ONNX 模型
docker cp /tmp/gate_training/dummy_v3/weights/best.onnx aw_dev:/tmp/gate_best.onnx

# 拷贝 dummy 验证图片
docker cp /tmp/gate_dummy_dataset/images/val aw_dev:/tmp/gate_dummy_val

# 容器内整理目录
docker exec aw_dev bash -lc '
mkdir -p /tmp/gate_model/weights /tmp/gate_dataset/images/val
cp /tmp/gate_best.onnx /tmp/gate_model/weights/best.onnx
cp -a /tmp/gate_dummy_val/* /tmp/gate_dataset/images/val/
ls /tmp/gate_model/weights/best.onnx
ls /tmp/gate_dataset/images/val/ | head -5
'
```

### 8.3 容器内 ONNX 推理验证

```bash
docker exec aw_dev bash -lc '
GATE_MODEL_DIR=/tmp/gate_model \
GATE_DATASET_DIR=/tmp/gate_dataset \
/opt/autoware-venv/bin/python3 \
  /home/aw/ws/autoware/src/local-rtk/gate_perception/tests/test_onnx_inference.py
'
```

**期望输出**：
```
加载 ONNX: /tmp/gate_model/weights/best.onnx
  输入: images [1, 3, 640, 640]
  输出: output0 [1, 8, 8400]

读取图片: /tmp/gate_dataset/images/val/gate_0024.jpg, shape=(480, 640, 3)
  预处理后: (1, 3, 640, 640), dtype=float32, range=[0.000, 1.000]

推理完成，输出 shape: (1, 8, 8400)

检测结果:
  类别: gate_left_open (id=0)
  置信度: 0.989
  边界框: (166.0, 301.9, 255.6, 432.1)

可视化: /tmp/onnx_test_result.jpg

✓ ONNX 推理测试完成
```

### 8.4 容器内 ROS2 端到端闭环测试

**步骤 1：创建图像发布脚本**

```bash
cat > /tmp/gate_image_publisher.py <<'PY'
#!/usr/bin/env python3
import sys
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

img_path = sys.argv[1]
rate_hz = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
img = cv2.imread(img_path)
if img is None:
    raise SystemExit(f"cannot read image: {img_path}")
rclpy.init()
node = Node("gate_image_publisher")
pub = node.create_publisher(Image, "/gate/perception/image_in", 10)
bridge = CvBridge()
msg = bridge.cv2_to_imgmsg(img, encoding="bgr8")
timer = node.create_timer(1.0 / rate_hz, lambda: pub.publish(msg))
rclpy.spin(node)
PY
chmod +x /tmp/gate_image_publisher.py
docker cp /tmp/gate_image_publisher.py aw_dev:/tmp/gate_image_publisher.py
```

**步骤 2：启动节点 + 订阅者 + 发布器**

```bash
docker exec aw_dev bash -lc '
set -e
export ROS_DOMAIN_ID=142
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=""
source /opt/ros/jazzy/setup.bash

# 启动闸机感知节点（ONNX 回退路径）
/opt/autoware-venv/bin/python3 \
  /home/aw/ws/autoware/src/local-rtk/gate_perception/scripts/gate_detector_node.py \
  --ros-args \
  -p model_path:=/tmp/gate_model/weights/best.onnx \
  -p confirm_frames:=3 \
  -p min_confidence:=0.5 \
  -p "class_names:=[gate_left_open,gate_left_closed,gate_right_open,gate_right_closed]" \
  -p publish_debug_image:=false &
NODE_PID=$!
sleep 3

if ! kill -0 $NODE_PID 2>/dev/null; then
  echo "FAIL: node exited early"; exit 1
fi
echo "=== node alive PID=$NODE_PID ==="

# 先启动 echo 订阅者（后台）
timeout 20 ros2 topic echo /gate/open --once > /tmp/gate_open_result.txt 2>/dev/null &
ECHO_PID=$!
sleep 2

# 再启动图像发布器
/opt/autoware-venv/bin/python3 /tmp/gate_image_publisher.py \
  /tmp/gate_dataset/images/val/gate_0024.jpg 10 &
PUB_PID=$!

# 等待 echo 结果
wait $ECHO_PID 2>/dev/null || true
echo "=== /gate/open result ==="
cat /tmp/gate_open_result.txt 2>/dev/null || echo "(empty)"

echo "=== status ==="
timeout 3 ros2 topic echo /gate/perception/status --once 2>/dev/null || true

kill $PUB_PID $NODE_PID 2>/dev/null || true
wait $PUB_PID $NODE_PID 2>/dev/null || true
echo "=== done ==="
'
```

**期望输出**：
```
[WARN] [gate_detector]: ultralytics/torch 不可用，已切换到 onnxruntime ONNX 推理路径
[INFO] [gate_detector]: 模型加载完成: /tmp/gate_model/weights/best.onnx, classes={0: 'gate_left_open', 1: 'gate_left_closed', 2: 'gate_right_open', 3: 'gate_right_closed'}
[INFO] [gate_detector]: 闸机感知就绪: gates=['left', 'right'], confirm_frames=3, min_confidence=0.5
=== node alive PID=xxxxx ===
[INFO] [gate_detector]: 闸机确认开启，发布放行: left
=== /gate/open result ===
data: left
---
=== status ===
data: '{"ts": ..., "gates": {"left": {"gate_id": "left", "state": "open", ...}, "right": {...}}}'
---
=== done ===
```

**验收标准**：
- ✅ 节点启动成功，ONNX 回退路径生效
- ✅ 状态机正确解析 4 类：`gates=['left', 'right']`
- ✅ 连续 3 帧检测到 `gate_left_open` 后发布 `/gate/open`
- ✅ `/gate/open` 消息内容为 `data: left`
- ✅ 状态话题显示 `state: "open"`

⚠️ **注意事项**：
- 镜像发布器退出时的 `ExternalShutdownException` 是 kill 信号导致的正常退出
- 节点退出时的 `publisher's context is invalid` 也是 shutdown 时序问题，不影响功能
- 测试使用 `ROS_DOMAIN_ID=142` 避免与其他 ROS2 节点冲突

### 8.5 故障排查

**问题：cv_bridge 导入失败**
```
ImportError: numpy 1.x/2.x 不兼容
```
解决：`pip install 'numpy<2.0'`

**问题：cv_bridge KeyError: 16**
```
KeyError: 16  (OpenCV 5.x CV_8UC3=64 vs 4.x CV_8UC3=16)
```
解决：`pip uninstall -y opencv-python`（回退到系统 OpenCV 4.6）

**问题：ultralytics 导入失败但节点仍尝试使用**
```
ModuleNotFoundError: No module named 'torch'
```
解决：`pip uninstall -y ultralytics`（让节点走 ONNX 回退路径）

**问题：/gate/open 收不到消息**
```
TIMEOUT
```
原因：DDS 发现延迟，echo 订阅者晚于消息发布。
解决：先启动 echo 订阅者，再启动图像发布器（见 §8.4 步骤 2）。

---

## 9. 总结

| 环节 | 宿主机 | 容器（ONNX 回退） | Orin（TensorRT） |
|------|--------|-------------------|------------------|
| 数据生成 | ✅ | - | - |
| 模型训练 | ✅ | - | - |
| ONNX 导出 | ✅ | - | - |
| ONNX 推理验证 | ✅ | ✅ | - |
| ROS2 节点接线 | ✅ | ✅ | - |
| 端到端闭环 | ✅ | ✅ | 待实车 |
| TensorRT C++ | - | - | 待实车 |

**下一步**：
1. 在 Orin 上安装 TensorRT，编译 C++ 节点（`gate_detector_trt`）
2. 用实际摄像头数据重新训练模型（替换 dummy 数据）
3. 集成到 RTK 导航栈（`/gate/open` → `rtk_waypoint_follower` 放行逻辑）
