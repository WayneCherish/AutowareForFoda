# 闸机感知模块逐步调试手册

> 日期：2026-12-21  
> 范围：仅 `src/local-rtk/gate_perception`。本手册用于从零开始训练、验证、部署闸机感知模块。  
> 命令标记：🖥 宿主机执行；🐳 在指定容器内执行；🚗 Orin 实车执行。

## 0. 前置条件

- 已编译 `rtk_demos`、`rtk_planner` 等基础包（见 `docs/rtk_stage4_manual.md`）。
- 已有前视摄像头数据（实车录制或仿真图像话题）。
- 可选：GPU 机器用于训练（宿主机或云端）；Orin 设备用于部署。

## 1. 环境准备

### 1.1 宿主机 Python 环境（训练用）

🖥 宿主机：

```bash
# 创建虚拟环境（避免污染系统 Python）
python3 -m venv ~/gate_perception_venv
source ~/gate_perception_venv/bin/activate

# 安装依赖
pip install --upgrade pip
pip install ultralytics onnx onnxruntime opencv-python

# 验证
python3 -c "from ultralytics import YOLO; print('ultralytics OK')"
python3 -c "import onnx; print('onnx OK')"
```

### 1.2 容器内 ROS2 环境（节点运行用）

🐳 `aw_dev` 容器：

```bash
# 确认 ROS2 环境
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 确认 cv_bridge 可用
python3 -c "from cv_bridge import CvBridge; print('cv_bridge OK')"
```

## 2. 数据准备

### 2.1 采集数据

🚗 实车或 🐳 仿真：

```bash
# 方案 A：录制实车摄像头（需要已启动摄像头驱动）
ros2 bag record /sensing/camera/front/image_raw --max-bag-duration 300

# 方案 B：用 ffmpeg 录制 USB 摄像头
ffmpeg -f v4l2 -video_size 1920x1080 -i /dev/video0 -t 300 gate_raw.mp4

# 方案 C：从 rosbag 抽帧
ros2 bag play gate_bag.db --clock 20
# 另开终端，用 rqt_image_view 或脚本抽帧
```

### 2.2 抽帧与整理

🖥 宿主机：

```bash
# 从视频抽帧（每 10 帧抽 1 张）
ffmpeg -i gate_raw.mp4 -vf "select=not(mod(n\,10))" -vsync vfr gate_frames/%04d.jpg

# 整理目录结构
mkdir -p datasets/gate/images/{train,val}
mkdir -p datasets/gate/labels/{train,val}

# 移动图片（示例：前 80% 训练，后 20% 验证）
total=$(ls gate_frames/*.jpg | wc -l)
train_count=$((total * 8 / 10))
mv gate_frames/*.jpg datasets/gate/images/train/
# 手动或脚本划分验证集
```

### 2.3 标注数据

🖥 宿主机：

```bash
# 安装标注工具
pip install labelimg

# 启动标注（分别标注 train 和 val）
labelimg datasets/gate/images/train datasets/gate/labels/train
labelimg datasets/gate/images/val datasets/gate/labels/val
```

标注规范见 [dataset_guide.md](dataset_guide.md) §4。

### 2.4 创建数据集配置

🖥 宿主机：

```bash
cat > datasets/gate/gate.yaml <<EOF
path: $(pwd)/datasets/gate
train: images/train
val: images/val

nc: 4
names: ['gate_left_open', 'gate_left_closed', 'gate_right_open', 'gate_right_closed']
EOF
```

### 2.5 数据质量检查

🖥 宿主机：

```bash
# 检查标注格式
python3 -c "
from pathlib import Path
label_dir = Path('datasets/gate/labels/train')
errors = 0
for txt in label_dir.glob('*.txt'):
    with open(txt) as f:
        for i, line in enumerate(f, 1):
            parts = line.strip().split()
            if len(parts) != 5:
                print(f'{txt.name}:{i} 格式错误')
                errors += 1
            else:
                cls, cx, cy, w, h = map(float, parts)
                if not (0 <= cx <= 1 and 0 <= cy <= 1 and 0 < w <= 1 and 0 < h <= 1):
                    print(f'{txt.name}:{i} 坐标越界')
                    errors += 1
print(f'检查完成，错误数: {errors}')
"
```

**验收标准**：错误数 = 0。

## 3. 模型训练

### 3.1 训练模型

🖥 宿主机（GPU）：

```bash
source ~/gate_perception_venv/bin/activate
cd gate_perception/training

# 开始训练（80 轮，batch 16，图像尺寸 640）
python3 train_gate_yolo.py \
  --data ../datasets/gate/gate.yaml \
  --epochs 80 \
  --imgsz 640 \
  --batch 16 \
  --device 0 \
  --name gate
```

训练过程输出：

```
Epoch GPU mem GB box_loss cls_loss dfl_loss Instances Labels to train
1/80    15.2G     1.23     2.45     0.87       1234       2000
...
80/80   15.2G     0.45     0.89     0.62       1234       2000
```

### 3.2 查看训练结果

```bash
# 查看指标曲线
eog runs/gate/results.png

# 查看混淆矩阵
eog runs/gate/confusion_matrix.png

# 查看验证集检测效果
eog runs/gate/val_batch0_pred.jpg
```

**验收标准**：

- mAP50-95 ≥ 0.7（4 类）或 ≥ 0.8（2 类）。
- 每类 Precision/Recall ≥ 0.85。
- 混淆矩阵中开/关误判率低。

### 3.3 导出 ONNX

```bash
python3 export_onnx.py --weights runs/gate/weights/best.pt
```

产出：`runs/gate/weights/best.onnx`。

### 3.4 验证 ONNX

```bash
python3 -c "
import onnxruntime as ort
import numpy as np

sess = ort.InferenceSession('runs/gate/weights/best.onnx')
inp = sess.get_inputs()[0]
print(f'输入: {inp.name} {inp.shape} {inp.type}')

dummy = np.random.randn(1, 3, 640, 640).astype(np.float32)
out = sess.run(None, {inp.name: dummy})
print(f'输出 shape: {out[0].shape}')
print('ONNX 验证通过')
"
```

**验收标准**：输出 shape 为 `[1, 6, 8400]`（4 类 + 4 边界框坐标 = 8？实际是 4+4=8，但 YOLOv8/v11 输出是 `[1, 4+nc, 8400]`，即 `[1, 8, 8400]`）。

## 4. Python 原型测试

### 4.1 离线图片测试

🖥 宿主机：

```bash
source ~/gate_perception_venv/bin/activate

# 用训练好的模型测试单张图片
python3 -c "
from ultralytics import YOLO
model = YOLO('runs/gate/weights/best.pt')
results = model.predict('test_image.jpg', conf=0.5)
for box in results[0].boxes:
    print(f'class={model.names[int(box.cls[0])]} conf={box.conf[0]:.3f}')
results[0].show()
"
```

**验收标准**：检测框准确，类别正确，置信度 ≥ 0.5。

### 4.2 离线视频测试

```bash
python3 -c "
from ultralytics import YOLO
model = YOLO('runs/gate/weights/best.pt')
results = model.predict('gate_video.mp4', conf=0.5, save=True)
print('视频检测完成，结果保存在 runs/detect/predict/')
"
```

### 4.3 ROS2 节点测试（仿真图像）

🐳 `aw_dev` 容器：

```bash
# 终端 1：启动图像发布节点（模拟摄像头）
source /opt/ros/jazzy/setup.bash
ros2 run rqt_image_view rqt_image_view
# 或用脚本循环发布静态图片

# 终端 2：启动感知节点
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 launch gate_perception gate_perception.launch.py \
  model_path:=/home/aw/ws/autoware/src/local-rtk/gate_perception/runs/gate/weights/best.pt \
  image_topic:=/gate/perception/image_in \
  confirm_frames:=5 \
  min_confidence:=0.5
```

### 4.4 验证节点输出

🐳 另开终端：

```bash
# 查看状态话题
ros2 topic echo /gate/perception/status

# 查看放行话题
ros2 topic echo /gate/open

# 查看调试图像（需要 rqt_image_view）
ros2 run rqt_image_view rqt_image_view /gate/perception/debug
```

**验收标准**：

- 状态话题持续发布，显示当前检测到的闸机状态。
- 当检测到闸机开启并连续确认 5 帧后，`/gate/open` 发布对应 `gate_id`。
- 调试图像显示检测框和类别标签。

## 5. 与 RTK 导航集成

### 5.1 启动完整仿真

🐳 `aw_dev` 容器：

```bash
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 启动 RTK 导航（不带感知）
ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/maps/demo_waypoints_debug.yaml \
  launch_rviz:=true
```

### 5.2 启动感知节点

🐳 另开终端：

```bash
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash

ros2 launch gate_perception gate_perception.launch.py \
  model_path:=/path/to/best.pt \
  image_topic:=/sensing/camera/front/image_raw
```

### 5.3 观察闸机联动

1. 在 RViz 中设置起点和终点，开始导航。
2. 车辆接近左闸机时，观察感知节点是否检测到闸机状态。
3. 若闸机实际已开启，感知节点应在 1 秒内发布 `/gate/open`。
4. 车辆应自动继续，无需人工点击 RViz 面板。

**验收标准**：

- 感知节点正确识别闸机状态。
- 自动放行延迟 ≤ 1 秒。
- 无误放行（闸机关闭时不发布）。

## 6. Orin 部署

### 6.1 传输模型到 Orin

🖥 宿主机：

```bash
# 导出 ONNX（若尚未导出）
cd gate_perception/training
python3 export_onnx.py --weights runs/gate/weights/best.pt

# 传输到 Orin
scp runs/gate/weights/best.onnx wayne@orin:/home/wayne/gate_perception/
```

### 6.2 构建 TensorRT Engine

🚗 Orin：

```bash
# 使用 trtexec 构建 engine
/usr/src/tensorrt/bin/trtexec \
  --onnx=/home/wayne/gate_perception/best.onnx \
  --saveEngine=/home/wayne/gate_perception/gate_best.engine \
  --fp16 \
  --workspace=1024

# 验证 engine
/usr/src/tensorrt/bin/trtexec \
  --loadEngine=/home/wayne/gate_perception/gate_best.engine \
  --iterations=100
```

**验收标准**：engine 构建成功，推理延迟 < 30 ms。

### 6.3 编译 C++ 节点

🚗 Orin（需要 TensorRT 开发环境）：

```bash
cd /home/wayne/autoware_ws/src/local-rtk
colcon build --packages-select gate_perception --symlink-install
```

### 6.4 运行 C++ 节点

```bash
source /opt/ros/jazzy/setup.bash
source /home/wayne/autoware_ws/install/setup.bash

ros2 run gate_perception gate_detector_trt_node --ros-args \
  -p engine_path:=/home/wayne/gate_perception/gate_best.engine \
  -p image_topic:=/sensing/camera/front/image_raw \
  -p confirm_frames:=5 \
  -p min_confidence:=0.5
```

## 7. 故障排查

### 7.1 模型加载失败

**症状**：`model_path 未配置` 或 `ultralytics 未安装`。  
**解决**：

```bash
# 确认模型路径
ls -la /path/to/best.pt

# 确认 ultralytics 安装
pip install ultralytics
```

### 7.2 检测不到闸机

**症状**：状态话题显示 `state: unknown`。  
**解决**：

- 检查图像话题是否有数据：`ros2 topic hz /sensing/camera/front/image_raw`。
- 降低置信度阈值：`min_confidence:=0.3`。
- 检查模型是否针对当前场景训练（用实际摄像头视角的数据）。

### 7.3 误放行

**症状**：闸机关闭时仍发布 `/gate/open`。  
**解决**：

- 增加 `confirm_frames`（如 10）。
- 提高 `min_confidence`（如 0.7）。
- 检查训练数据是否覆盖当前场景。

### 7.4 Orin 上 engine 加载失败

**症状**：`engine 反序列化失败`。  
**解决**：

- 确认 TensorRT 版本与构建机一致：`dpkg -l | grep tensorrt`。
- 在目标 Orin 上重新构建 engine（不在开发机交叉编译）。
- 检查 ONNX 模型是否与 TRT 版本兼容（建议 opset 12）。

## 8. 性能优化

### 8.1 降低延迟

- 使用 FP16 而非 FP32。
- 减小输入分辨率（如 416×416），但可能降低精度。
- 使用更小的模型（YOLO11n → YOLO11n-seg 或自定义轻量模型）。

### 8.2 提高精度

- 增加训练数据（尤其是边界 case）。
- 数据增强（已在训练脚本中内置）。
- 使用更大的模型（YOLO11s/m），但增加延迟。

### 8.3 多摄像头支持

若需要支持多个摄像头（前视 + 侧视），可扩展节点为多实例：

```bash
ros2 run gate_perception gate_detector_node --ros-args \
  -p model_path:=/path/to/best.pt \
  -p image_topic:=/sensing/camera/front/image_raw \
  -p gate_open_topic:=/gate/front/open

ros2 run gate_perception gate_detector_node --ros-args \
  -p model_path:=/path/to/best.pt \
  -p image_topic:=/sensing/camera/side/image_raw \
  -p gate_open_topic:=/gate/side/open
```

## 9. 参考

- [gate_perception_plan.md](gate_perception_plan.md)：技术方案与设计原理。
- [dataset_guide.md](dataset_guide.md)：数据集制作与标注规范。
- `docs/rtk_stage4_manual.md`：RTK 导航调试手册（闸机接口参考）。
- `docs/keyboard_dev_tutorial.md`：节点开发教程（结构参考）。
