# 闸机感知数据集制作指南

> 适用范围：`gate_perception` 包；YOLO 检测模型训练数据。  
> 目标：让模型学会区分「闸机开启」与「闸机关闭」两种状态，并支持左/右闸机位置区分（可选）。

## 1. 数据需求概览

| 项目 | 推荐值 | 说明 |
|------|--------|------|
| 图像数量 | 每类 ≥ 300 张 | 开/关各至少 300 张；若区分左右闸机，则 4 类各 ≥ 200 张 |
| 分辨率 | ≥ 1280×720 | 训练时统一缩放到 640×640；原始分辨率保留用于调试 |
| 场景覆盖 | 白天/夜晚/逆光/雨天 | 封闭场景闸机环境相对固定，但需覆盖主要光照条件 |
| 视角 | 车载前视摄像头实际视角 | 与实车部署时的摄像头安装高度、角度一致 |
| 距离 | 5–30 m | 覆盖从接近到通过闸机的典型距离 |

## 2. 类别定义

推荐 4 类（区分左右闸机，与地图 `gate_id` 对齐）：

- `gate_left_open`：左侧闸机开启
- `gate_left_closed`：左侧闸机关闭
- `gate_right_open`：右侧闸机开启
- `gate_right_closed`：右侧闸机关闭

若只部署单闸机或不区分左右，可简化为 2 类：

- `gate_open`
- `gate_closed`

节点会自动识别类别名格式（见 `scripts/gate_detector_node.py` 的 `on_image` 解析逻辑）。

## 3. 数据采集

### 3.1 采集设备

- **首选**：实车前视摄像头（与部署时一致的摄像头和安装位置）。
- **备选**：手机摄像头（需模拟实车视角，高度约 1.2–1.5 m，距离闸机 5–30 m）。

### 3.2 采集场景

1. **静态图像**：
   - 闸机完全关闭状态（横杆水平落下）。
   - 闸机完全开启状态（横杆竖直抬起或栏杆移开）。
   - 闸机半开状态（可选，用于边界 case）。

2. **动态视频**（用于后续时序分析，当前阶段可不采集）：
   - 录制片段：闸机从关到开的完整动作过程。
   - 录制片段：闸机从开到关的完整动作过程。

### 3.3 采集命令示例

```bash
# 使用 ROS2 录制实车摄像头（需要已启动摄像头驱动）
ros2 bag record /sensing/camera/front/image_raw --max-bag-duration 300

# 或使用 ffmpeg 直接录制 USB 摄像头
ffmpeg -f v4l2 -video_size 1920x1080 -i /dev/video0 -t 300 gate_raw.mp4

# 从视频中抽帧（每 10 帧抽 1 张，避免冗余）
ffmpeg -i gate_raw.mp4 -vf "select=not(mod(n\,10))" -vsync vfr gate_frames/%04d.jpg
```

## 4. 数据标注

### 4.1 标注工具

推荐使用 **LabelImg** 或 **CVAT**（支持YOLO格式导出）。

```bash
# 安装 LabelImg
pip install labelimg

# 启动
labelimg datasets/gate/images datasets/gate/labels
```

### 4.2 标注规范

- **标注对象**：闸机整体（包括横杆、立柱、控制箱等可见部分）。
- **边界框**：紧贴闸机外轮廓，不要包含过多背景。
- **类别**：根据闸机状态和位置选择对应类别（见 §2）。
- **遮挡处理**：若闸机被车辆/行人部分遮挡，仍标注可见部分；若遮挡超过 70%，可不标注。

### 4.3 YOLO 格式

每张图像对应一个 `.txt` 文件，每行一个标注框：

```
<class_id> <cx> <cy> <w> <h>
```

- `class_id`：从 0 开始的类别索引（如 `gate_left_open` = 0）。
- `cx, cy, w, h`：归一化坐标（0–1），相对于图像宽高。

示例（`gate_0001.txt`）：

```
0 0.523 0.412 0.185 0.234
```

### 4.4 目录结构

```
datasets/gate/
├── images/
│   ├── train/
│   │   ├── gate_0001.jpg
│   │   └── ...
│   └── val/
│       ├── gate_0501.jpg
│       └── ...
├── labels/
│   ├── train/
│   │   ├── gate_0001.txt
│   │   └── ...
│   └── val/
│       ├── gate_0501.txt
│       └── ...
└── gate.yaml
```

### 4.5 数据集配置文件

创建 `datasets/gate/gate.yaml`：

```yaml
path: /absolute/path/to/datasets/gate
train: images/train
val: images/val

nc: 4  # 类别数量
names: ['gate_left_open', 'gate_left_closed', 'gate_right_open', 'gate_right_closed']
```

若使用 2 类简化版：

```yaml
nc: 2
names: ['gate_open', 'gate_closed']
```

## 5. 数据划分

- **训练集**：70–80%（用于模型训练）。
- **验证集**：20–30%（用于评估模型泛化能力）。
- **划分原则**：按时间或场景划分，避免同一场景的图像同时出现在训练和验证集。

## 6. 数据增强

训练脚本已内置数据增强（见 `training/train_gate_yolo.py`）：

- 色相/饱和度/亮度扰动（`hsv_h/s/v`）。
- 轻微旋转（`degrees=2.0`）。
- 平移和缩放（`translate=0.1, scale=0.3`）。
- 水平翻转（`fliplr=0.5`，闸机左右对称有意义）。
- Mosaic 增强（`mosaic=1.0`，小目标友好；数据少时可降为 0.5）。

## 7. 数据质量检查

训练前检查：

```bash
# 检查标注文件格式
python3 -c "
import os
from pathlib import Path

label_dir = Path('datasets/gate/labels/train')
for txt in label_dir.glob('*.txt'):
    with open(txt) as f:
        for i, line in enumerate(f, 1):
            parts = line.strip().split()
            if len(parts) != 5:
                print(f'{txt.name}:{i} 格式错误')
            else:
                cls, cx, cy, w, h = map(float, parts)
                if not (0 <= cx <= 1 and 0 <= cy <= 1 and 0 < w <= 1 and 0 < h <= 1):
                    print(f'{txt.name}:{i} 坐标越界')
print('检查完成')
"

# 可视化抽查（随机 10 张）
python3 -c "
import cv2, random
from pathlib import Path

img_dir = Path('datasets/gate/images/train')
label_dir = Path('datasets/gate/labels/train')
images = list(img_dir.glob('*.jpg'))
for img_path in random.sample(images, min(10, len(images))):
    img = cv2.imread(str(img_path))
    h, w = img.shape[:2]
    label_file = label_dir / (img_path.stem + '.txt')
    if label_file.exists():
        with open(label_file) as f:
            for line in f:
                cls, cx, cy, bw, bh = map(float, line.strip().split())
                x1, y1 = int((cx - bw/2) * w), int((cy - bh/2) * h)
                x2, y2 = int((cx + bw/2) * w), int((cy + bh/2) * h)
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(img, f'class {int(cls)}', (x1, y1-5),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    cv2.imshow('check', img)
    cv2.waitKey(0)
cv2.destroyAllWindows()
"
```

## 8. 常见问题

**Q: 数据不足怎么办？**  
A: 优先保证每类 ≥ 300 张；可用数据增强扩充；或先用预训练模型（COCO）做迁移学习。

**Q: 闸机样式与 COCO 预训练差异大？**  
A: 封闭场景闸机通常样式固定，建议采集 ≥ 500 张后 fine-tune；若样式非常规，考虑从头训练。

**Q: 半开状态怎么处理？**  
A: 初期可忽略，只训练全开/全关；后期若误判多，再增加半开类别或用时序状态机处理过渡态。

**Q: 夜晚/逆光效果差？**  
A: 采集时覆盖主要光照条件；训练时增强 HSV；部署时可考虑图像预处理（直方图均衡化）。

## 9. 下一步

数据集准备好后：

1. 运行 `training/train_gate_yolo.py` 训练模型。
2. 用 `training/export_onnx.py` 导出 ONNX。
3. 在 Orin 上构建 TensorRT engine 并部署。

详细步骤见 [gate_perception_manual.md](gate_perception_manual.md)。
