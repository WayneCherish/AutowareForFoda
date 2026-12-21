#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成闸机感知的 dummy 数据集，用于打通训练→导出→检测全流程。

生成的图像特征：
  - 640x480 分辨率，模拟前视摄像头视角
  - 4 类闸机：gate_left_open / gate_left_closed / gate_right_open / gate_right_closed
  - 每类 30 张，共 120 张（训练 96 张 / 验证 24 张）
  - 闸机用简单的几何图形表示（矩形框 + 横杆），开/关状态用横杆角度区分

用法：
  python3 generate_dummy_dataset.py --output /path/to/datasets/gate_dummy
"""

import argparse
import random
from pathlib import Path

import cv2
import numpy as np


CLASSES = ["gate_left_open", "gate_left_closed", "gate_right_open", "gate_right_closed"]


def draw_gate(image: np.ndarray, class_idx: int, bbox: tuple) -> None:
    """在图像上绘制闸机。

    Args:
        image: BGR 图像
        class_idx: 类别索引 (0-3)
        bbox: (x1, y1, x2, y2) 边界框
    """
    x1, y1, x2, y2 = bbox
    w, h = x2 - x1, y2 - y1
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2

    # 闸机主体：左闸机偏蓝，右闸机偏橙，便于模型区分位置
    is_left = class_idx < 2       # 0,1 是 left；2,3 是 right
    is_open = class_idx % 2 == 0  # 0,2 是 open；1,3 是 closed
    body_color = (120, 60, 40) if is_left else (40, 60, 120)   # BGR
    edge_color = (180, 120, 90) if is_left else (90, 120, 180)
    cv2.rectangle(image, (x1, y1), (x2, y2), body_color, -1)
    cv2.rectangle(image, (x1, y1), (x2, y2), edge_color, 2)

    # 横杆：开闸时竖直向上（绿），关闸时水平（红）
    if is_open:
        bar_x = x1 + w // 4 if is_left else x2 - w // 4
        cv2.line(image, (bar_x, y1), (bar_x, y1 - h // 2), (0, 255, 0), 4)
    else:
        bar_y = cy
        cv2.line(image, (x1, bar_y), (x2, bar_y), (0, 0, 255), 4)

    # 位置字母标记（L/R），让 left/right 在视觉上明确可分
    marker = "L" if is_left else "R"
    cv2.putText(image, marker, (cx - 12, cy + 12),
                cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 3)

    # 类别标签（调试用，训练时会被 YOLO 格式覆盖）
    label = CLASSES[class_idx]
    cv2.putText(image, label, (x1, y1 - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)


def generate_image(class_idx: int, img_w: int = 640, img_h: int = 480) -> tuple:
    """生成一张图像和对应的 YOLO 标签。

    Returns:
        (image, label_line)
        label_line: "class_id cx cy w h"（归一化坐标）
    """
    # 背景：灰色渐变，模拟路面和天空
    image = np.zeros((img_h, img_w, 3), dtype=np.uint8)
    for y in range(img_h):
        gray = int(80 + (y / img_h) * 60)
        image[y, :] = (gray, gray, gray)

    # 随机生成闸机位置和大小
    if class_idx < 2:  # left
        x1 = random.randint(int(img_w * 0.1), int(img_w * 0.3))
    else:  # right
        x1 = random.randint(int(img_w * 0.7), int(img_w * 0.9))

    y1 = random.randint(int(img_h * 0.3), int(img_h * 0.5))
    w = random.randint(60, 120)
    h = random.randint(80, 150)
    x2, y2 = x1 + w, y1 + h

    # 绘制闸机
    draw_gate(image, class_idx, (x1, y1, x2, y2))

    # 生成 YOLO 标签（归一化）
    cx = (x1 + x2) / 2 / img_w
    cy = (y1 + y2) / 2 / img_h
    bw = w / img_w
    bh = h / img_h
    label_line = f"{class_idx} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}"

    return image, label_line


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output", required=True, help="数据集输出目录")
    ap.add_argument("--samples-per-class", type=int, default=30,
                    help="每类样本数（默认 30，共 120 张）")
    ap.add_argument("--train-ratio", type=float, default=0.8,
                    help="训练集比例（默认 0.8）")
    args = ap.parse_args()

    output_dir = Path(args.output)
    train_img_dir = output_dir / "images" / "train"
    val_img_dir = output_dir / "images" / "val"
    train_label_dir = output_dir / "labels" / "train"
    val_label_dir = output_dir / "labels" / "val"

    for d in [train_img_dir, val_img_dir, train_label_dir, val_label_dir]:
        d.mkdir(parents=True, exist_ok=True)

    random.seed(42)
    np.random.seed(42)

    total_samples = args.samples_per_class * len(CLASSES)
    train_samples = int(total_samples * args.train_ratio)

    print(f"生成 dummy 数据集：{total_samples} 张图像（{args.train_ratio*100:.0f}% 训练）")
    print(f"输出目录：{output_dir}")

    sample_id = 0
    for class_idx in range(len(CLASSES)):
        class_name = CLASSES[class_idx]
        n_samples = args.samples_per_class
        n_train = int(n_samples * args.train_ratio)

        for i in range(n_samples):
            image, label_line = generate_image(class_idx)
            img_name = f"gate_{sample_id:04d}.jpg"
            label_name = f"gate_{sample_id:04d}.txt"

            if i < n_train:
                cv2.imwrite(str(train_img_dir / img_name), image)
                (train_label_dir / label_name).write_text(label_line)
            else:
                cv2.imwrite(str(val_img_dir / img_name), image)
                (val_label_dir / label_name).write_text(label_line)

            sample_id += 1

        print(f"  {class_name}: {n_train} train + {n_samples - n_train} val")

    # 生成 gate.yaml
    yaml_content = f"""path: {output_dir.absolute()}
train: images/train
val: images/val

nc: {len(CLASSES)}
names: {CLASSES}
"""
    (output_dir / "gate.yaml").write_text(yaml_content)
    print(f"\n数据集配置文件：{output_dir / 'gate.yaml'}")
    print("生成完成。")


if __name__ == "__main__":
    main()
