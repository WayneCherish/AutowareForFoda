#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成拖钩感知的 dummy 数据集，用于打通训练→导出→推理全流程。

生成的图像特征：
  - 640x480 分辨率，模拟后视摄像头视角（tractor 倒go时看 trailer 牵引销）
  - 单类：kingpin（挂车牵引销，圆柱形）
  - 每图 1 个目标，共 120 张（训练 96 / 验证 24）
  - 牵引销用简化的几何图形：圆柱体（矩形 + 顶部圆），加关键点标注（中心 + 顶部）

用法：
  python3 generate_dummy_dataset.py --output /path/to/datasets/kingpin_dummy
"""

import argparse
import random
from pathlib import Path

import cv2
import numpy as np


CLASSES = ["kingpin"]


def draw_kingpin(image: np.ndarray, bbox: tuple) -> None:
    """在图像上绘制牵引销（圆柱简化）。

    Args:
        image: BGR 图像
        bbox: (x1, y1, x2, y2) 边界框
    """
    x1, y1, x2, y2 = bbox
    w, h = x2 - x1, y2 - y1
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2

    # 牵引销主体：竖直圆柱（矩形）
    body_color = (80, 80, 80)   # 深灰 BGR
    edge_color = (150, 150, 150)
    cv2.rectangle(image, (x1, y1 + h // 4), (x2, y2), body_color, -1)
    cv2.rectangle(image, (x1, y1 + h // 4), (x2, y2), edge_color, 2)

    # 圆柱顶部：椭圆
    cv2.ellipse(image, (cx, y1 + h // 4), (w // 2, h // 8), 0, 0, 360, edge_color, 2)

    # 关键点：中心（圆柱底中心）、顶部（圆柱顶中心）
    kp_center = (cx, y2)
    kp_top = (cx, y1 + h // 4)
    cv2.circle(image, kp_center, 5, (0, 255, 0), -1)   # 绿点：中心
    cv2.circle(image, kp_top, 5, (0, 0, 255), -1)      # 红点：顶部

    # 类别标签
    cv2.putText(image, "kingpin", (x1, y1 - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)


def generate_image(img_w: int = 640, img_h: int = 480) -> tuple:
    """生成一张图像和对应的 YOLO 标签。

    Returns:
        (image, label_line, keypoints)
        label_line: "class_id cx cy w h"（归一化坐标）
        keypoints: [(kp_cx, kp_cy), (kp_tx, kp_ty)] 归一化坐标
    """
    # 背景：灰色渐变，模拟路面
    image = np.zeros((img_h, img_w, 3), dtype=np.uint8)
    for y in range(img_h):
        gray = int(80 + (y / img_h) * 60)
        image[y, :] = (gray, gray, gray)

    # 随机生成牵引销位置和大小
    x1 = random.randint(int(img_w * 0.2), int(img_w * 0.8))
    y1 = random.randint(int(img_h * 0.3), int(img_h * 0.6))
    w = random.randint(40, 80)
    h = random.randint(60, 120)
    x2, y2 = x1 + w, y1 + h

    # 绘制牵引销
    draw_kingpin(image, (x1, y1, x2, y2))

    # 生成 YOLO 标签（归一化）
    cx = (x1 + x2) / 2 / img_w
    cy = (y1 + y2) / 2 / img_h
    bw = w / img_w
    bh = h / img_h
    label_line = f"0 {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}"

    # 关键点（归一化）
    kp_cx = ((x1 + x2) // 2) / img_w
    kp_cy = y2 / img_h
    kp_tx = ((x1 + x2) // 2) / img_w
    kp_ty = (y1 + h // 4) / img_h
    keypoints = [(kp_cx, kp_cy), (kp_tx, kp_ty)]

    return image, label_line, keypoints


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output", required=True, help="数据集输出目录")
    ap.add_argument("--samples", type=int, default=120,
                    help="样本数（默认 120，训练 96 / 验证 24）")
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

    total_samples = args.samples
    train_samples = int(total_samples * args.train_ratio)

    print(f"生成 dummy 数据集：{total_samples} 张图像（{args.train_ratio*100:.0f}% 训练）")
    print(f"输出目录：{output_dir}")

    for i in range(total_samples):
        image, label_line, keypoints = generate_image()
        img_name = f"kingpin_{i:04d}.jpg"
        label_name = f"kingpin_{i:04d}.txt"

        if i < train_samples:
            cv2.imwrite(str(train_img_dir / img_name), image)
            (train_label_dir / label_name).write_text(label_line)
        else:
            cv2.imwrite(str(val_img_dir / img_name), image)
            (val_label_dir / label_name).write_text(label_line)

        # 保存关键点（供 YOLO-pose 训练，格式：cls cx cy w h kx1 ky1 kx2 ky2）
        kp_line = f"0 {keypoints[0][0]:.6f} {keypoints[0][1]:.6f} 0 " \
                  f"{keypoints[1][0]:.6f} {keypoints[1][1]:.6f} 0\n"
        if i < train_samples:
            (train_label_dir / label_name.replace(".txt", ".pose")).write_text(kp_line)
        else:
            (val_label_dir / label_name.replace(".txt", ".pose")).write_text(kp_line)

        if (i + 1) % 30 == 0:
            print(f"  已生成 {i+1}/{total_samples}")

    # 生成 kingpin.yaml
    yaml_content = f"""path: {output_dir.absolute()}
train: images/train
val: images/val

nc: {len(CLASSES)}
names: {CLASSES}
"""
    (output_dir / "kingpin.yaml").write_text(yaml_content)
    print(f"\n数据集配置文件：{output_dir / 'kingpin.yaml'}")
    print("生成完成。")


if __name__ == "__main__":
    main()
