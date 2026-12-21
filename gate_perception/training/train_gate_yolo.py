#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""训练闸机开关检测模型（YOLO11n / YOLOv8n，二分类：gate_open / gate_closed）。

在宿主机 venv 或 GPU 机器上运行（容器 aw_dev 无 torch，见 docs）。
数据格式：YOLO detect（每图一行 `cls cx cy w h`，归一化坐标），见 docs/dataset_guide.md。

用法：
  python3 train_gate_yolo.py --data datasets/gate.yaml --epochs 80 --imgsz 640
产出：
  runs/gate/train/weights/best.pt  → export_onnx.py 导出 ONNX
"""

import argparse
import sys


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", default="datasets/gate.yaml",
                    help="YOLO 数据集根目录下的 gate.yaml")
    ap.add_argument("--model", default="yolo11n.pt",
                    help="预训练权重（Orin 部署建议 n 级；也可 yolo11s.pt）")
    ap.add_argument("--epochs", type=int, default=80)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default="0", help="GPU 编号；CPU 用 cpu")
    ap.add_argument("--name", default="gate")
    args = ap.parse_args()

    try:
        from ultralytics import YOLO
    except ImportError:
        sys.exit("缺少 ultralytics：pip install ultralytics（建议 venv，见 docs）")

    model = YOLO(args.model)
    model.train(
        data=args.data,
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=args.device,
        name=args.name,
        project="runs",
        patience=20,          # 20 轮无提升早停
        hsv_h=0.015, hsv_s=0.7, hsv_v=0.4,   # 增强：色相/饱和/亮度
        degrees=2.0,          # 轻微旋转（摄像头安装角度差异）
        translate=0.1, scale=0.3,
        fliplr=0.5,           # 闸机左右镜像有意义（左闸/右闸对称）
        mosaic=1.0,           # 小目标友好；数据少时可降为 0.5
    )
    print("\n训练完成。验证指标查看 runs/{}/results.csv / results.png".format(args.name))
    print("下一步：python3 export_onnx.py --weights runs/{}/weights/best.pt".format(args.name))


if __name__ == "__main__":
    main()
