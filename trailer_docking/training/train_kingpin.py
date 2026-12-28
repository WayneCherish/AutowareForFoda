#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""训练拖钩（kingpin）检测模型（YOLO11n）。

首版简化：只做检测（不做关键点），类别：kingpin。
在宿主 venv 或 GPU 机器上运行（/tmp/gate_test_venv 已装 ultralytics）。

用法：
  python3 train_kingpin.py --data /tmp/kingpin_dummy/kingpin.yaml --epochs 50
产出：
  runs/kingpin/weights/best.pt → export_onnx.py 导出 ONNX
"""

import argparse
import sys


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", default="/tmp/kingpin_dummy/kingpin.yaml",
                    help="YOLO 数据集配置文件")
    ap.add_argument("--model", default="yolo11n.yaml",
                    help="模型架构（yolo11n.yaml 从零训练，或 yolo11n.pt 用预训练权重）")
    ap.add_argument("--epochs", type=int, default=50)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--device", default="cpu", help="CPU 或 GPU 编号（如 0）")
    ap.add_argument("--name", default="kingpin")
    args = ap.parse_args()

    try:
        from ultralytics import YOLO
    except ImportError:
        sys.exit("缺少 ultralytics：/tmp/gate_test_venv/bin/pip install ultralytics")

    model = YOLO(args.model)
    model.train(
        data=args.data,
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=args.device,
        name=args.name,
        project="runs",
        patience=15,
        hsv_h=0.015, hsv_s=0.7, hsv_v=0.4,
        degrees=5.0,
        translate=0.1, scale=0.3,
        fliplr=0.5,
        mosaic=0.5,
    )
    print("\n训练完成。验证指标查看 runs/{}/results.csv / results.png".format(args.name))
    print("下一步：python3 export_onnx.py --weights runs/{}/weights/best.pt".format(args.name))


if __name__ == "__main__":
    main()
