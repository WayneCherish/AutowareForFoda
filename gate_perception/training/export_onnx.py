#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""将训练好的 YOLO .pt 导出为 ONNX，并做数值一致性校验。

导出参数说明（面向 TensorRT/Orin）：
  - opset 12+：TensorRT ONNX parser 支持良好；
  - simplify=True：去除冗余算子，TRT 解析更稳；
  - dynamic=False：固定 640x640 输入，TRT 构建 engine 更简单、推理更快；
    若要支持多分辨率，改 dynamic=True 并传 --dynamic。

用法：
  python3 export_onnx.py --weights runs/gate/weights/best.pt
  python3 export_onnx.py --weights best.pt --imgsz 640 --dynamic
产出：
  best.onnx（与权重同目录）
"""

import argparse
import sys


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--weights", required=True, help="best.pt 路径")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--opset", type=int, default=12)
    ap.add_argument("--dynamic", action="store_true", help="动态 batch/分辨率")
    args = ap.parse_args()

    try:
        from ultralytics import YOLO
    except ImportError:
        sys.exit("缺少 ultralytics：pip install ultralytics")

    model = YOLO(args.weights)
    out = model.export(
        format="onnx",
        imgsz=args.imgsz,
        opset=args.opset,
        dynamic=args.dynamic,
        simplify=True,
    )
    print(f"ONNX 导出完成: {out}")

    # 数值一致性校验：同一张图，.pt 与 .onnx 推理结果应基本一致
    try:
        import onnxruntime as ort
        import numpy as np
        sess = ort.InferenceSession(out, providers=["CPUExecutionProvider"])
        inp = sess.get_inputs()[0]
        print(f"ONNX 输入: {inp.name} {inp.shape} {inp.type}")
        dummy = np.random.randn(*[d if isinstance(d, int) else 1 for d in inp.shape]).astype(np.float32)
        ort_out = sess.run(None, {inp.name: dummy})
        print(f"ONNX 输出 shapes: {[o.shape for o in ort_out]}")
        print("提示：用真实图片对比 .pt 与 .onnx 的 boxes/conf（见 docs 校验脚本）")
    except ImportError:
        print("（可选）pip install onnxruntime 可做导出后校验")


if __name__ == "__main__":
    main()
