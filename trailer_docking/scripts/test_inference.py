#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""测试拖钩检测推理（ONNX 或 .pt）。

用法：
  python3 test_inference.py --model runs/kingpin/weights/best.pt --image /path/to/test.jpg
  python3 test_inference.py --model runs/kingpin/weights/best.onnx --image /path/to/test.jpg
"""

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--model", required=True, help="模型路径（.pt 或 .onnx）")
    ap.add_argument("--image", required=True, help="测试图像路径")
    ap.add_argument("--conf", type=float, default=0.5, help="置信度阈值")
    args = ap.parse_args()

    model_path = Path(args.model)
    image_path = Path(args.image)

    if not model_path.exists():
        sys.exit(f"模型文件不存在: {model_path}")
    if not image_path.exists():
        sys.exit(f"图像文件不存在: {image_path}")

    # 加载图像
    img = cv2.imread(str(image_path))
    if img is None:
        sys.exit(f"无法加载图像: {image_path}")

    print(f"模型: {model_path}")
    print(f"图像: {image_path} ({img.shape[1]}x{img.shape[0]})")

    # 推理
    if model_path.suffix == ".pt":
        from ultralytics import YOLO
        model = YOLO(str(model_path))
        results = model.predict(source=img, conf=args.conf, verbose=False, device="cpu")
        if results:
            boxes = results[0].boxes
            print(f"检测到 {len(boxes)} 个目标:")
            for box in boxes:
                cls_id = int(box.cls[0])
                conf = float(box.conf[0])
                x1, y1, x2, y2 = (int(v) for v in box.xyxy[0])
                cls_name = model.names[cls_id]
                print(f"  {cls_name}: conf={conf:.3f}, bbox=({x1},{y1},{x2},{y2})")
        else:
            print("未检测到目标")
    elif model_path.suffix == ".onnx":
        import onnxruntime as ort
        sess = ort.InferenceSession(str(model_path), providers=["CPUExecutionProvider"])
        inp = sess.get_inputs()[0]
        
        # 预处理：letterbox（保持宽高比，填充到 640x640）
        h, w = img.shape[:2]
        pad_w = (640 - w) // 2
        pad_h = (640 - h) // 2
        img_padded = cv2.copyMakeBorder(
            img, pad_h, 640 - h - pad_h, pad_w, 640 - w - pad_w,
            cv2.BORDER_CONSTANT, value=(114, 114, 114)
        )
        blob = cv2.resize(img_padded, (640, 640))
        blob = cv2.cvtColor(blob, cv2.COLOR_BGR2RGB)
        blob = blob.transpose(2, 0, 1).astype(np.float32) / 255.0
        blob = blob[np.newaxis, ...]
        
        # 推理
        outputs = sess.run(None, {inp.name: blob})
        print(f"ONNX 推理完成，输出 shapes: {[o.shape for o in outputs]}")
        
        # 后处理：YOLOv11 输出 [1, 5, 8400]（4坐标+1类别分数, 8400个anchor）
        output = outputs[0]
        if output.ndim == 3 and output.shape[1] == 5:
            # 提取类别分数（假设单类）
            scores = output[0, 4, :]  # [8400]
            boxes_raw = output[0, :4, :].T  # [8400, 4] (cx, cy, w, h)
            
            # 过滤低置信度
            mask = scores > args.conf
            if not mask.any():
                print("未检测到目标（置信度低于阈值）")
            else:
                valid_boxes = boxes_raw[mask]
                valid_scores = scores[mask]
                
                # 转换坐标：cx,cy,w,h → x1,y1,x2,y2（去掉 padding）
                scale = min(640 / w, 640 / h)
                cx = (valid_boxes[:, 0] - pad_w / scale) / scale
                cy = (valid_boxes[:, 1] - pad_h / scale) / scale
                bw = valid_boxes[:, 2] / scale
                bh = valid_boxes[:, 3] / scale
                
                x1 = cx - bw / 2
                y1 = cy - bh / 2
                x2 = cx + bw / 2
                y2 = cy + bh / 2
                
                # NMS（简单版本：取最高分的框）
                max_idx = np.argmax(valid_scores)
                max_score = valid_scores[max_idx]
                
                print(f"检测到 kingpin: conf={max_score:.3f}, bbox=({int(x1[max_idx])},{int(y1[max_idx])},{int(x2[max_idx])},{int(y2[max_idx])})")
        else:
            print(f"输出格式不支持: {output.shape}")
    else:
        sys.exit(f"不支持的模型格式: {model_path.suffix}")


if __name__ == "__main__":
    main()
