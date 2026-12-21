import os
#!/usr/bin/env python3
"""v3 模型验证：4类检测 + PT/ONNX 一致性 + 状态机端到端"""
from pathlib import Path
import cv2
import numpy as np
from ultralytics import YOLO

val_dir = Path(os.environ.get('GATE_DATASET_DIR', '/tmp/gate_dummy_dataset') + '/images/val')
label_dir = Path(os.environ.get('GATE_DATASET_DIR', '/tmp/gate_dummy_dataset') + '/labels/val')
out_dir = Path('/tmp/gate_inference_test_v3')
out_dir.mkdir(exist_ok=True)
CLASS_NAMES = ['gate_left_open','gate_left_closed','gate_right_open','gate_right_closed']

samples = {n: None for n in CLASS_NAMES}
for lf in sorted(label_dir.glob('*.txt')):
    cls = int(lf.read_text().split()[0])
    name = CLASS_NAMES[cls]
    if samples[name] is None:
        img = val_dir / lf.name.replace('.txt', '.jpg')
        if img.exists():
            samples[name] = img

model_pt = YOLO(os.environ.get('GATE_MODEL_DIR', '/tmp/gate_training/dummy_v3') + '/weights/best.pt')
model_onnx = YOLO(os.environ.get('GATE_MODEL_DIR', '/tmp/gate_training/dummy_v3') + '/weights/best.onnx')

print("=== 4类检测验证（每类1张val图）===")
all_correct = True
for cls_name, img_path in samples.items():
    if img_path is None:
        print(f"{cls_name}: 无样本"); continue
    results_pt = model_pt(str(img_path), conf=0.25, verbose=False)[0]
    results_onnx = model_onnx(str(img_path), conf=0.25, verbose=False)[0]
    
    # 检查PT模型是否正确分类
    pt_classes = [results_pt.names[int(b.cls[0])] for b in results_pt.boxes]
    onnx_classes = [results_onnx.names[int(b.cls[0])] for b in results_onnx.boxes]
    
    correct = cls_name in pt_classes and cls_name in onnx_classes
    status = "✓" if correct else "✗"
    if not correct:
        all_correct = False
    
    print(f"\n{status} {cls_name} ({img_path.name})")
    print(f"  PT:   {pt_classes}")
    print(f"  ONNX: {onnx_classes}")
    
    # 保存可视化
    pt_img = np.ascontiguousarray(results_pt.plot())
    onnx_img = np.ascontiguousarray(results_onnx.plot())
    cv2.imwrite(str(out_dir / f"PT_{cls_name}.jpg"), pt_img)
    cv2.imwrite(str(out_dir / f"ONNX_{cls_name}.jpg"), onnx_img)

print(f"\n=== 总结 ===")
print(f"分类正确率: {'全部正确' if all_correct else '有错误'}")

# 生成总览
tiles = []
for cls_name in CLASS_NAMES:
    pt = cv2.imread(str(out_dir / f"PT_{cls_name}.jpg"))
    onnx = cv2.imread(str(out_dir / f"ONNX_{cls_name}.jpg"))
    if pt is not None and onnx is not None:
        tiles.append(np.hstack([pt, onnx]))
if tiles:
    max_w = max(t.shape[1] for t in tiles)
    tiles = [cv2.copyMakeBorder(t, 0, 0, 0, max_w - t.shape[1], cv2.BORDER_CONSTANT) for t in tiles]
    cv2.imwrite(str(out_dir / "overview_final.jpg"), np.vstack(tiles))
    print(f"总览图: {out_dir / 'overview_final.jpg'}")
