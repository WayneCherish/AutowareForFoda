import os
#!/usr/bin/env python3
"""纯 ONNX 推理测试（不依赖 ultralytics，只需 numpy + onnxruntime + cv2）"""
import sys
import numpy as np
import onnxruntime as ort
import cv2

onnx_path = os.environ.get('GATE_MODEL_DIR', '/tmp/gate_training/dummy_v3') + '/weights/best.onnx'
test_img_path = os.environ.get('GATE_DATASET_DIR', '/tmp/gate_dummy_dataset') + '/images/val/gate_0024.jpg'  # gate_left_open
class_names = ['gate_left_open', 'gate_left_closed', 'gate_right_open', 'gate_right_closed']

# 1. 加载 ONNX
print(f"加载 ONNX: {onnx_path}")
session = ort.InferenceSession(onnx_path, providers=['CPUExecutionProvider'])
input_name = session.get_inputs()[0].name
output_name = session.get_outputs()[0].name
print(f"  输入: {input_name} {session.get_inputs()[0].shape}")
print(f"  输出: {output_name} {session.get_outputs()[0].shape}")

# 2. 预处理
img = cv2.imread(test_img_path)
print(f"\n读取图片: {test_img_path}, shape={img.shape}")
resized = cv2.resize(img, (640, 640))
rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
input_tensor = rgb.transpose(2, 0, 1).astype(np.float32) / 255.0
input_tensor = input_tensor[np.newaxis, ...]  # [1, 3, 640, 640]
print(f"  预处理后: {input_tensor.shape}, dtype={input_tensor.dtype}, range=[{input_tensor.min():.3f}, {input_tensor.max():.3f}]")

# 3. 推理
outputs = session.run(None, {input_name: input_tensor})
output = outputs[0]  # [1, 8, 8400]
print(f"\n推理完成，输出 shape: {output.shape}")

# 4. 后处理：找最高置信度的框
# output layout: [1, 4+nc, 8400] -> [1, 8, 8400]
# rows 0-3: cx, cy, w, h
# rows 4-7: class scores (4 classes)
num_classes = 4
conf_thr = 0.25
best_conf = 0.0
best_cls = -1
best_box = None

for anchor_idx in range(output.shape[2]):
    # 取每个类别的最大 score
    class_scores = output[0, 4:8, anchor_idx]
    max_score_idx = np.argmax(class_scores)
    max_score = class_scores[max_score_idx]
    
    if max_score > best_conf and max_score > conf_thr:
        best_conf = max_score
        best_cls = max_score_idx
        # 解码 box
        cx, cy, w, h = output[0, 0:4, anchor_idx]
        x1 = cx - w / 2
        y1 = cy - h / 2
        x2 = cx + w / 2
        y2 = cy + h / 2
        best_box = (x1, y1, x2, y2)

if best_cls >= 0:
    print(f"\n检测结果:")
    print(f"  类别: {class_names[best_cls]} (id={best_cls})")
    print(f"  置信度: {best_conf:.3f}")
    print(f"  边界框: ({best_box[0]:.1f}, {best_box[1]:.1f}, {best_box[2]:.1f}, {best_box[3]:.1f})")
    
    # 可视化
    img_draw = img.copy()
    x1, y1, x2, y2 = [int(v) for v in best_box]
    cv2.rectangle(img_draw, (x1, y1), (x2, y2), (0, 255, 0), 2)
    cv2.putText(img_draw, f"{class_names[best_cls]} {best_conf:.2f}", 
                (x1, y1-10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    out_path = '/tmp/onnx_test_result.jpg'
    cv2.imwrite(out_path, img_draw)
    print(f"\n可视化: {out_path}")
else:
    print(f"\n未检测到目标（conf < {conf_thr}）")

print("\n✓ ONNX 推理测试完成")
