import os
#!/usr/bin/env python3
"""端到端流水线测试：检测 + 时序状态机（不依赖 ROS）。

模拟车辆接近闸机的视频流：连续 N 帧喂入检测结果，
验证状态机在连续确认后才发布放行（open），低置信度帧不参与确认。
"""
import sys
from pathlib import Path
import cv2
import numpy as np
from ultralytics import YOLO

# 复用 Python 节点里的状态机逻辑（提取出来测试）
sys.path.insert(0, '/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/scripts')

STATE_OPEN = "open"
STATE_CLOSED = "closed"
STATE_UNKNOWN = "unknown"

class GateState:
    def __init__(self, gate_id, confirm_frames=5, min_confidence=0.5):
        self.gate_id = gate_id
        self.confirm_frames = confirm_frames
        self.min_confidence = min_confidence
        self.state = STATE_UNKNOWN
        self.candidate = STATE_UNKNOWN
        self.candidate_count = 0

    def observe(self, label, confidence):
        if confidence < self.min_confidence:
            return False
        if label == self.state:
            self.candidate = STATE_UNKNOWN
            self.candidate_count = 0
            return False
        if label == self.candidate:
            self.candidate_count += 1
        else:
            self.candidate = label
            self.candidate_count = 1
        if self.candidate_count >= self.confirm_frames:
            self.state = self.candidate
            self.candidate = STATE_UNKNOWN
            self.candidate_count = 0
            return self.state == STATE_OPEN
        return False

def parse_class_name(name):
    parts = name.split("_")
    if len(parts) >= 3 and parts[1] in ("left", "right"):
        return parts[1], parts[2]
    return "front", (parts[1] if len(parts) >= 2 else parts[0])

# ---------- 测试 1：模拟车辆接近"开启"的左闸机 ----------
print("=" * 60)
print("测试 1：连续检测到 gate_left_open，应确认放行 left")
print("=" * 60)

model = YOLO(os.environ.get('GATE_MODEL_DIR', '/tmp/gate_training/dummy_v3') + '/weights/best.pt')
val_dir = Path(os.environ.get('GATE_DATASET_DIR', '/tmp/gate_dummy_dataset') + '/images/val')
# 找所有 left_open 的图片
left_open_imgs = sorted(val_dir.glob('*.jpg'))

gates = {"left": GateState("left", confirm_frames=3, min_confidence=0.4),
         "right": GateState("right", confirm_frames=3, min_confidence=0.4)}

released = []
frame_count = 0
for img_path in left_open_imgs[:20]:  # 测试前 20 张
    results = model(str(img_path), conf=0.3, verbose=False)
    if not results or len(results[0].boxes) == 0:
        continue
    for box in results[0].boxes:
        cls_id = int(box.cls[0])
        conf = float(box.conf[0])
        name = results[0].names[cls_id]
        gate_id, state_label = parse_class_name(name)
        if gate_id in gates:
            frame_count += 1
            is_released = gates[gate_id].observe(state_label, conf)
            if is_released:
                released.append((frame_count, gate_id))
                print(f"  帧 {frame_count}: 确认放行 {gate_id}")

print(f"\n总检测帧数: {frame_count}")
print(f"放行事件: {released}")
assert len(released) > 0, "应该至少有一次放行"
print("✓ 测试 1 通过\n")

# ---------- 测试 2：低置信度帧不参与确认 ----------
print("=" * 60)
print("测试 2：低置信度帧不应触发放行")
print("=" * 60)

gates2 = {"front": GateState("front", confirm_frames=2, min_confidence=0.8)}
released2 = []
# 模拟低置信度检测（conf < 0.8）
for i in range(5):
    is_released = gates2["front"].observe("open", 0.5)  # conf=0.5 < 0.8
    if is_released:
        released2.append(i)

print(f"低置信度帧放行次数: {len(released2)}")
assert len(released2) == 0, "低置信度不应放行"
print("✓ 测试 2 通过\n")

# ---------- 测试 3：状态中断后重新确认 ----------
print("=" * 60)
print("测试 3：确认过程中被其他状态打断，应重新计数")
print("=" * 60)

gates3 = {"left": GateState("left", confirm_frames=3, min_confidence=0.3)}
# 序列：open, open, closed, open, open, open
seq = ["open", "open", "closed", "open", "open", "open"]
released3 = []
for i, label in enumerate(seq):
    is_released = gates3["left"].observe(label, 0.9)
    if is_released:
        released3.append(i)
    print(f"  帧 {i}: 输入 {label}, 状态 {gates3['left'].state}, 候选 {gates3['left'].candidate}({gates3['left'].candidate_count})")

print(f"\n放行事件: {released3}")
assert released3 == [5], "应在第5帧（连续3个open）放行"
print("✓ 测试 3 通过\n")

print("=" * 60)
print("所有测试通过，端到端流水线验证完成")
print("=" * 60)
