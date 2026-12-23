#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
闸机开关状态感知节点（Python 原型）。

输入：
  /gate/perception/image_in  (sensor_msgs/Image)  前视摄像头图像
  模型：YOLO 检测闸机区域 + 开/关二分类（训练产物，见 training/）

输出：
  /gate/open                 (std_msgs/String)    确认开启后放行 "left"/"right"
  /gate/perception/status    (std_msgs/String)    1 Hz JSON 状态（调试/面板用）
  /gate/perception/debug     (sensor_msgs/Image)  检测框叠加可视化

设计原则（安全优先）：
  - 状态翻转需连续 confirm_frames 帧一致，防止单帧抖动误放行；
  - 置信度低于 min_confidence 的帧不参与确认；
  - 无法确认时保持人工放行（RViz 面板 / 命令行），本节点只加速不替代。
"""

import json
import time
from dataclasses import dataclass

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

try:
    from cv_bridge import CvBridge
except ImportError:  # 开发机无 cv_bridge 时仍可跑离线测试
    CvBridge = None

try:
    from ultralytics import YOLO
except ImportError:
    YOLO = None


STATE_CLOSED = "closed"
STATE_OPEN = "open"
STATE_UNKNOWN = "unknown"


@dataclass
class GateState:
    """单个闸机的时序状态机。"""

    gate_id: str
    confirm_frames: int = 5          # 连续一致帧数阈值
    min_confidence: float = 0.5      # 单帧最低置信度
    state: str = STATE_UNKNOWN
    candidate: str = STATE_UNKNOWN   # 正在确认的候选状态
    candidate_count: int = 0
    last_confidence: float = 0.0
    last_update: float = 0.0
    total_frames: int = 0
    confirmed_frames: int = 0

    def observe(self, label: str, confidence: float) -> bool:
        """喂入一帧检测结果；返回本帧是否确认了状态翻转（需要发布放行）。"""
        self.total_frames += 1
        self.last_update = time.monotonic()
        if confidence < self.min_confidence:
            # 低置信度帧不参与确认，但也不清空已有候选（防止偶发低分打断确认）
            return False
        self.last_confidence = confidence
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
            self.confirmed_frames += 1
            # on_image 传入的是短标签 open/closed，直接比较
            return self.state == STATE_OPEN
        return False

    def to_dict(self) -> dict:
        return {
            "gate_id": self.gate_id,
            "state": self.state,
            "candidate": self.candidate,
            "candidate_count": self.candidate_count,
            "confidence": round(self.last_confidence, 3),
            "stale_s": round(time.monotonic() - self.last_update, 2)
            if self.last_update
            else None,
            "frames": self.total_frames,
            "confirmed": self.confirmed_frames,
        }


class _ScalarIndex:
    """Wrap a scalar to support [0] indexing like ultralytics tensors."""
    def __init__(self, val): self.val = val
    def __getitem__(self, idx): return self.val
    def __int__(self): return int(self.val)
    def __float__(self): return float(self.val)

class OnnxDetection:
    """ONNX Runtime YOLO 推理结果，字段命名对齐 ultralytics boxes。"""

    def __init__(self, cls: int, conf: float, xyxy: tuple[int, int, int, int]):
        self.cls = _ScalarIndex(cls)
        self.conf = _ScalarIndex(conf)
        self.xyxy = (xyxy,)


class OnnxResults:
    def __init__(self, detections: list[OnnxDetection], names: dict[int, str]):
        self.boxes = detections
        self.names = names


class OnnxYolo:
    """用 onnxruntime 跑 YOLO ONNX，供容器/离线环境替代 ultralytics+torch。"""

    CLASS_NAMES = [
        "gate_left_open", "gate_left_closed",
        "gate_right_open", "gate_right_closed",
    ]

    def __init__(self, model_path: str, imgsz: int = 640):
        try:
            import onnxruntime as ort
        except ImportError as exc:
            raise RuntimeError("onnxruntime 未安装，无法加载 ONNX 模型") from exc
        self.session = ort.InferenceSession(
            model_path, providers=["CPUExecutionProvider"]
        )
        self.input_name = self.session.get_inputs()[0].name
        self.imgsz = imgsz
        self.names = {idx: name for idx, name in enumerate(self.CLASS_NAMES)}

    def _letterbox(self, frame):
        h, w = frame.shape[:2]
        scale = min(self.imgsz / h, self.imgsz / w)
        resized_h, resized_w = int(h * scale), int(w * scale)
        pad_h = (self.imgsz - resized_h) // 2
        pad_w = (self.imgsz - resized_w) // 2
        import cv2 as cv

        resized = cv.resize(frame, (resized_w, resized_h), interpolation=cv.INTER_LINEAR)
        padded = cv.copyMakeBorder(
            resized,
            pad_h,
            self.imgsz - resized_h - pad_h,
            pad_w,
            self.imgsz - resized_w - pad_w,
            cv.BORDER_CONSTANT,
            value=(114, 114, 114),
        )
        rgb = cv.cvtColor(padded, cv.COLOR_BGR2RGB)
        tensor = rgb.transpose(2, 0, 1).astype("float32") / 255.0
        return tensor[None, ...], scale, pad_w, pad_h

    @staticmethod
    def _xywh_to_xyxy(cx, cy, w, h, scale, pad_w, pad_h):
        cx = (cx - pad_w) / scale
        cy = (cy - pad_h) / scale
        w = w / scale
        h = h / scale
        x1 = int(cx - w * 0.5)
        y1 = int(cy - h * 0.5)
        x2 = int(cx + w * 0.5)
        y2 = int(cy + h * 0.5)
        return x1, y1, x2, y2

    def predict(self, source=None, conf: float = 0.5, **kwargs):
        frame = source if source is not None else kwargs.get("source")
        import numpy as np

        tensor, scale, pad_w, pad_h = self._letterbox(frame)
        output = self.session.run(None, {self.input_name: tensor})[0]
        detections: list[OnnxDetection] = []
        if output.ndim == 3 and output.shape[1] in (4 + len(self.CLASS_NAMES), len(self.CLASS_NAMES) + 4):
            # YOLOv8/v11 ONNX 常见输出：[1, 4+nc, num_anchors]
            if output.shape[1] == 4 + len(self.CLASS_NAMES):
                boxes = output[0, :4, :]
                scores = output[0, 4:, :]
            else:
                boxes = output[0, 4:, :]
                scores = output[0, :4, :]
            num_anchors = min(boxes.shape[1], scores.shape[1])
            for idx in range(num_anchors):
                class_scores = scores[:, idx]
                cls_id = int(np.argmax(class_scores))
                score = float(class_scores[cls_id])
                if score < conf:
                    continue
                cx, cy, w, h = [float(v) for v in boxes[:, idx]]
                detections.append(
                    OnnxDetection(cls_id, score, self._xywh_to_xyxy(cx, cy, w, h, scale, pad_w, pad_h))
                )
        elif output.ndim == 3 and output.shape[2] in (4 + len(self.CLASS_NAMES), len(self.CLASS_NAMES) + 4):
            # 兼容部分导出器：[1, num_anchors, 4+nc]
            if output.shape[2] == 4 + len(self.CLASS_NAMES):
                boxes = output[0, :, :4]
                scores = output[0, :, 4:]
            else:
                boxes = output[0, :, 4:]
                scores = output[0, :, :4]
            for idx in range(boxes.shape[0]):
                class_scores = scores[idx]
                cls_id = int(np.argmax(class_scores))
                score = float(class_scores[cls_id])
                if score < conf:
                    continue
                cx, cy, w, h = [float(v) for v in boxes[idx]]
                detections.append(
                    OnnxDetection(cls_id, score, self._xywh_to_xyxy(cx, cy, w, h, scale, pad_w, pad_h))
                )
        return [OnnxResults(detections, self.names)]



class GateDetectorNode(Node):
    def __init__(self):
        super().__init__("gate_detector")

        # ---------------- 参数 ----------------
        self.declare_parameter("model_path", "")
        self.declare_parameter("image_topic", "/gate/perception/image_in")
        self.declare_parameter("gate_open_topic", "/gate/open")
        self.declare_parameter("confirm_frames", 5)
        self.declare_parameter("min_confidence", 0.5)
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("class_names", ["gate_open", "gate_closed"])

        model_path = self.get_parameter("model_path").value
        image_topic = self.get_parameter("image_topic").value
        gate_open_topic = self.get_parameter("gate_open_topic").value
        self.confirm_frames = int(self.get_parameter("confirm_frames").value)
        self.min_confidence = float(self.get_parameter("min_confidence").value)
        self.publish_debug = bool(self.get_parameter("publish_debug_image").value)
        self.class_names = list(self.get_parameter("class_names").value)

        if not model_path:
            self.get_logger().fatal("model_path 未配置：指向训练产出的 .pt/.onnx 模型")
            raise SystemExit(2)

        if YOLO is not None:
            self.model = YOLO(model_path)
        elif model_path.lower().endswith(".onnx"):
            try:
                self.model = OnnxYolo(model_path)
                self.get_logger().warn(
                    "ultralytics/torch 不可用，已切换到 onnxruntime ONNX 推理路径"
                )
            except Exception as exc:
                self.get_logger().fatal(f"ONNX 模型加载失败: {exc}")
                raise SystemExit(3)
        else:
            self.get_logger().fatal(
                "ultralytics/torch 不可用，且当前模型不是 .onnx；请改用 ONNX 模型或安装完整训练栈"
            )
            raise SystemExit(3)

        self.get_logger().info(
            f"模型加载完成: {model_path}, classes={self.model.names}"
        )

        self.bridge = CvBridge() if CvBridge else None
        if self.bridge is None:
            self.get_logger().warn("cv_bridge 不可用：无法订阅图像话题（仅离线测试）")

        # class_names 约定为 [gate_left_open, gate_left_closed,
        #                     gate_right_open, gate_right_closed]（与训练数据类别一致），
        # 状态机按"位置"分组：left / right，与地图 gate_id 对齐。
        # 若模型只输出 gate_open/gate_closed（不区分左右），则退化为单状态机
        # gate_id="front"，由下游按当前接近的闸机决定放行目标。
        self.gates: dict[str, GateState] = {}
        for name in self.class_names:
            parts = name.split("_")
            if len(parts) >= 3 and parts[1] in ("left", "right"):
                gate_id = parts[1]
            else:
                gate_id = "front"
            self.gates[gate_id] = GateState(
                gate_id=gate_id,
                confirm_frames=self.confirm_frames,
                min_confidence=self.min_confidence,
            )

        self.pub_gate = self.create_publisher(String, gate_open_topic, 10)
        self.pub_status = self.create_publisher(String, "/gate/perception/status", 10)
        self.pub_debug = self.create_publisher(
            Image, "/gate/perception/debug", qos_profile_sensor_data
        )

        if self.bridge is not None:
            self.create_subscription(
                Image, image_topic, self.on_image, qos_profile_sensor_data
            )

        self.create_service(Trigger, "/gate/perception/reset", self.on_reset)
        self.create_timer(1.0, self.publish_status)

        self.get_logger().info(
            f"闸机感知就绪: gates={list(self.gates)}, confirm_frames={self.confirm_frames}, "
            f"min_confidence={self.min_confidence}"
        )

    # ---------------- 回调 ----------------
    def on_image(self, msg: Image):
        if self.bridge is None:
            return
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        results = self.model.predict(
            source=frame, verbose=False, conf=self.min_confidence, device="cpu"
        )
        debug = frame.copy()
        if results:
            for box in results[0].boxes:
                cls_id = int(box.cls[0])
                conf = float(box.conf[0])
                name = self.model.names[cls_id]
                # 解析类别名 → (gate_id, state_label)
                # 支持 gate_left_open / gate_left_closed / gate_right_open / gate_right_closed
                # 或 gate_open / gate_closed（单闸机，gate_id="front"）
                parts = name.split("_")
                if len(parts) >= 3 and parts[1] in ("left", "right"):
                    gate_id = parts[1]
                    state_label = parts[2]  # "open" 或 "closed"
                else:
                    gate_id = "front"
                    state_label = parts[1] if len(parts) >= 2 else parts[0]
                x1, y1, x2, y2 = (int(v) for v in box.xyxy[0])
                state = self.gates.get(gate_id)
                if state is None:
                    continue
                released = state.observe(state_label, conf)
                if released:
                    out = String()
                    out.data = gate_id
                    self.pub_gate.publish(out)
                    self.get_logger().info(f"闸机确认开启，发布放行: {gate_id}")
                if self.publish_debug:
                    color = (0, 200, 0) if state_label == "open" else (0, 0, 220)
                    cv2.rectangle(debug, (x1, y1), (x2, y2), color, 2)
                    cv2.putText(
                        debug, f"{gate_id}:{state_label} {conf:.2f} [{state.state}]",
                        (x1, max(20, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2,
                    )
        if self.publish_debug and self.bridge is not None:
            self.pub_debug.publish(self.bridge.cv2_to_imgmsg(debug, encoding="bgr8"))

    def publish_status(self):
        payload = {
            "ts": time.time(),
            "gates": {gid: st.to_dict() for gid, st in self.gates.items()},
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.pub_status.publish(msg)

    def on_reset(self, request, response):
        for st in self.gates.values():
            st.state = STATE_UNKNOWN
            st.candidate = STATE_UNKNOWN
            st.candidate_count = 0
        response.success = True
        response.message = "gate states reset"
        return response


def main(args=None):
    rclpy.init(args=args)
    node = GateDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
