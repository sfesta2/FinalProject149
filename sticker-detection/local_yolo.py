"""Run the photo-stop detector on the ROS computer."""
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from detect import CLASSES, CenterTracker, overlap
from ros_camera import relay_target


class StickerDetector:
    def __init__(self, model=None, confidence=0.40, iou=0.45):
        model = model or Path(__file__).with_name("stickers.onnx")
        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        self.session = ort.InferenceSession(
            str(model), options, providers=["CPUExecutionProvider"]
        )
        inp = self.session.get_inputs()[0]
        self.input_name = inp.name
        self.height, self.width = map(int, inp.shape[-2:])
        self.confidence, self.iou = confidence, iou

    def detect(self, frame):
        h, w = frame.shape[:2]
        scale = min(self.width / w, self.height / h)
        tw, th = max(1, round(w * scale)), max(1, round(h * scale))
        xpad, ypad = (self.width - tw) // 2, (self.height - th) // 2
        rgb = np.full((self.height, self.width, 3), 114, np.uint8)
        rgb[ypad : ypad + th, xpad : xpad + tw] = cv2.resize(frame, (tw, th))[
            :, :, ::-1
        ]
        tensor = (
            np.ascontiguousarray(rgb.transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
        )
        predictions = self.session.run(None, {self.input_name: tensor})[0][0].T
        categories = predictions[:, 4:].argmax(axis=1)
        scores = predictions[np.arange(len(categories)), 4 + categories]
        ids = np.flatnonzero(scores >= self.confidence)
        ordered = ids[np.argsort(-scores[ids])]
        result = []
        for idx in ordered:
            cx, cy, bw, bh = predictions[idx, :4]
            box = np.array(
                [
                    (cx - bw / 2 - xpad) * w / tw,
                    (cy - bh / 2 - ypad) * h / th,
                    (cx + bw / 2 - xpad) * w / tw,
                    (cy + bh / 2 - ypad) * h / th,
                ]
            )
            box = np.clip(box, [0, 0, 0, 0], [w, h, w, h]).tolist()
            label = CLASSES[categories[idx]]
            if box[2] <= box[0] or box[3] <= box[1]:
                continue
            if any(
                d["class"] == label and overlap(box, d["xyxy"]) > self.iou
                for d in result
            ):
                continue
            cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
            result.append(
                {
                    "class": label,
                    "confidence": round(float(scores[idx]), 4),
                    "xyxy": [round(v, 2) for v in box],
                    "center_px": [round(cx, 2), round(cy, 2)],
                    "offset_px": [round(cx - w / 2, 2), round(cy - h / 2, 2)],
                }
            )
        return result


def main(topic):
    tracker = CenterTracker(horizontal_only=True)
    last_stamp = 0

    def infer(jpeg, stamp):
        nonlocal tracker, last_stamp
        frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if not 0 < stamp - last_stamp <= 10**9:
            tracker = CenterTracker(horizontal_only=True)
        last_stamp = stamp
        h, w = frame.shape[:2]
        state = tracker.update(detector.detect(frame), w, h)
        return {key: state[key] for key in
                ("frame_size", "detections", "selected", "aligned", "centered_frames", "found")}

    rclpy.init(args=[])
    node = rclpy.create_node("local_sticker_detector")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(String, topic, qos)
    try:
        started = time.monotonic()
        detector = StickerDetector()
        node.get_logger().info(f"[stickers] ONNX ready in {time.monotonic()-started:.2f}s "
                               f"confidence={detector.confidence:.2f} topic={topic}")
        deadline = time.monotonic() + 5
        while not publisher.get_subscription_count() and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
        if not publisher.get_subscription_count():
            node.get_logger().warning(f"[stickers] navigation subscription unavailable on {topic}")
            return
        relay_target(node, qos, publisher, publisher.get_subscription_count, infer)
    except Exception as error:
        if rclpy.ok():
            node.get_logger().error(f"[stickers] local detector failed: {error}")
        raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1])
