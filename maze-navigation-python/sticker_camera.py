import base64
import json
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np
from geometry_msgs.msg import Vector3
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


DETECTOR_DIR = Path(__file__).resolve().parents[1] / "sticker-detection"
HOME = (80.0, -75.0)
PAN_MIN = max(-90.0, HOME[0] - 45.0)
PAN_MAX = min(90.0, HOME[0] + 45.0)
SCAN_STEP = 10.0
PAN_GAIN = 35.0
SETTLE_NS = 400_000_000


class StickerCamera:
    def __init__(self, node, local=True):
        self.node = node
        self.local = local
        self.worker = None
        self.ptz = node.create_publisher(Vector3, "/cmd_ptz_angle", 1)
        self.subscription = None
        node.create_service(Trigger, "/maze/retry_photo", self.retry)
        self.pan = HOME[0]
        self.latest = None
        self.paused = False

    def receive(self, msg):
        self.latest = json.loads(msg.data)

    def start(self):
        self.paused = False
        self.latest = None
        self.streak = 0
        self.direction = 1
        self.deadline = time.monotonic() + 30
        self.point(HOME[0])
        self.after = self.node.get_clock().now().nanoseconds + SETTLE_NS
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        topic = "~/local_stickers" if self.local else "/maze/stickers"
        self.subscription = self.node.create_subscription(String, topic, self.receive, qos)
        if self.local:
            python = DETECTOR_DIR / ".venv-vm/bin/python"
            try:
                self.worker = subprocess.Popen(
                    [str(python) if python.is_file() else sys.executable,
                     str(DETECTOR_DIR / "local_yolo.py"), self.subscription.topic_name],
                    start_new_session=True)
            except OSError as error:
                self.pause(f"Could not start local YOLO: {error}")

    def stop(self):
        self.paused = False
        if self.worker is not None:
            if self.worker.poll() is None:
                self.worker.terminate()
                try:
                    self.worker.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.worker.kill()
                    self.worker.wait()
            self.worker = None
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
            self.subscription = None
            self.point(HOME[0])
        self.latest = None

    def retry(self, request, response):
        response.success = self.paused
        response.message = "Retrying photo" if self.paused else "No paused photo"
        if self.paused:
            self.start()
        return response

    def point(self, pan):
        pan = max(PAN_MIN, min(PAN_MAX, pan))
        if pan != self.pan:
            self.ptz.publish(Vector3(x=pan, y=HOME[1], z=0.0))
            self.pan = pan
            self.after = self.node.get_clock().now().nanoseconds + SETTLE_NS

    def sweep(self):
        if self.pan >= PAN_MAX:
            self.direction = -1
        elif self.pan <= PAN_MIN:
            self.direction = 1
        self.point(self.pan + self.direction * SCAN_STEP)

    def pause(self, reason):
        self.stop()
        self.paused = True
        self.node.get_logger().warning(f"{reason}. Run /maze/retry_photo to retry.")
        return "PHOTO_PAUSED", None

    def step(self, state):
        if self.paused:
            return "PHOTO_PAUSED", None
        if self.worker is not None and self.worker.poll() is not None:
            return self.pause("Local YOLO exited. Check the detector error and VM setup")
        if time.monotonic() >= self.deadline:
            return self.pause("Sticker unconfirmed")

        result, self.latest = self.latest, None
        if result is None:
            return ("SEARCH_STICKER" if state == "PHOTO_PAUSED" else state), None
        stamp = result["stamp_ns"]
        now = self.node.get_clock().now().nanoseconds
        if stamp <= self.after or not 0 <= now - stamp <= 10**9:
            return state, None
        self.after = stamp
        box = result["selected"]
        if box is None:
            self.streak = 0
            self.sweep()
            return "SEARCH_STICKER", None

        if not result["aligned"]:
            self.streak = 0
            dx = box["offset_px"][0]
            pan_step = max(-5.0, min(5.0, PAN_GAIN * dx / result["frame_size"][0]))
            self.point(self.pan + pan_step)
            return "ALIGN_STICKER", None

        # Ignore frames acquired before the most recent pan settled.
        self.streak = min(self.streak + 1, result["centered_frames"])
        if self.streak < 5 or not result.get("jpeg"):
            return "ALIGN_STICKER", None

        jpeg = base64.b64decode(result["jpeg"])
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return "ALIGN_STICKER", None
        x1, y1, x2, y2 = map(round, box["xyxy"])
        cx, cy = map(round, box["center_px"])
        cv2.rectangle(image, (x1, y1), (x2, y2), (50, 220, 70), 2)
        cv2.drawMarker(image, (cx, cy), (50, 220, 70), cv2.MARKER_CROSS, 10)
        cv2.putText(image, f"{box['class']} ({cx}, {cy})", (x1, max(18, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (50, 220, 70), 2)
        ok, encoded = cv2.imencode(".jpg", image)
        if not ok:
            raise RuntimeError("Could not encode sticker photo")
        self.stop()
        return "CHECK_TARGET", encoded.tobytes()
