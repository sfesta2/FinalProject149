import base64
import binascii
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
SETTLE_NS = 400_000_000


class StickerCamera:
    def __init__(self, node, local=True):
        self.node = node
        self.log = node.get_logger()
        self.local = local
        self.worker = None
        self.ptz = node.create_publisher(Vector3, "/cmd_ptz_angle", 1)
        self.subscription = None
        node.create_service(Trigger, "/maze/retry_photo", self.retry)
        self.pan = HOME[0]
        self.latest = None
        self.paused = False

    def receive(self, msg):
        result = json.loads(msg.data)
        stamp = result["stamp_ns"]
        now = self.node.get_clock().now().nanoseconds
        age_ms = (now - stamp) / 1e6
        self.received += 1
        if stamp <= self.started_ns or stamp > now:
            self.rejected += 1
            self.log.warning(f"[stickers] target={self.target} frame outside this stop "
                             f"age_ms={age_ms:.0f}", throttle_duration_sec=2)
            return
        if result["selected"] is None:
            self.empty += 1
            if stamp <= self.after or age_ms > 1000:
                self.rejected += 1
                reason = "delayed" if age_ms > 1000 else "pan settling"
                self.log.info(f"[stickers] skipping empty frame ({reason}) age_ms={age_ms:.0f}",
                              throttle_duration_sec=2)
                return
        # Preserve the first hit even if an empty frame arrives before the mission ticks.
        if self.latest is None or self.latest["selected"] is None:
            self.latest = result

    def start(self, target=None):
        self.target = target
        self.paused = False
        self.latest = None
        self.received = self.empty = self.rejected = 0
        self.direction = 1
        self.deadline = time.monotonic() + 30
        self.started_ns = self.node.get_clock().now().nanoseconds
        self.point(HOME[0])
        self.after = self.started_ns + SETTLE_NS
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        topic = "~/local_stickers" if self.local else "/maze/stickers"
        self.subscription = self.node.create_subscription(String, topic, self.receive, qos)
        self.log.info(f"[stickers] search started target={target} topic={self.subscription.topic_name}")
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
            self.start(self.target)
        return response

    def point(self, pan):
        pan = max(PAN_MIN, min(PAN_MAX, pan))
        if pan != self.pan:
            self.ptz.publish(Vector3(x=pan, y=HOME[1], z=0.0))
            self.log.info(f"[stickers] pan command x={pan:.1f} y={HOME[1]:.1f}")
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
        self.log.warning(f"[stickers] {reason} target={self.target} results={self.received} "
                         f"empty={self.empty} rejected={self.rejected}. Run /maze/retry_photo to retry.")
        return "PHOTO_PAUSED", None

    def step(self, state):
        if self.paused:
            return "PHOTO_PAUSED", None
        result, self.latest = self.latest, None
        if result is not None and result["selected"] is not None:
            box = result["selected"]
            try:
                photo = self.annotate(result.get("jpeg"), box)
            except cv2.error as error:
                self.log.warning(f"[stickers] could not annotate detection: {error}")
                photo = None
            age_ms = (self.node.get_clock().now().nanoseconds - result["stamp_ns"]) / 1e6
            self.log.info(f"[stickers] target={self.target} found={box['class']} "
                          f"confidence={box['confidence']:.3f} center={box['center_px']} "
                          f"age_ms={age_ms:.0f} photo={'yes' if photo else 'missing'} -> navigation")
            self.stop()
            return "CHECK_TARGET", photo

        if self.worker is not None:
            code = self.worker.poll()
            if code is not None:
                return self.pause(f"Local YOLO exited with code {code}")
        if time.monotonic() >= self.deadline:
            return self.pause("Sticker unconfirmed")
        if result is not None:
            self.sweep()
        elif self.received == 0:
            self.log.info(f"[stickers] target={self.target} waiting for first detector result",
                          throttle_duration_sec=5)
        return "SEARCH_STICKER", None

    def annotate(self, jpeg, box):
        if not jpeg:
            self.log.warning("[stickers] detection arrived without its camera JPEG")
            return None
        try:
            data = base64.b64decode(jpeg, validate=True)
            image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR) if data else None
        except (binascii.Error, ValueError, cv2.error):
            image = None
        if image is None:
            self.log.warning("[stickers] could not decode detection JPEG")
            return None
        x1, y1, x2, y2 = map(round, box["xyxy"])
        cx, cy = map(round, box["center_px"])
        cv2.rectangle(image, (x1, y1), (x2, y2), (50, 220, 70), 2)
        cv2.drawMarker(image, (cx, cy), (50, 220, 70), cv2.MARKER_CROSS, 10)
        cv2.putText(image, f"{box['class']} ({cx}, {cy})", (x1, max(18, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (50, 220, 70), 2)
        ok, encoded = cv2.imencode(".jpg", image)
        if not ok:
            self.log.warning("[stickers] could not encode annotated photo")
            return None
        return encoded.tobytes()
