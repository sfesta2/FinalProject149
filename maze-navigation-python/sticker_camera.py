import base64
import binascii
import json
import math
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
MAX_FRAME_AGE_NS = 2_000_000_000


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
        self.detection = None

    @staticmethod
    def boxes(result):
        boxes = list(result.get("detections") or [])
        selected = result.get("selected")
        if selected is not None and selected not in boxes:
            boxes.append(selected)  # Support older external detectors too.
        valid = []
        for box in boxes:
            try:
                x1, y1, x2, y2 = box["xyxy"]
                cx, cy = box["center_px"]
                confidence = float(box["confidence"])
                if (isinstance(box["class"], str) and box["class"] and
                        0.40 <= confidence <= 1 and x2 > x1 and y2 > y1 and
                        all(math.isfinite(v) for v in (x1, y1, x2, y2, cx, cy))):
                    valid.append({**box, "confidence": confidence})
            except (KeyError, TypeError, ValueError):
                continue
        return valid

    def candidate(self, result):
        return max((box for box in self.boxes(result) if box["class"] not in self.used_classes),
                   key=lambda box: box["confidence"], default=None)

    def receive(self, msg):
        self.received += 1
        try:
            result = json.loads(msg.data)
            stamp = result["stamp_ns"]
            if type(stamp) is not int or not isinstance(result.get("detections", []), list):
                raise ValueError("Invalid detector envelope")
        except (json.JSONDecodeError, KeyError, TypeError, ValueError):
            self.rejected += 1
            self.log.warning("[stickers] invalid detector result", throttle_duration_sec=2)
            return
        now = self.node.get_clock().now().nanoseconds
        age_ms = (now - stamp) / 1e6
        if (stamp <= self.started_ns or stamp > now or stamp <= self.after or
                now - stamp > MAX_FRAME_AGE_NS or stamp <= self.last_stamp):
            self.rejected += 1
            self.log.info(f"[stickers] target={self.target} skipping stale, repeated or unsettled "
                          f"frame age_ms={age_ms:.0f}", throttle_duration_sec=2)
            return
        self.last_stamp = stamp
        self.deadline = time.monotonic() + 30  # Camera/detector inactivity watchdog.
        if not self.boxes(result):
            self.empty += 1
        # A duplicate class must not hide a new class arriving before the next mission tick.
        if self.latest is None or self.candidate(self.latest) is None:
            self.latest = result

    def start(self, target=None, used_classes=(), target_number=None):
        self.target = target
        self.target_number = target_number
        self.used_classes = frozenset(used_classes)
        self.detection = None
        self.paused = False
        self.latest = None
        self.received = self.empty = self.rejected = 0
        self.direction = 1
        self.deadline = time.monotonic() + 30
        self.started_ns = self.node.get_clock().now().nanoseconds
        self.last_stamp = self.started_ns
        self.point(HOME[0])
        self.after = self.started_ns + SETTLE_NS
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        topic = "~/local_stickers" if self.local else "/maze/stickers"
        self.subscription = self.node.create_subscription(String, topic, self.receive, qos)
        self.log.info(f"[stickers] search started target={target} used_classes={sorted(self.used_classes)} "
                      f"topic={self.subscription.topic_name}")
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
            self.start(self.target, self.used_classes, self.target_number)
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
        if result is not None:
            box = self.candidate(result)
        else:
            box = None
        if box is not None:
            try:
                photo = self.annotate(result.get("jpeg"), box, self.boxes(result))
            except cv2.error as error:
                self.log.warning(f"[stickers] could not annotate detection: {error}")
                photo = None
            if photo is not None:
                self.detection = {"class": box["class"], "confidence": box["confidence"],
                                  "detections": self.boxes(result)}
                age_ms = (self.node.get_clock().now().nanoseconds - result["stamp_ns"]) / 1e6
                self.log.info(f"[stickers] target={self.target} found={box['class']} "
                              f"confidence={box['confidence']:.3f} center={box['center_px']} "
                              f"age_ms={age_ms:.0f} annotated_photo=yes -> navigation")
                self.stop()
                return "CHECK_TARGET", photo
            self.log.warning("[stickers] photo unavailable; target remains pending, continuing search",
                             throttle_duration_sec=2)
        elif result is not None and self.boxes(result):
            labels = sorted({b["class"] for b in self.boxes(result)})
            self.log.info(f"[stickers] target={self.target} duplicate classes={labels}; continuing sweep",
                          throttle_duration_sec=2)

        if self.worker is not None:
            code = self.worker.poll()
            if code is not None:
                return self.pause(f"Local YOLO exited with code {code}")
        if time.monotonic() >= self.deadline:
            return self.pause("No fresh detector frames for 30 seconds")
        if result is not None:
            self.sweep()
        elif self.received == 0:
            self.log.info(f"[stickers] target={self.target} waiting for first detector result",
                          throttle_duration_sec=5)
        return "SEARCH_STICKER", None

    def annotate(self, jpeg, box, detections=None):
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
        height, width = image.shape[:2]
        for detection in detections or [box]:
            x1, y1, x2, y2 = map(round, detection["xyxy"])
            colour = (50, 220, 70) if detection == box else (40, 190, 255)
            cv2.rectangle(image, (x1, y1), (x2, y2), colour, 2)
            label = f"{detection['class']} {detection['confidence']:.0%}"
            # Keep labels inside the picture, even for stickers on the frame edge.
            text_width = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .55, 1)[0][0]
            origin = (max(0, min(x1, width - text_width - 2)), max(18, min(height - 4, y1 - 5)))
            cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, .55, colour, 1, cv2.LINE_AA)
        title = (f"Target {self.target_number}: " if self.target_number is not None else "Target: ")
        title += f"{box['class']} {box['confidence']:.0%}"
        cv2.rectangle(image, (0, 0), (width, 30), (15, 25, 15), -1)
        cv2.putText(image, title, (6, 21), cv2.FONT_HERSHEY_SIMPLEX, .6, (50, 220, 70), 1, cv2.LINE_AA)
        ok, encoded = cv2.imencode(".jpg", image)
        if not ok:
            self.log.warning("[stickers] could not encode annotated photo")
            return None
        return encoded.tobytes()
