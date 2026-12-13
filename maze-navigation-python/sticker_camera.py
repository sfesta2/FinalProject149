import base64
import json
import time

import cv2
import numpy as np
from geometry_msgs.msg import Vector3
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


HOME = (80.0, -75.0)


class StickerCamera:
    def __init__(self, node):
        self.node = node
        self.ptz = node.create_publisher(Vector3, "/cmd_ptz_angle", 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(String, "/maze/stickers", self.receive, qos)
        node.create_service(Trigger, "/maze/retry_photo", self.retry)
        self.angles = HOME
        self.latest = None
        self.active = self.paused = False

    def receive(self, msg):
        if self.active:
            self.latest = json.loads(msg.data)

    def start(self):
        self.active, self.paused = True, False
        self.latest = None
        self.streak = 0
        self.deadline = time.monotonic() + 15
        self.after = self.node.get_clock().now().nanoseconds + 400_000_000

    def retry(self, request, response):
        response.success = self.paused
        response.message = "Retrying photo" if self.paused else "No paused photo"
        if self.paused:
            self.start()
        return response

    def point(self, pan, tilt):
        angles = (max(-90.0, min(90.0, pan)), max(-90.0, min(20.0, tilt)))
        if angles != self.angles:
            self.ptz.publish(Vector3(x=angles[0], y=angles[1], z=0.0))
            self.angles = angles
            self.after = self.node.get_clock().now().nanoseconds + 400_000_000

    def step(self, state):
        if self.paused:
            return "PHOTO_PAUSED", None
        if time.monotonic() >= self.deadline:
            self.active, self.paused = False, True
            self.node.get_logger().warning("Sticker unconfirmed. Run /maze/retry_photo to retry.")
            return "PHOTO_PAUSED", None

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
            return "SEARCH_STICKER", None

        if not result["aligned"]:
            self.streak = 0
            w, h = result["frame_size"]
            dx, dy = box["offset_px"]
            # Move only the axes outside the detector's 5% center tolerance.
            pan_step = max(-5, min(5, 35 * dx / w)) if abs(dx) > 0.05 * w else 0
            tilt_step = max(-5, min(5, 35 * dy / h)) if abs(dy) > 0.05 * h else 0
            self.point(self.angles[0] + pan_step, self.angles[1] - tilt_step)
            return "ALIGN_STICKER", None

        # Count only fresh frames for this stop, even if tracking began while driving.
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
        self.active = False
        self.point(*HOME)
        return "CHECK_TARGET", encoded.tobytes()
