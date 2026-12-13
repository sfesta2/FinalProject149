"""Camera relay run on the ROS host by service.py over SSH."""
import base64
import fcntl
import json
from pathlib import Path
import os
import select
import signal
import subprocess
import struct
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node("sticker_camera_relay")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    frame = None

    def receive(msg):
        nonlocal frame
        frame = msg

    def navigation_running():
        endpoints = node.get_subscriptions_info_by_topic("/maze/stickers")
        return any(endpoint.node_name == "maze_robot" for endpoint in endpoints)

    # Only one process may publish detections for a domain on this Linux host.
    lock_dir = Path.home() / ".cache" / "maze-stickers"
    lock_dir.mkdir(parents=True, exist_ok=True)
    domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    lease = (lock_dir / f"relay-{domain}.lock").open("a")
    watch = sys.argv[1:] == ["--watch"]
    stamp, jpeg = 0, None
    last_send = 0.0
    navigation = None
    try:
        while True:
            if not rclpy.ok():
                return
            if watch and select.select([sys.stdin.buffer], [], [], 0)[0]:
                return  # Desktop disconnected while idle.
            if not watch or navigation_running():
                try:
                    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    if not watch:
                        raise RuntimeError("A sticker relay is already running in this ROS domain.")
            rclpy.spin_once(node, timeout_sec=0.5)

        import cv2
        from cv_bridge import CvBridge
        from sensor_msgs.msg import Image
        bridge = CvBridge()
        publisher = node.create_publisher(String, "/maze/stickers", qos)
        node.create_subscription(Image, "/camera/image_raw", receive, qos)
        if watch:
            sys.stdout.buffer.write(b"READY\n")
            sys.stdout.buffer.flush()
        elif len(sys.argv) > 1:
            entry = Path(sys.argv[1]).expanduser() / "maze-navigation-python" / "robot.py"
            if not entry.is_file():
                raise FileNotFoundError(entry)
            discovery = time.monotonic() + 1.0
            while time.monotonic() < discovery:
                rclpy.spin_once(node, timeout_sec=0.1)
                if "maze_robot" in node.get_node_names():
                    raise RuntimeError("Navigation is already running. Omit --nav-dir to use preview mode.")
            navigation = subprocess.Popen([sys.executable, str(entry), "--stickers"],
                                          stdin=subprocess.DEVNULL, stdout=sys.stderr)
        for reply in sys.stdin.buffer:
            if watch and not navigation_running():
                break
            if navigation is not None and navigation.poll() is not None:
                raise RuntimeError(f"Navigation exited with code {navigation.returncode}")
            # The desktop replies to the previous JPEG before requesting another.
            result = json.loads(reply)
            if result is not None and jpeg is not None:
                result["stamp_ns"] = stamp
                if result["found"] and publisher.get_subscription_count():
                    result["jpeg"] = base64.b64encode(jpeg).decode("ascii")
                publisher.publish(String(data=json.dumps(result)))
            jpeg = None
            time.sleep(max(0.0, last_send + 0.1 - time.monotonic()))
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
                if frame is None:
                    continue
                ts = frame.header.stamp
                new_stamp = ts.sec * 10**9 + ts.nanosec
                if new_stamp > stamp:
                    stamp = new_stamp
                    image = bridge.imgmsg_to_cv2(frame, desired_encoding="bgr8")
                    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    if ok:
                        jpeg = encoded.tobytes()
                    break
                frame = None
            payload = jpeg or b""
            sys.stdout.buffer.write(struct.pack("!QI", stamp, len(payload)) + payload)
            sys.stdout.buffer.flush()
            last_send = time.monotonic()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        if navigation is not None and navigation.poll() is None:
            navigation.send_signal(signal.SIGINT)
            navigation.wait(timeout=4)
        lease.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
