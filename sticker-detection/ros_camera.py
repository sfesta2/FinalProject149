"""Read photo-stop camera frames locally or relay them to a desktop preview."""
import argparse
import base64
import fcntl
import json
import os
from pathlib import Path
import select
import signal
import struct
import subprocess
import sys
import time
from urllib.parse import urlsplit
from urllib.request import urlopen

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def snapshot_url(node):
    """The Yahboom driver can remain advertised while its MJPEG stream is offline."""
    from rcl_interfaces.srv import GetParameters
    client = node.create_client(GetParameters, "/esp32_ip_camera_publisher/get_parameters")
    try:
        if client.wait_for_service(timeout_sec=0.3):
            reply = client.call_async(GetParameters.Request(names=["camera_url"]))
            rclpy.spin_until_future_complete(node, reply, timeout_sec=0.5)
            if reply.done() and not reply.exception() and reply.result().values:
                url = urlsplit(reply.result().values[0].string_value)
                if url.scheme == "http" and url.hostname and url.path.rstrip("/") == "/stream":
                    return f"http://{url.hostname}:{(url.port or 81) - 1}/capture"
    finally:
        node.destroy_client(client)


def relay_target(node, qos, publisher, requested, infer=None):
    import cv2
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image

    latest = None
    def receive(msg):
        nonlocal latest
        latest = msg

    sub = node.create_subscription(Image, "/camera/image_raw", receive, qos)
    bridge = CvBridge()
    stamp = 0
    log = node.get_logger()
    log.info("[stickers] subscribed to /camera/image_raw")
    last_frame = time.monotonic()
    next_snapshot = time.monotonic() + 1
    url = None
    snapshot_stamp = None
    try:
        while rclpy.ok() and requested():
            if time.monotonic() - last_frame > 3:
                log.warning(f"[stickers] no usable camera frame for {time.monotonic()-last_frame:.1f}s "
                            f"snapshot_endpoint={'configured' if url else 'unavailable'}",
                            throttle_duration_sec=5)
            if infer is None and select.select([sys.stdin.buffer], [], [], 0)[0]:
                return False  # EOF from desktop; it only replies after a frame.
            rclpy.spin_once(node, timeout_sec=0.1)
            jpeg = None
            if latest is not None:
                msg, latest = latest, None
                ts = msg.header.stamp
                frame_stamp = ts.sec * 10**9 + ts.nanosec
                if frame_stamp > stamp:
                    image = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    if ok:
                        stamp, jpeg = frame_stamp, encoded.tobytes()
                        source = "/camera/image_raw"
                        next_snapshot = time.monotonic() + 1
            if jpeg is None and time.monotonic() >= next_snapshot:
                if url is None:
                    url = snapshot_url(node)
                next_snapshot = time.monotonic() + (0.2 if url else 3)
                if url and requested():
                    # Use the ROS request time for the robot's pan-settle cutoff.
                    request_stamp = node.get_clock().now().nanoseconds
                    try:
                        with urlopen(url, timeout=1) as response:
                            device_stamp = response.headers.get("X-Timestamp")
                            data = response.read(8_000_001)
                    except (OSError, ValueError):
                        continue
                    # Discard the first buffered still and repeated exposures.
                    if (device_stamp is not None and snapshot_stamp is not None and
                            device_stamp != snapshot_stamp and request_stamp > stamp and
                            len(data) <= 8_000_000 and data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")):
                        stamp, jpeg = request_stamp, data
                        source = "camera snapshot"
                    snapshot_stamp = device_stamp
            if jpeg is None or not requested():
                continue
            last_frame = time.monotonic()
            if infer is None:
                sys.stdout.buffer.write(struct.pack("!QI", stamp, len(jpeg)) + jpeg)
                sys.stdout.buffer.flush()
                line = sys.stdin.buffer.readline()
                if not line:
                    return False
                result = json.loads(line)
            else:
                result = infer(jpeg, stamp)
            if requested():
                result["stamp_ns"] = stamp
                box = result["selected"]
                result["found"] = box is not None
                if box is not None:
                    result["jpeg"] = base64.b64encode(jpeg).decode("ascii")
                publisher.publish(String(data=json.dumps(result)))
                age_ms = (node.get_clock().now().nanoseconds - stamp) / 1e6
                log.info(f"[stickers] published source={source} "
                         f"picked={box['class'] if box else 'none'} age_ms={age_ms:.0f}",
                         throttle_duration_sec=2)
            time.sleep(0.1)
        return True
    finally:
        node.destroy_subscription(sub)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--nav-dir", type=Path)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("sticker_camera_relay")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(String, "/maze/stickers", qos)
    navigation = None

    def demand():
        if navigation is not None and navigation.poll() is not None:
            raise RuntimeError(f"Navigation exited with code {navigation.returncode}")
        for endpoint in node.get_subscriptions_info_by_topic("/maze/stickers"):
            if endpoint.node_name == "maze_robot":
                return tuple(endpoint.endpoint_gid)
        return "preview" if args.preview else None

    lock_dir = Path.home() / ".cache" / "maze-stickers"
    lock_dir.mkdir(parents=True, exist_ok=True)
    domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    try:
        if args.nav_dir:
            entry = args.nav_dir.expanduser() / "maze-navigation-python" / "robot.py"
            if not entry.is_file():
                raise FileNotFoundError(entry)
            until = time.monotonic() + 1
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.1)
                if "maze_robot" in node.get_node_names():
                    raise RuntimeError("Navigation is already running. Omit --nav-dir.")
            navigation = subprocess.Popen([sys.executable, str(entry), "--external-stickers"],
                                          stdin=subprocess.DEVNULL, stdout=sys.stderr)
        with (lock_dir / f"relay-{domain}.lock").open("a") as lease:
            while rclpy.ok():
                if select.select([sys.stdin.buffer], [], [], 0)[0]:
                    break
                session = demand()
                if session is not None:
                    try:
                        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError:
                        if args.preview:
                            raise RuntimeError("A camera relay is already active in this ROS domain.")
                    else:
                        try:
                            if not relay_target(node, qos, publisher, lambda: demand() == session):
                                break
                        finally:
                            fcntl.flock(lease, fcntl.LOCK_UN)
                        sys.stdout.buffer.write(struct.pack("!QI", 0, 0))
                        sys.stdout.buffer.flush()
                rclpy.spin_once(node, timeout_sec=0.2)
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        if navigation is not None and navigation.poll() is None:
            navigation.send_signal(signal.SIGINT)
            navigation.wait(timeout=4)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
