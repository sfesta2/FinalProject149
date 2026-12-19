"""Passive mission image collection. Predictions are never ground-truth labels."""
import argparse
import base64
from collections import deque
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import signal
import shutil
import subprocess
import time


ROOT = Path(__file__).resolve().parents[1]


class CaptureStore:
    def __init__(self, directory, max_frames=1800, max_bytes=512 * 1024**2):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        (self.directory / 'images').mkdir()
        self.max_frames, self.max_bytes = max_frames, max_bytes
        self.count = self.bytes = self.duplicates = 0
        self.hashes = set()
        self.limit = None
        self.manifest = (self.directory / 'manifest.jsonl').open('a', buffering=1)

    def save(self, data, extension, metadata):
        if extension not in ('png', 'jpg'):
            raise ValueError('Unsupported image format')
        if self.limit:
            return False
        digest = hashlib.sha256(data).hexdigest()
        if digest in self.hashes:
            self.duplicates += 1
            return False
        if self.count >= self.max_frames or self.bytes + len(data) > self.max_bytes:
            self.limit = 'image_count_or_byte_limit'
            return False
        if shutil.disk_usage(self.directory).free < len(data) + 128 * 1024**2:
            self.limit = 'low_disk_space'
            return False
        name = f'images/{self.count + 1:06d}.{extension}'
        image = self.directory / name
        temporary = image.with_suffix('.tmp')
        temporary.write_bytes(data)
        temporary.replace(image)
        record = {**metadata, 'image': name, 'sha256': digest,
                  'review_status': 'unreviewed', 'prediction_is_ground_truth': False}
        try:
            self.manifest.write(json.dumps(record, allow_nan=False) + '\n')
        except Exception:
            image.unlink(missing_ok=True)
            raise
        self.count += 1
        self.bytes += len(data)
        self.hashes.add(digest)
        return True

    def close(self):
        self.manifest.close()


def atomic_json(path, data):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--interval', type=float, default=1.0)
    parser.add_argument('--max-frames', type=int, default=1800)
    parser.add_argument('--max-mib', type=int, default=512)
    parser.add_argument('--duration', type=float, help='Optional passive smoke-test duration')
    args = parser.parse_args()
    if (not math.isfinite(args.interval) or args.interval < .5 or args.max_frames <= 0 or
            args.max_mib <= 0 or (args.duration is not None and
                                 (not math.isfinite(args.duration) or args.duration <= 0))):
        parser.error('Use interval >= 0.5 seconds and positive limits/duration')

    import cv2
    import numpy as np
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, Vector3
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    store = CaptureStore(args.output, args.max_frames, args.max_mib * 1024**2)
    started = time.monotonic()
    trace = ROOT / 'data/navigation-trace.jsonl'
    trace_offset = trace.stat().st_size if trace.exists() else 0
    trace_output = (args.output / 'navigation-trace.jsonl').open('ab', buffering=0)
    snapshots = {}
    bridge = CvBridge()
    stopping = False
    pending = deque(maxlen=4)
    latest = None
    last_image_stamp = None
    last_detector_stamp = {}
    context = {}
    last_saved = started - args.interval
    last_status = started - 5
    bad_frames = 0
    subscriptions = []
    model = ROOT / 'sticker-detection/stickers.onnx'
    try:
        revision = subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        revision = None
    metadata = {'started_utc': datetime.now(timezone.utc).isoformat(),
                'source_commit': revision, 'interval_s': args.interval,
                'max_frames': args.max_frames, 'max_image_mib': args.max_mib,
                'model_sha256': hashlib.sha256(model.read_bytes()).hexdigest() if model.exists() else None,
                'class_names': ['tree', 'stocking', 'candy', 'flower', 'circle'],
                'note': 'Unannotated ROS images and exact detector-input JPEGs. All labels require visual review.'}

    def interrupt(*_):
        nonlocal stopping
        stopping = True

    def image_received(message):
        nonlocal latest
        if not store.limit:
            latest = message

    def detection_received(message, topic):
        nonlocal bad_frames
        if store.limit:
            return
        try:
            result = json.loads(message.data)
            stamp = result['stamp_ns']
            jpeg = result.get('jpeg')
            if type(stamp) is not int or not isinstance(jpeg, str) or len(jpeg) > 12_000_000:
                return
            if stamp <= last_detector_stamp.get(topic, -1):
                return
            last_detector_stamp[topic] = stamp
            pending.append((topic, stamp, jpeg, {key: result.get(key) for key in
                            ('detections', 'selected', 'frame_size', 'found', 'aligned')}))
        except (ValueError, KeyError, TypeError):
            bad_frames += 1

    def pose_received(message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        context['latest_slam_pose'] = {'stamp_ns': message.header.stamp.sec * 10**9 + message.header.stamp.nanosec,
                                      'frame': message.header.frame_id, 'xy': [p.x, p.y],
                                      'quaternion': [q.x, q.y, q.z, q.w]}

    def velocity_received(message):
        context['last_velocity_command'] = {'received_ns': node.get_clock().now().nanoseconds,
                                            'linear_x': message.linear.x, 'angular_z': message.angular.z}

    def ptz_received(message):
        context['last_ptz_command'] = {'received_ns': node.get_clock().now().nanoseconds,
                                      'x': message.x, 'y': message.y, 'z': message.z}

    def sync_context():
        nonlocal trace_offset
        if trace.exists():
            if trace.stat().st_size < trace_offset:
                trace_offset = 0
            with trace.open('rb') as source:
                source.seek(trace_offset)
                chunk = source.read(2_000_000)
                trace_offset = source.tell()
                trace_output.write(chunk)
        for name in ('map.json', 'run.json', 'results.json'):
            try:
                path = ROOT / 'data' / name
                if path.stat().st_size > 4_000_000:
                    continue
                data = path.read_bytes()
                json.loads(data)
                digest = hashlib.sha256(data).hexdigest()
                if snapshots.get(name) != digest:
                    folder = args.output / 'mission-files'
                    folder.mkdir(exist_ok=True)
                    (folder / (name.removesuffix('.json') + '-' + digest[:12] + '.json')).write_bytes(data)
                    snapshots[name] = digest
            except (OSError, ValueError):
                pass

    def status(final=False):
        atomic_json(args.output / 'capture.json', {**metadata, 'ready': True,
                    'status': 'stopped' if final else ('limit_reached' if store.limit else 'collecting'),
                    'images': store.count, 'image_bytes': store.bytes, 'duplicates': store.duplicates,
                    'invalid_frames': bad_frames, 'limit': store.limit,
                    'updated_utc': datetime.now(timezone.utc).isoformat()})

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('mission_training_collector')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    try:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, interrupt)
        subscriptions.append(node.create_subscription(Image, '/camera/image_raw', image_received, qos))
        for topic in ('/maze_robot/local_stickers', '/maze/stickers'):
            subscriptions.append(node.create_subscription(String, topic,
                lambda msg, topic=topic: detection_received(msg, topic), qos))
        subscriptions.append(node.create_subscription(PoseWithCovarianceStamped, '/pose', pose_received, qos))
        subscriptions.append(node.create_subscription(Twist, '/cmd_vel', velocity_received, qos))
        subscriptions.append(node.create_subscription(Vector3, '/cmd_ptz_angle', ptz_received, qos))
        status()
        print('Passive training capture: ' + str(args.output), flush=True)
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if args.duration is not None and now - started >= args.duration:
                break
            if not store.limit and now - last_saved >= args.interval:
                candidate = None
                try:
                    if pending:
                        # Keep a fresh exact inference input rather than a later camera frame.
                        topic, stamp, encoded, predictions = pending.pop()
                        pending.clear()
                        if 0 <= node.get_clock().now().nanoseconds - stamp <= 3_000_000_000:
                            data = base64.b64decode(encoded, validate=True)
                            frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                            if frame is not None:
                                candidate = (data, 'jpg', topic, stamp, predictions, frame.shape)
                    if candidate is None and latest is not None:
                        msg, latest = latest, None
                        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                        if stamp != last_image_stamp and 0 <= node.get_clock().now().nanoseconds - stamp <= 3_000_000_000:
                            last_image_stamp = stamp
                            frame = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                            ok, data = cv2.imencode('.png', frame, [cv2.IMWRITE_PNG_COMPRESSION, 3])
                            if ok:
                                candidate = (data.tobytes(), 'png', '/camera/image_raw', stamp, None, frame.shape)
                    if candidate is not None:
                        data, extension, source, stamp, predictions, shape = candidate
                        store.save(data, extension, {'stamp_ns': stamp,
                            'received_ns': node.get_clock().now().nanoseconds,
                            'source': source, 'frame_size': [shape[1], shape[0]],
                            'predictions': predictions, 'context': dict(context)})
                        last_saved = now
                        if store.limit:
                            print('Capture limit reached; mission continues. ' + str(args.output), flush=True)
                except (ValueError, cv2.error):
                    bad_frames += 1
            if now - last_status >= 5:
                sync_context()
                status()
                last_status = now
    finally:
        try:
            sync_context()
            status(final=True)
        finally:
            store.close()
            trace_output.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        print(f'Capture stopped: {store.count} images in {args.output}', flush=True)


if __name__ == '__main__':
    main()
