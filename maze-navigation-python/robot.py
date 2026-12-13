import json
import math
import subprocess
import time
from pathlib import Path

import cv2
import rclpy
from geometry_msgs.msg import Twist, Vector3
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Image, Imu, LaserScan
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import Odometry

from main import loadMap
from sticker_camera import HOME, StickerCamera

DATA_DIR = Path(__file__).resolve().parent.parent / "data"
DATA_DIR.mkdir(exist_ok=True)

CELL_SIZE = 0.35  # Metres.
MIN_HITS = 1
HIT_MARGIN = 0.05
SIDE_MARGIN = 0.03
SCANS = 3
LINEAR_SPEED = 0.12
ANGULAR_SPEED = 0.5
SLOW_LINEAR_SPEED = 0.03
SLOW_ANGULAR_SPEED = 0.15
SLOW_DISTANCE = 0.08
SLOW_ANGLE = math.radians(15)
DIRECTIONS = ((1, 0), (0, -1), (-1, 0), (0, 1))  # Right, up, left, down.
BASE_FRAME = "base_link"  # Robot-centre frame in the installed URDF.
LIDAR_OFFSET = -0.035
TURN_SHIFT = 0.055
YAW_TOLERANCE = math.radians(1)
HEADING_GAIN = 2.0
MAX_CORRECTION = 0.3


class Robot(Node):
    def __init__(self, use_stickers=False, local_stickers=True):
        super().__init__("maze_robot")
        self.heading, self.scan, self.image = 0, None, None
        self.velocity = self.create_publisher(Twist, "/cmd_vel", 1)
        self.ptz = self.create_publisher(Vector3, "/cmd_ptz_angle", 10)
        self.bridge, self.tf = CvBridge(), Buffer()
        self.listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.odom, self.imu = None, None
        self.create_subscription(
            Odometry, "/odom",
            lambda msg: setattr(self, "odom", msg), qos
        )
        self.create_subscription(Imu, "/imu", lambda msg: setattr(self, "imu", msg), qos)
        self.create_subscription(LaserScan, "/scan", lambda msg: setattr(self, "scan", msg), qos)
        self.stickers = StickerCamera(self, local_stickers) if use_stickers else None
        if not self.stickers:
            self.create_subscription(Image, "/camera/image_raw", lambda msg: setattr(self, "image", msg), qos)

    def resetCamera(self):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            self.ptz.publish(Vector3(x=HOME[0], y=HOME[1], z=0.0))
            rclpy.spin_once(self, timeout_sec=0.1)
        try:
            subprocess.run(["ros2", "topic", "pub", "--once", "/cmd_ptz_angle",
                            "geometry_msgs/msg/Vector3", f"{{x: {HOME[0]}, y: {HOME[1]}, z: 0.0}}"],
                           timeout=15)
        except subprocess.TimeoutExpired:
            pass
        if self.stickers:
            self.stickers.pan = HOME[0]

    def receiveMap(self):
        file = DATA_DIR / "map.json"
        try:
            data = json.loads(file.read_text(encoding="utf-8-sig"))
        except (FileNotFoundError, json.JSONDecodeError):
            return None

        try:
            loadMap(data)
            heading = data["heading"]
        except (ValueError, KeyError, TypeError) as error:
            print(f"Invalid map: {error}", flush=True)
            file.unlink()
            return None

        file.unlink()
        (DATA_DIR / "run.json").unlink(missing_ok=True)
        self.heading = heading
        self.yaw0 = self.readYaw() - heading * math.pi / 2
        self.resetCamera()
        return data

    
    def readYaw(self):
        q = self._fresh("imu").orientation
        return math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

    def yawError(self):
        error = self.yaw0 + self.heading * math.pi / 2 - self.readYaw()
        return math.atan2(math.sin(error), math.cos(error))

    def face(self, direction):
        newHeading = DIRECTIONS.index(direction)
        while self.heading != newHeading:
            quarters = (newHeading - self.heading + 2) % 4 - 2
            sign = 1 if quarters > 0 else -1
            self.forward(-TURN_SHIFT)
            self.turn(sign)
            self.forward(TURN_SHIFT)

    def turn(self, sign):
        self.heading = (self.heading + sign) % 4
        message = Twist()
        deadline = time.monotonic() + 30

        try:
            while abs(error := self.yawError()) > YAW_TOLERANCE:
                if time.monotonic() >= deadline:
                    raise TimeoutError("Rotation timed out")
                deadline += self.sensorPause

                speed = SLOW_ANGULAR_SPEED if abs(error) < SLOW_ANGLE else ANGULAR_SPEED
                message.angular.z = math.copysign(speed, error)
                self.velocity.publish(message)
        finally:
            self.velocity.publish(Twist())
        

    def cellState(self, cell, origin, rays):
        x0 = cell[0] * CELL_SIZE
        y0 = cell[1] * CELL_SIZE
        ahead = abs(x0 + CELL_SIZE/2 - origin[0]) > abs(y0 + CELL_SIZE/2 - origin[1])
        mx, my = (0, SIDE_MARGIN) if ahead else (SIDE_MARGIN, 0)
        inside = lambda x, y: x0 + mx <= x < x0 + CELL_SIZE - mx and y0 + my <= y < y0 + CELL_SIZE - my

        #dx and #dy are sin and cos of the ray so that given the 
        #distance we can calculate the coordinates of the interesct point detected by the lidar
        #and decide if it is inside or outside the square
        hits = 0
        for dx, dy, distance in rays:
            if distance is None:
                continue

            #x and y coord in the map of the point found by the lidar
            x = origin[0] + dx * distance
            y = origin[1] + dy * distance

            if inside(x, y) and inside(x + dx*HIT_MARGIN, y + dy*HIT_MARGIN):
                hits += 1

        return int(hits >= MIN_HITS)

    def readLidar(self, position, cells):
        deadline = time.monotonic() + 0.5
        self._until(lambda: time.monotonic() >= deadline)
        votes = {cell: 0 for cell in cells}
        for _ in range(SCANS):
            origin, rays = self.readScan(position)
            for cell in cells:
                votes[cell] += self.cellState(cell, origin, rays)
        return {cell: int(2 * votes[cell] > SCANS) for cell in cells}

    def move(self, position, nextPosition):
        self.face((nextPosition[0]-position[0], nextPosition[1]-position[1]))
        self.forward(CELL_SIZE)

    def forward(self, length):
        start = self._fresh("odom").pose.pose.position
        last, seen = self.odom, time.monotonic()
        distance = 0.0
        message = Twist()
        deadline = time.monotonic() + 30

        try:
            while distance < abs(length) - 0.005:
                if time.monotonic() >= deadline:
                    raise TimeoutError("Movement timed out")

                slow = abs(length) - distance < SLOW_DISTANCE
                message.linear.x = math.copysign(SLOW_LINEAR_SPEED if slow else LINEAR_SPEED, length)
                correction = HEADING_GAIN * self.yawError()
                message.angular.z = max(-MAX_CORRECTION, min(MAX_CORRECTION, correction))
                self.velocity.publish(message)
                deadline += self.sensorPause

                if self.odom is last and time.monotonic() - seen > 1:
                    self._fresh("odom")
                    deadline += self.sensorPause
                if self.odom is not last:
                    last, seen = self.odom, time.monotonic()

                current = last.pose.pose.position
                distance = math.hypot(
                    current.x - start.x,
                    current.y - start.y
                )
        finally:
            self.velocity.publish(Twist())
        

    def faceTarget(self, position, target):
        self.face((target[0]-position[0], target[1]-position[1]))

    def takePicture(self, position, target):
        self.faceTarget(position, target)
        return self.captureImage()
        

    def sendPictures(self, pictures):
        (DATA_DIR / "results.json").unlink(missing_ok=True)
        for file in DATA_DIR.glob("target-*.jpg"):
            file.unlink()

        records = []
        for photo in pictures:
            name = None
            if photo["image"] is not None:
                name = f"target-{photo['target']}.jpg"
                (DATA_DIR / name).write_bytes(photo["image"])
            records.append({
                "target": photo["target"],
                "position": photo["position"],
                "image": name
            })

        (DATA_DIR / "results.json").write_text(
            json.dumps(records), encoding="utf-8"
        )
        

    def sendRun(self, run):
        (DATA_DIR / "run.json").write_text(json.dumps(run), encoding="utf-8")

    # ROS connections 
    def _until(self, ready, timeout=5):
        deadline = math.inf if timeout is None else time.monotonic() + timeout

        while not ready():
            if not rclpy.ok():
                raise KeyboardInterrupt
            if time.monotonic() >= deadline:
                raise TimeoutError("ROS response timed out")

            # Hold the robot still during an indefinite sensor wait.
            if timeout is None:
                self.velocity.publish(Twist())

            rclpy.spin_once(self, timeout_sec=0.05)

    def _fresh(self, name):
        setattr(self, name, None)
        self.sensorPause = 0.0
        timeout = 0.5 if name in ("odom", "imu") else 5
        ready = lambda: getattr(self, name) is not None

        try:
            self._until(ready, timeout)
        except TimeoutError:
            self.velocity.publish(Twist())
            started = time.monotonic()
            print(f"Waiting for {name}...", flush=True)

            self._until(ready, timeout=None)

            self.sensorPause = time.monotonic() - started
            print(f"{name} resumed", flush=True)

        return getattr(self, name)

    def readScan(self, position):
        # Convert sensor rays to map coordinates, including the LiDAR's mounting offset.
        # Assume the robot is centred in position, facing self.heading; map y points down.
        scan = self._fresh("scan")
        self._until(lambda: self.tf.can_transform(BASE_FRAME, scan.header.frame_id, Time()))
        transform = self.tf.lookup_transform(BASE_FRAME, scan.header.frame_id, Time()).transform
        q = transform.rotation
        a, b = 1 - 2*(q.y*q.y + q.z*q.z), 2*(q.x*q.y - q.z*q.w)
        c, d = 2*(q.x*q.y + q.z*q.w), 1 - 2*(q.x*q.x + q.z*q.z)
        cosine, sine = math.cos(self.heading*math.pi/2), math.sin(self.heading*math.pi/2)
        origin = ((position[0]+0.5)*CELL_SIZE + cosine*LIDAR_OFFSET,
                  (position[1]+0.5)*CELL_SIZE - sine*LIDAR_OFFSET)
        rays = []
        for i, distance in enumerate(scan.ranges):
            angle = scan.angle_min + i*scan.angle_increment
            x, y = a*math.cos(angle) + b*math.sin(angle), c*math.cos(angle) + d*math.sin(angle)
            valid = math.isfinite(distance) and scan.range_min <= distance <= scan.range_max
            rays.append((cosine*x - sine*y, -sine*x - cosine*y, distance if valid else None))
        return origin, rays

    def captureImage(self):
        deadline = time.monotonic() + 0.5
        self._until(lambda: time.monotonic() >= deadline)
        image = self.bridge.imgmsg_to_cv2(self._fresh("image"), desired_encoding="bgr8")
        success, encoded = cv2.imencode(".jpg", image)
        if not success:
            raise RuntimeError("Could not encode JPEG")
        return encoded.tobytes()

    def stop(self):
        if self.stickers:
            self.stickers.stop()
        deadline = time.monotonic() + 1
        while rclpy.ok() and time.monotonic() < deadline:
            self.velocity.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.05)


if __name__ == "__main__":
    import argparse
    from main import Mission
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--external-stickers", action="store_true", help="Use a paired desktop detector")
    mode.add_argument("--no-stickers", action="store_false", dest="stickers",
                        help="Take ordinary photos without sticker detection")
    parser.add_argument("--stickers", action="store_true", dest="stickers", help=argparse.SUPPRESS)
    parser.set_defaults(stickers=True)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    robot = Robot(args.stickers, local_stickers=not args.external_stickers)
    try:
        mission = Mission(robot)
        while rclpy.ok():
            try:
                mission.step()
            except Exception as error:
                print(f"Error: {error}", flush=True)
                robot.velocity.publish(Twist())
                if robot.stickers:
                    robot.stickers.stop()
                if mission.grid:
                    robot.sendRun(mission.run())
                mission = Mission(robot)
            rclpy.spin_once(robot, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
        robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
