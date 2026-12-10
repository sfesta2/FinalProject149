import json
import math
import time
from pathlib import Path

import cv2
import rclpy
from geometry_msgs.msg import Twist, Vector3
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge
from interfaces.action import MoveByOdom
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import Odometry

DATA_DIR = Path(__file__).resolve().parent.parent / "data"
DATA_DIR.mkdir(exist_ok=True)

CELL_SIZE = 0.35  # Metres.
DIRECTIONS = ((1, 0), (0, -1), (-1, 0), (0, 1))  # Right, up, left, down.
BASE_FRAME = "base_link"  # Robot-centre frame in the installed URDF.


class Robot(Node):
    def __init__(self):
        super().__init__("maze_robot")
        self.heading, self.scan, self.image, self.goal = 0, None, None, None
        self.stopping = False
        self.client = ActionClient(self, MoveByOdom, "/move_by_odom")
        self.velocity = self.create_publisher(Twist, "/cmd_vel", 1)
        self.bridge, self.tf = CvBridge(), Buffer()
        self.listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.odom = None
        self.create_subscription(
            Odometry, "/odom",
            lambda msg: setattr(self, "odom", msg), qos
        )
        self.create_subscription(LaserScan, "/scan", lambda msg: setattr(self, "scan", msg), qos)
        self.create_subscription(Image, "/camera/image_raw", lambda msg: setattr(self, "image", msg), qos)
        self.ptz = self.create_publisher(Vector3, "/cmd_ptz_angle", 1)
        self.resetCamera()

    def resetCamera(self):
        # Wait until the robot can receive the camera command
        self._until(lambda: self.ptz.get_subscription_count() > 0)
        # Move the camera to its centre position
        self.ptz.publish(Vector3(x=0.0, y=-45.0, z=0.0))

    def receiveMap(self):
        file = DATA_DIR / "map.json"
        try:
            data = json.loads(file.read_text(encoding="utf-8-sig"))
        except (FileNotFoundError, json.JSONDecodeError):
            return None

        file.unlink()
        self.heading = data["heading"]
        return data

    
    def readYaw(self):
        q = self._fresh("odom").pose.pose.orientation
        return math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

    def face(self, direction):
        newHeading = DIRECTIONS.index(direction)
        quarters = (newHeading - self.heading + 2) % 4 - 2
        if quarters == 0:
            return

        sign = 1 if quarters > 0 else -1
        target = abs(quarters) * math.pi / 2
        previous = self.readYaw()
        rotated = 0.0

        message = Twist()
        message.angular.z = sign * 0.3
        deadline = time.monotonic() + 30

        try:
            while sign * rotated < target - math.radians(2):
                if time.monotonic() >= deadline:
                    raise TimeoutError("Rotation timed out")

                self.velocity.publish(message)
                current = self.readYaw()
                deadline += self.sensorPause

                # Accumulate yaw changes correctly across -pi/+pi.
                rotated += math.atan2(
                    math.sin(current - previous),
                    math.cos(current - previous)
                )
                previous = current
        finally:
            self.velocity.publish(Twist())

        self.heading = newHeading
        

    def cellState(self, cell, origin, rays):
        x0 = cell[0] * CELL_SIZE
        y0 = cell[1] * CELL_SIZE

        #dx and #dy are sin and cos of the ray so that given the 
        #distance we can calculate the coordinates of the interesct point detected by the lidar
        #and decide if it is inside or outside the square
        for dx, dy, distance in rays:
            if distance is None:
                continue

            #x and y coord in the map of the point found by the lidar
            x = origin[0] + dx * distance
            y = origin[1] + dy * distance

            if x0 <= x < x0 + CELL_SIZE and y0 <= y < y0 + CELL_SIZE:
                return 1

        return 0

    def readLidar(self, position, path):
        adjacent = {p for p in path if abs(p[0]-position[0]) + abs(p[1]-position[1]) == 1}
        if not adjacent:
            return []
        origin, rays = self.readScan(position)
        states = {cell: self.cellState(cell, origin, rays) for cell in adjacent}
        return [cell for cell, state in states.items() if state == 1]

    def move(self, position, nextPosition):
        self.face((nextPosition[0]-position[0],
                   nextPosition[1]-position[1]))

        start = self._fresh("odom").pose.pose.position
        distance = 0.0
        message = Twist()
        message.linear.x = 0.06
        deadline = time.monotonic() + 30

        try:
            while distance < CELL_SIZE - 0.005:
                if time.monotonic() >= deadline:
                    raise TimeoutError("Movement timed out")

                self.velocity.publish(message)
                current = self._fresh("odom").pose.pose.position
                deadline += self.sensorPause

                distance = math.hypot(
                    current.x - start.x,
                    current.y - start.y
                )
        finally:
            self.velocity.publish(Twist())
        

    def takePicture(self, position, target):
        self.face((target[0]-position[0], target[1]-position[1]))
        return self.captureImage()
        

    def sendPictures(self, pictures):
        (DATA_DIR / "results.json").unlink(missing_ok=True)
        for file in DATA_DIR.glob("target-*.jpg"):
            file.unlink()

        records = []
        for photo in pictures:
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

    def _result(self, future, timeout=30):
        self._until(future.done, timeout)
        return future.result()

    def _fresh(self, name):
        setattr(self, name, None)
        self.sensorPause = 0.0
        timeout = 0.5 if name == "odom" else 5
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

    def _accepted(self, future):
        self.goal = future.result()
        if self.stopping and self.goal.accepted:
            self.goal.cancel_goal_async()

    def command(self, direction, distance=0.0, angle=0.0):
        #action: distance in metres, angle in degrees.
        if not self.client.wait_for_server(timeout_sec=5):
            raise RuntimeError("Start car_base.launch.py first")
        goal = MoveByOdom.Goal(direction=direction, distance=float(distance), angle=float(angle))
        future = self.client.send_goal_async(goal)
        future.add_done_callback(self._accepted)
        self.goal = self._result(future, 5)
        if not self.goal.accepted:
            raise RuntimeError("Movement rejected")
        answer = self._result(self.goal.get_result_async())
        if answer.status != GoalStatus.STATUS_SUCCEEDED or not answer.result.success:
            raise RuntimeError(answer.result.message)
        self.goal = None

    def readScan(self, position):
        # Convert sensor rays to map coordinates, including the LiDAR's mounting offset.
        # Assume the robot is centred in position, facing self.heading; map y points down.
        scan = self._fresh("scan")
        self._until(lambda: self.tf.can_transform(BASE_FRAME, scan.header.frame_id, Time()))
        transform = self.tf.lookup_transform(BASE_FRAME, scan.header.frame_id, Time()).transform
        q, t = transform.rotation, transform.translation
        a, b = 1 - 2*(q.y*q.y + q.z*q.z), 2*(q.x*q.y - q.z*q.w)
        c, d = 2*(q.x*q.y + q.z*q.w), 1 - 2*(q.x*q.x + q.z*q.z)
        cosine, sine = math.cos(self.heading*math.pi/2), math.sin(self.heading*math.pi/2)
        origin = ((position[0]+0.5)*CELL_SIZE + cosine*t.x - sine*t.y,
                  (position[1]+0.5)*CELL_SIZE - sine*t.x - cosine*t.y)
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
        self.stopping = True
        if self.goal is not None and self.goal.accepted:
            self.goal.cancel_goal_async()
        deadline = time.monotonic() + 1
        while rclpy.ok() and time.monotonic() < deadline:
            self.velocity.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.05)


if __name__ == "__main__":
    from main import Mission
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    robot = Robot()
    try:
        mission = Mission(robot)
        while rclpy.ok():
            mission.step()
            rclpy.spin_once(robot, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
        robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
