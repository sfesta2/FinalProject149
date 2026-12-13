import json
import math
import subprocess
import sys
import time
from pathlib import Path

import cv2
import rclpy
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import Odometry

from main import loadMap

DATA_DIR = Path(__file__).resolve().parent.parent / "data"
DATA_DIR.mkdir(exist_ok=True)

CELL_SIZE = 0.35  # Metres.
MIN_HITS = 3
LINEAR_SPEED = 0.12
ANGULAR_SPEED = 0.6
SLOW_LINEAR_SPEED = 0.03
SLOW_ANGULAR_SPEED = 0.15
SLOW_DISTANCE = 0.05
SLOW_ANGLE = math.radians(15)
DIRECTIONS = ((1, 0), (0, -1), (-1, 0), (0, 1))  # Right, up, left, down.
BASE_FRAME = "base_link"  # Robot-centre frame in the installed URDF.
LIDAR_OFFSET = -0.035
TURN_SHIFT = 0.04
TURN_CHECK, TURN_SEEN = 2.0, 3.0  # After this many seconds a turn must show this many degrees.
SCAN_VOTES = 3  # LiDAR scans compared for every wall check.
LANE = 0.10  # Metres. Half the width of the strip the robot drives along into a square.
NEAR, FAR = CELL_SIZE/2 - 0.05, CELL_SIZE + 0.05  # Where along that strip a wall would stand.
STEER_YAW, STEER_SIDE, STEER_LIMIT = 1.5, 3.0, 0.4  # Steering while driving one square.
STICKER_DIR = Path(__file__).resolve().parent.parent / "sticker-detection"


def wrap(angle):
    # The same angle between -pi and +pi.
    return math.atan2(math.sin(angle), math.cos(angle))


class Robot(Node):
    def __init__(self):
        super().__init__("maze_robot")
        self.heading, self.scan, self.image = 0, None, None
        self.expected, self.north = (0.0, 0.0), 0.0
        self.sensorPause = 0.0
        self.detector = False  # Loaded when the first photo is taken.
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

    def resetCamera(self):
        # Aim the camera. If this fails the mission still runs: only the photos suffer.
        try:
            subprocess.run(["ros2", "topic", "pub", "--once", "/cmd_ptz_angle",
                            "geometry_msgs/msg/Vector3", "{x: 80.0, y: -75.0, z: 0.0}"],
                           timeout=15, check=True)
        except (subprocess.SubprocessError, OSError) as error:
            print(f"Camera not reset, photos may be off-centre: {error}", flush=True)

    def receiveMap(self):
        file = DATA_DIR / "map.json"
        try:
            data = json.loads(file.read_text(encoding="utf-8-sig"))
        except (FileNotFoundError, json.JSONDecodeError):
            return None

        try:
            loadMap(data)
            heading = data["heading"]
            if heading not in (0, 1, 2, 3):
                raise ValueError("heading must be 0, 1, 2 or 3")
        except (ValueError, KeyError, TypeError) as error:
            print(f"Invalid map: {error}", flush=True)
            file.unlink()
            self.sendRun({"error": f"Invalid map: {error}"})
            return None

        (DATA_DIR / "run.json").unlink(missing_ok=True)
        self.heading = heading

        # Remember where the robot starts in odometry. Every later turn aims at a fixed
        # direction and every move at the point where the robot should be by then, so
        # their small errors do not add up over a run.
        x, y, yaw = self.readPose()
        self.expected = (x, y)
        self.north = yaw - heading*math.pi/2  # Odometry yaw of heading 0, "right" on the map.

        self.resetCamera()
        # The map is only removed once the mission can really start.
        file.unlink()
        return data

    def readPose(self):
        pose = self._fresh("odom").pose.pose
        q = pose.orientation
        yaw = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )
        return pose.position.x, pose.position.y, yaw

    def face(self, direction):
        newHeading = DIRECTIONS.index(direction)
        while self.heading != newHeading:
            quarters = (newHeading - self.heading + 2) % 4 - 2
            self.turn(1 if quarters > 0 else -1)
            self.forward(TURN_SHIFT)

    def turn(self, sign):
        # Turn to the next direction itself rather than by a quarter turn from wherever
        # the robot happens to point, so one turn's error is corrected by the next.
        newHeading = (self.heading + sign) % 4
        goal = self.north + newHeading*math.pi/2
        startX, startY, yaw = self.readPose()
        error = wrap(goal - yaw)

        message = Twist()
        firstYaw, firstError = yaw, error
        checkAt = time.monotonic() + TURN_CHECK
        deadline = time.monotonic() + 30

        try:
            while abs(error) >= math.radians(2):
                seen = math.degrees(abs(wrap(yaw - firstYaw)))
                asked = math.degrees(abs(firstError))
                if time.monotonic() >= deadline:
                    raise TimeoutError(
                        f"Rotation timed out: odometry shows {seen:.0f} of {asked:.0f} degrees")

                # The wheels have been told to turn for a while. If odometry shows none
                # of it, stop now: spinning on for the full 30 s cannot end well, and the
                # message says which of the two (the car or its odometry) to look at.
                if checkAt is not None and time.monotonic() >= checkAt:
                    checkAt = None
                    if seen < TURN_SEEN:
                        raise RuntimeError(
                            f"Told the robot to turn for {TURN_CHECK:.0f} s, but /odom shows only "
                            f"{seen:.0f} degrees. If the car did turn, /odom is not following it; "
                            "if it did not, the wheels are not answering /cmd_vel")

                slow = abs(error) < SLOW_ANGLE
                speed = SLOW_ANGULAR_SPEED if slow else ANGULAR_SPEED
                message.angular.z = speed if error > 0 else -speed
                self.velocity.publish(message)
                yaw = self.readPose()[2]
                error = wrap(goal - yaw)
                deadline += self.sensorPause
                if checkAt is not None:
                    checkAt += self.sensorPause
        finally:
            self.velocity.publish(Twist())

        # The point odometry follows may swing while the robot turns on the spot.
        # That is where the robot should be now, not a driving error to undo.
        x, y, _ = self.readPose()
        self.expected = (self.expected[0] + x - startX, self.expected[1] + y - startY)
        self.heading = newHeading

    def cellState(self, cell, position, origin, rays):
        # A neighbouring square is blocked when the LiDAR sees something in the strip the
        # robot would drive along to enter it. Looking at that strip, not at the whole
        # square, keeps the answer right when the robot is a few centimetres off-centre
        # or a few degrees off-square.
        dx, dy = cell[0] - position[0], cell[1] - position[1]
        cx = (position[0] + 0.5) * CELL_SIZE
        cy = (position[1] + 0.5) * CELL_SIZE

        hits = 0
        for rx, ry, distance in rays:
            if distance is None:
                continue

            # The point found by the LiDAR, measured from the centre of the robot's square.
            x = origin[0] + rx * distance - cx
            y = origin[1] + ry * distance - cy
            along = x*dx + y*dy
            across = x*dy - y*dx

            if NEAR <= along <= FAR and abs(across) <= LANE:
                hits += 1

        return int(hits >= MIN_HITS)

    def readLidar(self, position, cells):
        # Several scans vote, so one noisy scan cannot change the map.
        votes = {cell: 0 for cell in cells}
        for _ in range(SCAN_VOTES):
            origin, rays = self.readScan(position)
            for cell in cells:
                votes[cell] += self.cellState(cell, position, origin, rays)
        return {cell: int(2 * count > SCAN_VOTES) for cell, count in votes.items()}

    def move(self, position, nextPosition):
        self.face((nextPosition[0]-position[0], nextPosition[1]-position[1]))
        self.forward(CELL_SIZE)

    def forward(self, length):
        # Aim at the point this far ahead of where the robot should be by now, not of
        # where it happens to be, and steer back onto the line through it. Stopping a
        # little early or drifting sideways is then made up on the next move.
        goalYaw = self.north + self.heading*math.pi/2
        aheadX, aheadY = math.cos(goalYaw), math.sin(goalYaw)
        goalX = self.expected[0] + length*aheadX
        goalY = self.expected[1] + length*aheadY
        self.expected = (goalX, goalY)

        message = Twist()
        deadline = time.monotonic() + 30

        try:
            while True:
                x, y, yaw = self.readPose()
                deadline += self.sensorPause
                remaining = (goalX - x)*aheadX + (goalY - y)*aheadY
                left = (goalY - y)*aheadX - (goalX - x)*aheadY

                if remaining < 0.005:
                    break
                if remaining > length + CELL_SIZE or abs(left) > CELL_SIZE:
                    raise RuntimeError("Lost track of the robot's position")
                if time.monotonic() >= deadline:
                    raise TimeoutError("Movement timed out")

                slow = remaining < SLOW_DISTANCE
                message.linear.x = SLOW_LINEAR_SPEED if slow else LINEAR_SPEED
                steer = STEER_YAW*wrap(goalYaw - yaw) + STEER_SIDE*left
                message.angular.z = max(-STEER_LIMIT, min(STEER_LIMIT, steer))
                self.velocity.publish(message)
        finally:
            self.velocity.publish(Twist())

    def takePicture(self, position, target):
        self.face((target[0]-position[0], target[1]-position[1]))
        frame = self.captureImage()
        success, encoded = cv2.imencode(".jpg", frame)
        if not success:
            raise RuntimeError("Could not encode JPEG")
        return encoded.tobytes(), self.findStickers(frame)

    def findStickers(self, frame):
        # The names of the stickers in the photo, or None when the detector cannot be
        # used (it needs the packages in sticker-detection/requirements.txt).
        if self.detector is False:
            try:
                sys.path.insert(0, str(STICKER_DIR))
                from detect import StickerDetector
                self.detector = StickerDetector()
            except Exception as error:
                print(f"Sticker check is off: {error}", flush=True)
                self.detector = None

        if self.detector is None:
            return None
        try:
            return [found["class"] for found in self.detector.detect(frame)]
        except Exception as error:
            print(f"Sticker check failed: {error}", flush=True)
            return None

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
                "image": name,
                "sticker": photo.get("sticker")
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
        return self.bridge.imgmsg_to_cv2(self._fresh("image"), desired_encoding="bgr8")

    def stop(self):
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
            try:
                mission.step()
            except Exception as error:
                print(f"Error: {error}", flush=True)
                robot.velocity.publish(Twist())
                # Tell the interface why the run stopped and hand over what was collected.
                try:
                    mission.fail(error)
                except Exception as second:
                    print(f"Could not report the error: {second}", flush=True)
                mission = Mission(robot)
            rclpy.spin_once(robot, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
        robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
