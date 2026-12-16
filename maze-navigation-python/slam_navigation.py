"""Main's mission/motion with SLAM global pose and wheel/IMU prediction."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.time import Time
from tf2_ros import TransformException

from robot import Robot, AXLE_OFFSET, CELL_SIZE, DATA_DIR, DIRECTIONS, YAW_TOLERANCE, yaw
from main import loadMap
from pose_estimator import Pose, PoseEstimator, GridFrame, FeedbackUnavailable, wrap
from box_perception import observe_box, combine_observations

SETTLE_DISTANCE = 0.02
SETTLE_ANGLE = math.radians(2)
SETTLE_PAUSE = 0.3
CORRECTIONS = 3


def seconds(stamp):
    return stamp.sec+stamp.nanosec/1e9


class SlamNavigation(Robot):
    def __init__(self, use_stickers=True, local_stickers=True,
                 scan_topic='/slam/scan', body_frame='slam_body'):
        super().__init__(use_stickers, local_stickers, odom_topic='/odom_raw', scan_topic=scan_topic)
        self.estimator = PoseEstimator()
        self.frame = None
        self.body_frame = body_frame
        self.axle_frame = 'base_footprint'
        self.sensorPause = 0.0
        self._turning = False
        self._last_pump = 0.0
        self._last_trace = 0.0
        self.pending_map = None
        self._initial_map = self._map_signature()
        self._trace_file = (DATA_DIR/'navigation-trace.jsonl').open('a', buffering=1)
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self._receive_pose, 10)

    def _map_signature(self):
        try:
            s = (DATA_DIR/'map.json').stat()
            return s.st_ino, s.st_mtime_ns, s.st_size
        except FileNotFoundError:
            return None

    def receiveMap(self):
        if self.pending_map is not None:
            data, self.pending_map = self.pending_map, None
            loadMap(data)
            self.reference(tuple(data['start']), data['heading'])
            self.resetCamera()
            (DATA_DIR/'run.json').unlink(missing_ok=True)
            return data
        signature = self._map_signature()
        if signature is None or signature == self._initial_map:
            return None
        return super().receiveMap()

    def receiveOdometry(self, message):
        super().receiveOdometry(message)
        self.estimator.motion.add_velocity(seconds(message.header.stamp), message.twist.twist.linear.x)

    def receiveImu(self, message):
        super().receiveImu(message)
        self.estimator.motion.add_imu(seconds(message.header.stamp), yaw(message.orientation), message.angular_velocity.z)

    def _receive_pose(self, message):
        if message.header.frame_id == 'map':
            p = message.pose.pose
            self.estimator.set_slam(Pose(seconds(message.header.stamp), p.position.x, p.position.y, yaw(p.orientation)))

    def _pump(self):
        pause = .02-(time.monotonic()-self._last_pump)
        if pause > 0:
            time.sleep(pause)
        # Drain callbacks, including TF, rather than consuming just one sensor
        # message per controller cycle. QoS keeps sensor queues at depth one.
        for _ in range(16):
            rclpy.spin_once(self, timeout_sec=0.0)
        self._last_pump = time.monotonic()

    def _now(self):
        return self.get_clock().now().nanoseconds/1e9

    def _pose(self):
        self._pump()
        now = self._now()
        try:
            tf = self.tf.lookup_transform('map', self.axle_frame, Time())
        except TransformException as exc:
            raise FeedbackUnavailable('Waiting for SLAM map -> axle transform') from exc
        if not -.5 <= now-seconds(tf.header.stamp) <= 2.0:
            raise FeedbackUnavailable('SLAM transform heartbeat is stale')
        motion = self.estimator.motion
        latest = motion.latest
        anchor = self.estimator.anchor
        first = max(motion.velocity[0][0], motion.angles[0][0])
        if anchor is None or anchor.t < first:
            t = min(latest, seconds(tf.header.stamp))
            if t < first:
                raise FeedbackUnavailable('Waiting for overlapping TF and sensor history')
            try:
                seed = self.tf.lookup_transform('map', self.axle_frame, Time(seconds=t)).transform
            except TransformException as exc:
                raise FeedbackUnavailable('Waiting for time-aligned initial SLAM pose') from exc
            self.estimator.anchor = Pose(t, seed.translation.x, seed.translation.y, yaw(seed.rotation))
        pose = self.estimator.current(now)
        if time.monotonic()-self._last_trace >= .1:
            self._last_trace = time.monotonic()
            self._trace('pose', capture_anchor=self.estimator.last_slam_stamp if math.isfinite(self.estimator.last_slam_stamp) else None,
                        sensor_time=latest, t=pose.t, axle=[pose.x, pose.y], yaw=pose.yaw)
        return pose

    def _trace(self, event, **fields):
        self._trace_file.write(json.dumps({'event': event, 'wall_time': time.time(), **fields}, allow_nan=False)+'\n')

    def reference(self, cell, heading):
        if type(heading) is not int or heading not in range(4):
            raise ValueError('Start heading must be 0=right, 1=up, 2=left, 3=down')
        self.cell, self.heading = cell, heading
        self._until(lambda: self.tf.can_transform(self.axle_frame, self.body_frame, Time()), timeout=10)
        body = self.tf.lookup_transform(self.axle_frame, self.body_frame, Time()).transform
        if abs(body.translation.x+AXLE_OFFSET) > .001 or abs(body.translation.y) > .001:
            raise ValueError('SLAM body/axle geometry differs from main AXLE_OFFSET')
        deadline = time.monotonic()+10
        while True:
            try:
                pose = self._pose()
                break
            except FeedbackUnavailable:
                self.velocity.publish(Twist())
                if time.monotonic() > deadline:
                    raise
        # Grid centers refer to the body. SLAM /pose refers to the axle.
        # Apply the body offset exactly here; main's turn geometry is retained.
        self.frame = GridFrame(self.centre(cell), pose.point(-AXLE_OFFSET),
                               wrap(pose.yaw-heading*math.pi/2))
        self.yaw0 = self.readYaw()-heading*math.pi/2
        self._trace('reference', cell=cell, heading=heading,
                    grid_origin=self.frame.grid_origin, map_origin=self.frame.map_origin,
                    rotation=self.frame.rotation)

    def axle(self, odom=None):
        pose = self._pose()
        return self.frame.to_grid(pose.x, pose.y)

    def motionLag(self, message, seen):
        return 0.0  # _pose() has already predicted to current time.

    def readYaw(self):
        self._pump()
        return self.estimator.motion.heading(self._now())

    def yawError(self):
        if self._turning:
            return super().yawError()
        return wrap(self.frame.heading(self.heading)-self._pose().yaw)

    def turn(self, sign):
        pose = self._pose()
        self.yaw0 = self.estimator.motion.heading(pose.t)-pose.yaw+self.frame.rotation
        self._turning = True
        self._trace('turn_start', sign=sign, heading=self.heading)
        try:
            super().turn(sign)
            for _ in range(CORRECTIONS):
                self._refresh_after_stop()
                self._pause()
                if abs(super().yawError()) <= YAW_TOLERANCE:
                    break
                super().turn(0)
        finally:
            self._turning = False
            self._trace('turn_end', heading=self.heading)
        self._refresh_after_stop()

    def driveTo(self, target, steer=False):
        self._trace('drive_start', target=target, steer=steer)
        super().driveTo(target, steer)
        self._refresh_after_stop()
        self._trace('drive_end', target=target)

    def _refresh_after_stop(self):
        # A delayed pre-braking sample must not keep predicting forward into
        # the next action. Wait for capture-time feedback after the zero command;
        # this is not a position/angle acceptance gate or a route-length limit.
        stopped_at, deadline = self._now(), time.monotonic()+3
        while self.estimator.motion.latest < stopped_at:
            self.velocity.publish(Twist())
            self._pump()
            if time.monotonic() > deadline:
                raise FeedbackUnavailable('No feedback captured after the stop command')

    def _pause(self):
        deadline = time.monotonic()+SETTLE_PAUSE
        self._until(lambda: time.monotonic() >= deadline)

    def settle(self):
        f = DIRECTIONS[self.heading]
        tx, ty = self.centre(self.cell, AXLE_OFFSET)
        for attempt in range(CORRECTIONS+1):
            self._pause()
            x, y = self.axle()
            error = self.yawError()
            side = (ty-y)*f[0]-(tx-x)*f[1]
            self._trace('settle', cell=self.cell, axle=[x, y], yaw_error=error, attempt=attempt)
            if abs(error) <= SETTLE_ANGLE and math.hypot(tx-x, ty-y) <= SETTLE_DISTANCE:
                return
            if attempt == CORRECTIONS:
                raise RuntimeError('Could not reach the centre of the cell')
            if abs(side) > SETTLE_DISTANCE:
                Robot.face(self, (-f[1], f[0]) if side > 0 else (f[1], -f[0]))
                Robot.face(self, f)
            else:
                self.turn(0)
                self.driveTo((tx, ty))

    def face(self, direction):
        heading = self.heading
        super().face(direction)
        if self.heading != heading:
            self.settle()

    def move(self, position, nextPosition):
        self._trace('move_start', cell=position, target_cell=nextPosition)
        super().move(position, nextPosition)
        self.settle()
        self._trace('move_end', target_cell=nextPosition)

    def readLidar(self, position, cells):
        if not cells:
            return {}
        observations = {cell: [] for cell in cells}
        stamps = set()
        deadline = time.monotonic()+5
        while len(stamps) < 3:
            if time.monotonic() > deadline:
                raise FeedbackUnavailable('Waiting for three distinct laser scans')
            scan = self._fresh('scan')
            t = seconds(scan.header.stamp)
            if t in stamps:
                continue
            self._pose()  # Check freshness and initialize the absolute anchor.
            try:
                pose = self.estimator.at(t)
                laser = self.tf.lookup_transform(self.axle_frame, scan.header.frame_id, Time(seconds=t)).transform
            except (FeedbackUnavailable, TransformException):
                continue
            stamps.add(t)
            c, s = math.cos(pose.yaw), math.sin(pose.yaw)
            origin = (pose.x+c*laser.translation.x-s*laser.translation.y,
                      pose.y+s*laser.translation.x+c*laser.translation.y)
            body = pose.point(-AXLE_OFFSET)
            rays = []
            for i, distance in enumerate(scan.ranges):
                a = pose.yaw+yaw(laser.rotation)+scan.angle_min+i*scan.angle_increment
                valid = math.isfinite(distance) and scan.range_min <= distance <= scan.range_max
                rays.append((math.cos(a), math.sin(a), distance if valid else None))
            # Neighbour geometry follows the fixed grid direction from the
            # measured body position. A translation correction cannot drag a
            # side wall into a supposedly occupied adjacent planning cell.
            for cell in cells:
                dx, dy = (cell[0]-position[0])*CELL_SIZE, -(cell[1]-position[1])*CELL_SIZE
                c, s = math.cos(self.frame.rotation), math.sin(self.frame.rotation)
                target = (body[0]+c*dx-s*dy, body[1]+s*dx+c*dy)
                observations[cell].append(observe_box(body, origin, rays, target))
        result = {cell: combine_observations(obs) for cell, obs in observations.items()}
        self._trace('scan', cell=position, readings=[{'cell': k, 'state': v} for k, v in result.items()])
        return {cell: state for cell, state in result.items() if state is not None}

    def stop(self):
        try:
            super().stop()
        finally:
            self._trace_file.close()
