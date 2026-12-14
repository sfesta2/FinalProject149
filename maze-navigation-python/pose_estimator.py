"""Time-aligned SLAM poses with short wheel/IMU prediction. No ROS dependency."""
from bisect import bisect_left
from dataclasses import dataclass
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class FeedbackUnavailable(RuntimeError):
    pass


@dataclass(frozen=True)
class Pose:
    t: float
    x: float
    y: float
    yaw: float

    def point(self, forward=0.0):
        return self.x+forward*math.cos(self.yaw), self.y+forward*math.sin(self.yaw)


class MotionHistory:
    """Keep capture-time samples; never integrate the drifting odometry position.

    Wheel forward velocity and IMU heading must describe the same forward axis.
    Extrapolation covers transport delay only and is explicitly bounded.
    """
    def __init__(self, retention=120.0, max_extrapolation=1.25):
        self.velocity, self.angles = [], []
        self.retention = retention
        self.max_extrapolation = max_extrapolation

    def _append(self, rows, row):
        if not all(math.isfinite(x) for x in row):
            return False
        if rows and row[0] <= rows[-1][0]:
            return False
        rows.append(row)
        first = bisect_left([r[0] for r in rows], row[0]-self.retention)
        if first > 1:
            del rows[:first-1]
        return True

    def add_velocity(self, t, speed):
        return self._append(self.velocity, (t, speed))

    def add_imu(self, t, angle, yaw_rate):
        return self._append(self.angles, (t, angle, yaw_rate))

    @property
    def latest(self):
        if not self.velocity or not self.angles:
            raise FeedbackUnavailable('Waiting for wheel velocity and IMU')
        return min(self.velocity[-1][0], self.angles[-1][0])

    def _sample(self, rows, t, angular=False):
        if not rows or t < rows[0][0]-1e-6:
            raise FeedbackUnavailable('Motion history does not cover pose timestamp')
        if t > rows[-1][0]:
            lag = t-rows[-1][0]
            if lag > self.max_extrapolation:
                raise FeedbackUnavailable('Capture-time feedback is stale')
            return rows[-1][1] + (rows[-1][2]*lag if angular else 0.0)
        i = bisect_left([r[0] for r in rows], t)
        if i == 0 or rows[i][0] == t:
            return rows[i][1]
        a, b = rows[i-1], rows[i]
        difference = wrap(b[1]-a[1]) if angular else b[1]-a[1]
        return a[1] + difference*(t-a[0])/(b[0]-a[0])

    def heading(self, t):
        return self._sample(self.angles, t, angular=True)

    def delta(self, start, end):
        """Return translation in the start IMU axes and relative heading."""
        if end < start:
            x, y, angle = self.delta(end, start)
            c, s = math.cos(angle), math.sin(angle)
            return -c*x-s*y, s*x-c*y, -angle
        angle0, angle1 = self.heading(start), self.heading(end)
        self._sample(self.velocity, start)
        self._sample(self.velocity, end)
        knots = sorted({start, end, *[r[0] for r in self.velocity if start < r[0] < end],
                        *[r[0] for r in self.angles if start < r[0] < end]})
        x = y = 0.0
        for a, b in zip(knots, knots[1:]):
            t = (a+b)/2
            speed = self._sample(self.velocity, t)
            angle = wrap(self.heading(t)-angle0)
            x += speed*math.cos(angle)*(b-a)
            y += speed*math.sin(angle)*(b-a)
        return x, y, wrap(angle1-angle0)


class PoseEstimator:
    def __init__(self, **history_options):
        self.motion = MotionHistory(**history_options)
        self.anchor = None
        self.last_slam_stamp = -math.inf

    def set_slam(self, pose):
        if not all(math.isfinite(v) for v in (pose.t, pose.x, pose.y, pose.yaw)):
            return False
        if pose.t < self.last_slam_stamp:
            return False
        self.anchor = pose
        self.last_slam_stamp = pose.t
        return True

    def at(self, t):
        if self.anchor is None:
            raise FeedbackUnavailable('Waiting for a SLAM pose')
        a = self.anchor
        x, y, angle = self.motion.delta(a.t, t)
        c, s = math.cos(a.yaw), math.sin(a.yaw)
        return Pose(t, a.x+c*x-s*y, a.y+s*x+c*y, wrap(a.yaw+angle))

    def current(self, now):
        # Keep an old stationary SLAM fix usable without retaining unlimited
        # history. Rebase only to measured time, never to extrapolated time.
        latest = self.motion.latest
        if self.anchor is not None and latest > self.anchor.t:
            self.anchor = self.at(latest)
        return self.at(now)


@dataclass(frozen=True)
class GridFrame:
    """Fixed grid (x right, y down) to SLAM (x/y right-handed) alignment."""
    grid_origin: tuple
    map_origin: tuple
    rotation: float

    def to_grid(self, x, y):
        dx, dy = x-self.map_origin[0], y-self.map_origin[1]
        c, s = math.cos(self.rotation), math.sin(self.rotation)
        return self.grid_origin[0]+c*dx+s*dy, self.grid_origin[1]+s*dx-c*dy

    def to_map(self, x, y):
        dx, dy = x-self.grid_origin[0], -(y-self.grid_origin[1])
        c, s = math.cos(self.rotation), math.sin(self.rotation)
        return self.map_origin[0]+c*dx-s*dy, self.map_origin[1]+s*dx+c*dy

    def heading(self, cardinal):
        return wrap(self.rotation+cardinal*math.pi/2)
