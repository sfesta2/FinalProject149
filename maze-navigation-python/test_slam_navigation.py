"""Adapter boundary tests; ROS imports required, but no ROS node is started."""
import importlib.util
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if importlib.util.find_spec('rclpy') is None:
    raise unittest.SkipTest('Run adapter tests in the ROS virtual machine')

from slam_navigation import SlamNavigation
from pose_estimator import Pose, PoseEstimator, GridFrame
from robot import Robot


class AdapterTests(unittest.TestCase):
    def robot(self):
        n = object.__new__(SlamNavigation)
        n.body_frame, n.axle_frame = 'slam_body', 'base_footprint'
        n._trace = lambda *a, **k: None
        n.readYaw = lambda: .8
        n._refresh_after_stop = lambda: None
        n._until = lambda callback, **kwargs: self.assertTrue(callback())
        body = SimpleNamespace(translation=SimpleNamespace(x=-.056, y=0))
        n.tf = SimpleNamespace(can_transform=lambda *a: True,
                               lookup_transform=lambda *a: SimpleNamespace(transform=body))
        n.estimator = PoseEstimator()
        n.estimator.motion.add_imu(0, .8, 0)
        return n

    def test_reference_converts_body_and_axle_exactly_once(self):
        for heading in range(4):
            n = self.robot()
            n._pose = lambda: Pose(0, 10, 20, .3)
            n.reference((1, 2), heading)
            x, y = n.axle()
            tx, ty = n.centre((1, 2), .056)
            self.assertAlmostEqual(x, tx)
            self.assertAlmostEqual(y, ty)
            body = n.frame.to_grid(*n._pose().point(-.056))
            self.assertAlmostEqual(body[0], .525)
            self.assertAlmostEqual(body[1], .875)

    def test_turn_uses_global_target_with_frozen_imu_loop(self):
        n = self.robot()
        n.heading, n.frame = 0, GridFrame((0, 0), (0, 0), .3)
        n._pose = lambda: Pose(0, 0, 0, .2)
        errors = []
        def turn(robot, sign):
            self.assertTrue(robot._turning)
            robot.heading = (robot.heading+sign)%4
            errors.append(Robot.yawError(robot))
        with patch.object(Robot, 'turn', turn):
            n.turn(1)
        self.assertAlmostEqual(errors[0], math.pi/2+.1)
        self.assertFalse(n._turning)

    def test_logical_move_requires_measured_target_cell(self):
        n = self.robot()
        n.frame = GridFrame((0, 0), (0, 0), 0)
        with patch.object(Robot, 'move', lambda *args: None):
            n._pose = lambda: Pose(0, .525+.056, -.175, 0)
            n.move((0, 0), (1, 0))
            n._pose = lambda: Pose(0, .175+.056, -.175, 0)
            with self.assertRaises(RuntimeError):
                n.move((0, 0), (1, 0))
