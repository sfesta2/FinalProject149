import math
import unittest

from pose_estimator import Pose, PoseEstimator, MotionHistory, GridFrame, FeedbackUnavailable


class PredictionTests(unittest.TestCase):
    def history(self, turn=0.0, speed=.12):
        m = MotionHistory()
        for i in range(101):
            t = i/100
            m.add_velocity(t, speed)
            m.add_imu(t, turn*t, turn)
        return m

    def test_delayed_scan_is_predicted_to_current_time_once(self):
        e = PoseEstimator()
        e.motion = self.history()
        e.set_slam(Pose(.5, 2, 3, math.pi/2))
        p = e.current(1.2)
        self.assertAlmostEqual(p.x, 2)
        self.assertAlmostEqual(p.y, 3+.12*.7)
        self.assertEqual(e.anchor.t, 1.0)  # Never rebase to extrapolated time.
        self.assertAlmostEqual(e.current(1.2).y, p.y)

    def test_absolute_correction_replaces_wheel_drift_at_capture_time(self):
        e = PoseEstimator()
        e.motion = self.history(speed=.15)
        e.set_slam(Pose(0, 0, 0, 0))
        self.assertAlmostEqual(e.current(1).x, .15)
        e.set_slam(Pose(.8, .08, 0, 0))
        self.assertAlmostEqual(e.current(1).x, .11)
        # Re-optimization may correct the same capture timestamp.
        self.assertTrue(e.set_slam(Pose(.8, .07, 0, 0)))
        self.assertAlmostEqual(e.current(1).x, .10)
        self.assertFalse(e.set_slam(Pose(.7, 99, 99, 0)))

    def test_curved_forward_motion_and_inverse(self):
        m = self.history(turn=math.pi/2, speed=1)
        x, y, a = m.delta(0, 1)
        self.assertAlmostEqual(x, 2/math.pi, places=4)
        self.assertAlmostEqual(y, 2/math.pi, places=4)
        self.assertAlmostEqual(a, math.pi/2)
        rx, ry, ra = m.delta(1, 0)
        self.assertAlmostEqual(rx, -y)
        self.assertAlmostEqual(ry, x)
        self.assertAlmostEqual(ra, -a)

    def test_wrap_boundary_does_not_create_full_turn(self):
        m = MotionHistory()
        m.add_velocity(0, 1); m.add_velocity(1, 1)
        m.add_imu(0, math.radians(179), 0)
        m.add_imu(1, math.radians(-179), 0)
        x, y, angle = m.delta(0, 1)
        self.assertGreater(x, .99)
        self.assertLess(abs(y), .02)
        self.assertAlmostEqual(angle, math.radians(2))

    def test_delayed_duplicate_and_invalid_sensor_samples(self):
        m = self.history()
        self.assertFalse(m.add_velocity(.1, 9))
        self.assertFalse(m.add_velocity(1, 9))
        self.assertFalse(m.add_velocity(2, float('nan')))
        with self.assertRaises(FeedbackUnavailable):
            m.delta(0, 3)

    def test_braking_feedback_removes_old_velocity_prediction(self):
        e = PoseEstimator()
        e.motion = self.history()
        e.set_slam(Pose(0, 0, 0, 0))
        self.assertAlmostEqual(e.current(1.5).x, .18)
        e.motion.add_velocity(1.01, 0)
        e.motion.add_velocity(1.5, 0)
        e.motion.add_imu(1.5, 0, 0)
        self.assertLess(e.current(1.6).x, .122)

    def test_stationary_rebase_survives_history_retention(self):
        e = PoseEstimator(retention=1)
        e.set_slam(Pose(0, 1, 2, 0))
        for i in range(101):
            t = i*.1
            e.motion.add_velocity(t, 0)
            e.motion.add_imu(t, 0, 0)
            self.assertAlmostEqual(e.current(t).x, 1)


class GeometryTests(unittest.TestCase):
    def test_body_at_cell_center_leaves_axle_ahead_once(self):
        for heading in range(4):
            angle = -.7+heading*math.pi/2
            axle = Pose(0, 2, 3, angle)
            frame = GridFrame((.175, .175), axle.point(-.056), -.7)
            body = frame.to_grid(*axle.point(-.056))
            self.assertAlmostEqual(body[0], .175)
            self.assertAlmostEqual(body[1], .175)
            x, y = frame.to_grid(axle.x, axle.y)
            self.assertAlmostEqual(x, .175+.056*math.cos(heading*math.pi/2))
            self.assertAlmostEqual(y, .175-.056*math.sin(heading*math.pi/2))

    def test_grid_y_down_roundtrip_and_fixed_origin(self):
        frame = GridFrame((.175, .175), (4, 7), .4)
        for cell in [(0, 0), (3, 4), (2, 1), (0, 0)]:
            x, y = (cell[0]+.5)*.35, (cell[1]+.5)*.35
            gx, gy = frame.to_grid(*frame.to_map(x, y))
            self.assertAlmostEqual(gx, x)
            self.assertAlmostEqual(gy, y)


if __name__ == '__main__':
    unittest.main()
