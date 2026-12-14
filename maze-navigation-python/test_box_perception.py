"""Direct-ray box regressions; never opens ROS or commands the car."""
import json
import math
from pathlib import Path
import unittest

from box_perception import BoxObservation, observe_box, combine_observations


def rays_to(points, origin=(0, 0)):
    rays = []
    for x, y in points:
        dx, dy = x-origin[0], y-origin[1]
        distance = math.hypot(dx, dy)
        rays.append((dx/distance, dy/distance, distance))
    return rays


def face(depth=.22, slope=0, offset=0):
    return [(depth+slope*y, y+offset) for y in [i*.02 for i in range(-6, 7)]]


class DirectBoxTests(unittest.TestCase):
    def observe(self, points, origin=(0, 0)):
        return observe_box((0, 0), origin, rays_to(points, origin), (.35, 0))

    def test_facing_box_blocks(self):
        result = self.observe(face())
        self.assertEqual(result.state, 1)
        self.assertAlmostEqual(result.face_depth, .22)

    def test_nearest_face_wins_over_wider_farther_face(self):
        # Near box covers the centre; exposed ends of a farther box are visible
        # around it. The farther, wider face must not supply the reported range.
        near = [(.22, i*.02) for i in range(-3, 4)]
        far = [(.34, i*.02) for i in range(-10, 11) if abs(i) >= 6]
        result = self.observe(near+far)
        self.assertEqual(result.state, 1)
        self.assertAlmostEqual(result.face_depth, .22, delta=.015)

    def test_rotated_box_face_blocks(self):
        self.assertEqual(self.observe(face(.25, slope=.7)).state, 1)

    def test_parallel_side_wall_does_not_block_return_cell(self):
        result = self.observe([(i*.01, .11) for i in range(15, 38)])
        self.assertIsNone(result.state)

    def test_side_wall_plus_clear_central_rays_is_free(self):
        result = self.observe([(i*.01, .11) for i in range(15, 38)]+face(.7))
        self.assertEqual(result.state, 0)

    def test_far_boundary_box_face_is_not_this_cell(self):
        result = self.observe(face(.50))
        self.assertEqual(result.state, 0)

    def test_missing_returns_are_not_free(self):
        result = observe_box((0, 0), (0, 0), [(1, 0, None)], (.35, 0))
        self.assertIsNone(result.state)

    def test_near_occlusion_is_unknown(self):
        self.assertIsNone(self.observe(face(.08)).state)

    def test_short_cluster_does_not_block(self):
        self.assertIsNone(self.observe([(.22, i*.01) for i in range(-2, 3)]).state)

    def test_disconnected_points_cannot_fake_face(self):
        self.assertIsNone(self.observe([(.22, -.12), (.22, -.06), (.22, .06), (.22, .12)]).state)

    def test_box_outside_central_corridor_is_not_a_blocking_face(self):
        self.assertIsNone(self.observe(face(offset=.18)).state)

    def test_laser_offset_preserved(self):
        result = self.observe(face(), origin=(-.028, 0))
        self.assertEqual(result.state, 1)
        self.assertAlmostEqual(result.face_depth, .22)

    def test_new_box_on_return_route_is_detected(self):
        points = [(-x, y) for x, y in face()]
        result = observe_box((0, 0), (-.028, 0), rays_to(points, (-.028, 0)), (-.35, 0))
        self.assertEqual(result.state, 1)

    def test_votes_require_agreement_and_consistent_box_depth(self):
        free = BoxObservation(0, 'clear')
        blocked = BoxObservation(1, 'face', .22, .12)
        unknown = BoxObservation(None, 'occluded')
        self.assertEqual(combine_observations([free, free, unknown]), 0)
        self.assertEqual(combine_observations([blocked, blocked, unknown]), 1)
        self.assertIsNone(combine_observations([free, blocked, blocked]))
        self.assertIsNone(combine_observations([blocked, unknown, unknown]))
        self.assertIsNone(combine_observations([blocked, BoxObservation(1, 'jump', .29, .12)]))

    def test_recorded_scans_keep_return_corridor_and_detect_actual_boxes(self):
        fixtures = json.loads((Path(__file__).parent/'test-data/box-direct-scans.json').read_text())
        for frame in fixtures:
            for case in frame['cases']:
                with self.subTest(source=frame['source'], cell=case['cell']):
                    target = [r+.35*d for r, d in zip(frame['robot'], case['direction'])]
                    result = observe_box(frame['robot'], frame['laser'], frame['rays'], target)
                    self.assertEqual(result.state, case['expected'])
                    if result.state == 0:
                        self.assertGreaterEqual(result.clear_rays, 30)
                    else:
                        self.assertGreaterEqual(result.face_span, .19)


if __name__ == '__main__':
    unittest.main()
