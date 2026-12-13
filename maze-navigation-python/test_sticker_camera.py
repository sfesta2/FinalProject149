"""Photo-stop regression tests. Run with ROS Humble sourced."""
import base64
import json
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from main import Mission
from sticker_camera import HOME, PAN_MAX, PAN_MIN, SETTLE_NS, StickerCamera


class PhotoStopTest(unittest.TestCase):
    def setUp(self):
        patcher = patch("sticker_camera.subprocess.Popen")
        self.spawn = patcher.start()
        self.addCleanup(patcher.stop)
        self.spawn.return_value.poll.return_value = None
        self.robot = Mock()
        self.robot.create_subscription.return_value.topic_name = "/maze_robot/local_stickers"
        self.camera = self.robot.stickers = StickerCamera(self.robot)
        self.clock = self.robot.get_clock().now()
        self.clock.nanoseconds = 10**9
        self.mission = Mission(self.robot)
        self.mission.grid = [[0, 0, 1]]
        self.mission.position = self.mission.start = (0, 0)
        self.mission.remaining = self.mission.targets = ((2, 0),)
        self.mission.updatePicturePositions()

    def arrive(self):
        self.mission.state = "CHECK_TARGET"
        self.mission.step()
        self.robot.create_subscription.assert_not_called()
        self.spawn.assert_not_called()
        self.mission.position = (1, 0)
        self.mission.state = "CHECK_TARGET"
        self.mission.step()
        self.robot.faceTarget.assert_called_once_with((1, 0), (2, 0))
        self.robot.create_subscription.assert_called_once()
        self.spawn.assert_called_once()
        self.assertEqual(self.spawn.call_args.args[0][-1], "/maze_robot/local_stickers")
        self.assertEqual(self.mission.state, "SEARCH_STICKER")

    def result(self, box=None, jpeg=None, age=0):
        return Mock(data=json.dumps(dict(stamp_ns=self.clock.nanoseconds - age, selected=box,
                                         aligned=False, found=False, centered_frames=0, jpeg=jpeg)))

    def frame(self, box=None, jpeg=None, advance=SETTLE_NS + 1, age=0):
        self.clock.nanoseconds += advance
        self.camera.receive(self.result(box, jpeg, age))
        self.mission.step()

    flower = dict(xyxy=[2, 6, 22, 36], center_px=[12, 21], offset_px=[-148, -99],
                  confidence=0.98, **{"class": "flower"})

    def test_twenty_empty_frames_then_one_off_center_hit_resumes(self):
        self.arrive()
        for _ in range(20):
            self.frame()
            self.assertEqual(self.mission.state, "SEARCH_STICKER")
        commands = [call.args[0] for call in self.camera.ptz.publish.call_args_list]
        self.assertEqual({c.y for c in commands}, {HOME[1]})
        self.assertEqual((min(c.x for c in commands), max(c.x for c in commands)), (PAN_MIN, PAN_MAX))
        image = np.zeros((240, 320, 3), np.uint8)
        jpeg = base64.b64encode(cv2.imencode(".jpg", image)[1]).decode("ascii")
        self.frame(self.flower, jpeg, advance=1)  # The gimbal may still be settling.
        self.assertEqual(self.mission.state, "CHECK_TARGET")
        self.assertEqual(self.mission.remaining, ())
        saved = cv2.imdecode(np.frombuffer(self.mission.pictures[0]["image"], np.uint8), cv2.IMREAD_COLOR)
        self.assertGreater(int(saved[:, :, 1].max()), 100)
        self.assertIsNone(self.camera.subscription)
        self.spawn.return_value.terminate.assert_called_once()
        self.mission.step()
        self.assertEqual(self.mission.state, "CHECK_DONE")

    def test_delayed_hit_from_current_stop_survives_later_empty_frame(self):
        self.arrive()
        self.clock.nanoseconds += 3 * 10**9
        self.camera.receive(self.result(self.flower, age=2 * 10**9))
        self.camera.receive(self.result())
        self.mission.step()
        self.assertEqual(self.mission.remaining, ())
        self.assertIsNone(self.mission.pictures[0]["image"])
        self.robot.get_logger.return_value.warning.assert_called()

    def test_rejects_positive_from_before_arrival_or_future(self):
        self.arrive()
        self.frame(self.flower, age=2 * 10**9)
        self.frame(self.flower, age=-1)
        self.assertEqual(self.mission.state, "SEARCH_STICKER")
        self.assertEqual(self.camera.rejected, 2)
        self.assertEqual(self.mission.remaining, ((2, 0),))

    def test_first_frame_hit_with_damaged_jpeg_still_marks_found(self):
        self.arrive()
        self.frame(self.flower, jpeg="not a jpeg", advance=1)
        self.assertEqual(self.mission.state, "CHECK_TARGET")
        self.assertEqual(self.mission.remaining, ())
        self.assertIsNone(self.mission.pictures[0]["image"])

    def test_pause_releases_detector_and_retry_requests_it_again(self):
        self.arrive()
        self.camera.deadline = 0
        self.mission.step()
        self.assertEqual(self.mission.state, "PHOTO_PAUSED")
        self.assertIsNone(self.camera.subscription)
        self.assertIn("results=0", self.robot.get_logger.return_value.warning.call_args.args[0])
        self.robot.destroy_subscription.assert_called_once()
        self.spawn.return_value.terminate.assert_called_once()
        self.assertTrue(self.camera.retry(None, Mock()).success)
        self.assertEqual(self.robot.create_subscription.call_count, 2)
        self.assertEqual(self.spawn.call_count, 2)

    def test_worker_failure_pauses_the_target(self):
        self.arrive()
        self.spawn.return_value.poll.return_value = 1
        self.mission.step()
        self.assertEqual(self.mission.state, "PHOTO_PAUSED")
        self.assertIsNone(self.camera.worker)
        self.assertEqual(self.mission.remaining, ((2, 0),))

    def test_external_mode_does_not_start_local_worker(self):
        camera = StickerCamera(self.robot, local=False)
        camera.start()
        self.spawn.assert_not_called()
        self.assertEqual(self.robot.create_subscription.call_args.args[1], "/maze/stickers")


if __name__ == "__main__":
    unittest.main()
