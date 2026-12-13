"""Photo-stop regression tests. Run with ROS Humble sourced."""
import json
import unittest
from unittest.mock import Mock, patch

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

    def frame(self, box=None, advance=SETTLE_NS + 1):
        self.clock.nanoseconds += advance
        self.camera.receive(Mock(data=json.dumps(dict(stamp_ns=self.clock.nanoseconds,
                                 frame_size=[320, 240], selected=box, aligned=False))))
        self.mission.step()

    def test_horizontal_sweep_and_alignment(self):
        self.arrive()
        for _ in range(15):
            self.frame()
        commands = [call.args[0] for call in self.camera.ptz.publish.call_args_list]
        self.assertEqual({c.y for c in commands}, {HOME[1]})
        self.assertEqual((min(c.x for c in commands), max(c.x for c in commands)), (PAN_MIN, PAN_MAX))
        self.camera.point(65.)
        self.frame({"offset_px": [60, -90]})
        self.assertEqual(self.mission.state, "ALIGN_STICKER")
        self.assertEqual(self.camera.pan, 70.)
        self.frame(advance=1)
        self.assertEqual(self.camera.pan, 70.)
        self.frame()
        self.assertEqual(self.mission.state, "SEARCH_STICKER")

    def test_pause_releases_detector_and_retry_requests_it_again(self):
        self.arrive()
        self.camera.deadline = 0
        self.mission.step()
        self.assertEqual(self.mission.state, "PHOTO_PAUSED")
        self.assertIsNone(self.camera.subscription)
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
