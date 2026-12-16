"""Photo-stop regression tests. Run with ROS Humble sourced."""
import base64
import json
import unittest
from pathlib import Path
import tempfile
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
        self.jpeg = base64.b64encode(cv2.imencode(".jpg", np.zeros((240, 320, 3), np.uint8))[1]).decode("ascii")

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

    def result(self, box=None, jpeg=None, age=0, detections=None):
        return Mock(data=json.dumps(dict(stamp_ns=self.clock.nanoseconds - age, selected=box,
                                         detections=detections or [],
                                         aligned=False, found=False, centered_frames=0, jpeg=jpeg)))

    def frame(self, box=None, jpeg=None, advance=SETTLE_NS + 1, age=0):
        self.clock.nanoseconds += advance
        self.camera.receive(self.result(box, jpeg, age))
        self.mission.step()

    flower = dict(xyxy=[2, 6, 22, 36], center_px=[12, 21], offset_px=[-148, -99],
                  confidence=0.98, **{"class": "flower"})
    candy = dict(xyxy=[80, 90, 120, 140], center_px=[100, 115], offset_px=[-60, -5],
                 confidence=0.85, **{"class": "candy"})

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
        self.frame(self.flower, jpeg)
        self.assertEqual(self.mission.state, "CHECK_TARGET")
        self.assertEqual(self.mission.remaining, ())
        saved = cv2.imdecode(np.frombuffer(self.mission.pictures[0]["image"], np.uint8), cv2.IMREAD_COLOR)
        self.assertGreater(int(saved[:, :, 1].max()), 100)
        self.assertEqual(self.mission.pictures[0]["class"], "flower")
        self.assertEqual(self.mission.pictures[0]["confidence"], .98)
        self.robot.sendPictures.assert_called_once_with(self.mission.pictures)
        self.assertIsNone(self.camera.subscription)
        self.spawn.return_value.terminate.assert_called_once()
        self.mission.step()
        self.assertEqual(self.mission.state, "CHECK_DONE")

    def test_fresh_hit_survives_later_empty_frame(self):
        self.arrive()
        self.clock.nanoseconds += SETTLE_NS + 1
        self.camera.receive(self.result(self.flower, self.jpeg))
        self.clock.nanoseconds += 1
        self.camera.receive(self.result())
        self.mission.step()
        self.assertEqual(self.mission.remaining, ())
        self.assertIsNotNone(self.mission.pictures[0]["image"])

    def test_rejects_positive_from_before_arrival_or_future(self):
        self.arrive()
        self.frame(self.flower, age=2 * 10**9)
        self.frame(self.flower, age=-1)
        self.assertEqual(self.mission.state, "SEARCH_STICKER")
        self.assertEqual(self.camera.rejected, 2)
        self.assertEqual(self.mission.remaining, ((2, 0),))

    def test_damaged_photo_keeps_target_pending_until_a_valid_photo_arrives(self):
        self.arrive()
        self.frame(self.flower, jpeg="not a jpeg")
        self.assertEqual(self.mission.state, "SEARCH_STICKER")
        self.assertEqual(self.mission.remaining, ((2, 0),))
        self.assertEqual(self.mission.pictures, [])
        self.robot.sendPictures.assert_not_called()
        self.frame(self.flower, self.jpeg)
        self.assertEqual(self.mission.state, "CHECK_TARGET")
        self.assertEqual(self.mission.remaining, ())
        self.assertIsNotNone(self.mission.pictures[0]["image"])

    def test_missing_photo_does_not_complete_target(self):
        self.arrive()
        self.frame(self.flower)
        self.assertEqual(self.mission.state, "SEARCH_STICKER")
        self.assertEqual(self.mission.pictures, [])

    def test_hit_during_pan_settle_and_old_hit_are_rejected(self):
        self.arrive()
        self.frame(self.flower, self.jpeg, advance=1)
        self.clock.nanoseconds += 4 * 10**9
        self.camera.receive(self.result(self.flower, self.jpeg, age=3 * 10**9))
        self.mission.step()
        self.assertEqual(self.mission.pictures, [])
        self.assertEqual(self.camera.rejected, 2)

    def test_same_class_at_second_target_sweeps_until_new_class(self):
        self.mission.grid = [[1, 0, 1]]
        self.mission.position = self.mission.start = (1, 0)
        self.mission.remaining = self.mission.targets = ((0, 0), (2, 0))
        self.mission.updatePicturePositions()
        self.mission.state = "CHECK_TARGET"
        self.mission.step()
        self.frame(self.flower, self.jpeg)
        self.mission.step()  # Begin the second target.
        self.assertEqual(self.camera.used_classes, {"flower"})
        pan = self.camera.pan
        self.frame(self.flower, self.jpeg)
        self.assertEqual(self.mission.state, "SEARCH_STICKER")
        self.assertEqual(self.mission.remaining, ((2, 0),))
        self.assertNotEqual(self.camera.pan, pan)
        self.assertEqual(len(self.mission.pictures), 1)
        self.frame(self.candy, self.jpeg)
        self.assertEqual(self.mission.remaining, ())
        self.assertEqual([p["class"] for p in self.mission.pictures], ["flower", "candy"])
        self.assertEqual(self.robot.sendPictures.call_count, 2)
        self.assertIsNone(self.camera.subscription)

        # A new map gets its own class assignments, rather than inheriting the last run.
        self.robot.receiveMap.return_value = dict(map=[[1, 0, 1]], start=[1, 0],
                                                 num_targets=2, targets=[[0, 0], [2, 0]])
        self.mission.state = "WAIT_FOR_MAP"
        self.mission.step()
        self.mission.step()
        self.assertEqual(self.camera.used_classes, set())
        self.assertEqual(self.mission.pictures, [])

    def test_new_class_in_same_frame_is_not_hidden_by_selected_duplicate(self):
        self.arrive()
        self.camera.used_classes = frozenset({"flower"})
        self.clock.nanoseconds += SETTLE_NS + 1
        self.camera.receive(self.result(self.flower, self.jpeg,
                                        detections=[self.flower, self.candy]))
        self.mission.step()
        self.assertEqual(self.mission.pictures[0]["class"], "candy")
        self.assertEqual(len(self.mission.pictures[0]["detections"]), 2)
        self.assertEqual(self.mission.remaining, ())

    def test_queued_duplicate_does_not_block_new_class(self):
        self.arrive()
        self.camera.used_classes = frozenset({"flower"})
        self.clock.nanoseconds += SETTLE_NS + 1
        self.camera.receive(self.result(self.flower, self.jpeg))
        self.clock.nanoseconds += 1
        self.camera.receive(self.result(self.candy, self.jpeg))
        self.mission.step()
        self.assertEqual(self.mission.pictures[0]["class"], "candy")

    def test_repeated_exposure_is_not_reused_after_pan_command(self):
        self.arrive()
        self.clock.nanoseconds += SETTLE_NS + 1
        message = self.result()
        self.camera.receive(message)
        self.mission.step()  # Sweep, then try to reuse the old exposure.
        self.camera.receive(message)
        self.assertIsNone(self.camera.latest)
        self.assertEqual(self.camera.rejected, 1)

    def test_fresh_duplicate_frames_keep_sweeping_beyond_thirty_seconds(self):
        with patch("sticker_camera.time.monotonic", return_value=0) as monotonic:
            self.arrive()
            self.camera.used_classes = frozenset({"flower"})
            for second in range(1, 51):
                monotonic.return_value = second
                self.frame(self.flower, self.jpeg)
                self.assertEqual(self.mission.state, "SEARCH_STICKER")
            commands = [call.args[0] for call in self.camera.ptz.publish.call_args_list]
            self.assertTrue(all(PAN_MIN <= c.x <= PAN_MAX and c.y == HOME[1] for c in commands))
            self.assertEqual(self.mission.pictures, [])
            # No fresh frames for 30s still pauses a broken camera/detector.
            monotonic.return_value = 81
            self.mission.step()
            self.assertEqual(self.mission.state, "PHOTO_PAUSED")
            self.camera.retry(None, Mock())
            self.assertEqual(self.camera.used_classes, {"flower"})

    def test_invalid_detector_payload_does_not_crash_or_complete_target(self):
        self.arrive()
        for data in ("broken JSON", "[]", '{"stamp_ns": "wrong"}'):
            self.camera.receive(Mock(data=data))
        self.assertEqual(self.camera.rejected, 3)
        self.assertEqual(self.mission.pictures, [])

    def test_result_files_include_class_and_annotated_jpeg(self):
        from robot import Robot
        self.arrive()
        self.frame(self.flower, self.jpeg)
        with tempfile.TemporaryDirectory() as directory, patch("robot.DATA_DIR", Path(directory)):
            root = Path(directory)
            (root / "target-4.jpg").write_bytes(b"old run")
            Robot.sendPictures(object(), self.mission.pictures)
            result = json.loads((root / "results.json").read_text())[0]
            self.assertEqual(result["class"], "flower")
            self.assertEqual(result["confidence"], .98)
            self.assertEqual(result["image"], "target-1.jpg")
            self.assertEqual(result["detections"][0]["class"], "flower")
            image = cv2.imdecode(np.frombuffer((root / result["image"]).read_bytes(), np.uint8), cv2.IMREAD_COLOR)
            self.assertIsNotNone(image)
            self.assertFalse((root / "target-4.jpg").exists())
            self.assertFalse((root / "results.json.tmp").exists())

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
