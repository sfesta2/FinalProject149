"""Storage regressions need no ROS, model or robot connection."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from collect_mission import CaptureStore


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.directory = Path(self.temp.name)/'capture'

    def tearDown(self):
        self.temp.cleanup()

    def test_predictions_never_become_labels_and_exact_duplicates_are_skipped(self):
        store = CaptureStore(self.directory)
        try:
            metadata = {'predictions': {'class': 'tree'}, 'review_status': 'accepted',
                        'prediction_is_ground_truth': True}
            self.assertTrue(store.save(b'original-frame', 'jpg', metadata))
            self.assertFalse(store.save(b'original-frame', 'jpg', metadata))
            self.assertEqual(store.count, 1)
            self.assertEqual(store.duplicates, 1)
        finally:
            store.close()
        row = json.loads((self.directory/'manifest.jsonl').read_text())
        self.assertEqual(row['review_status'], 'unreviewed')
        self.assertFalse(row['prediction_is_ground_truth'])
        self.assertEqual((self.directory/row['image']).read_bytes(), b'original-frame')
        self.assertFalse((self.directory/'labels').exists())

    def test_frame_and_byte_limits_do_not_leave_unindexed_images(self):
        for max_frames, max_bytes in ((1, 100), (10, 5)):
            with self.subTest(max_frames=max_frames):
                folder = self.directory/str(max_frames)
                store = CaptureStore(folder, max_frames, max_bytes)
                try:
                    self.assertTrue(store.save(b'1234', 'png', {}))
                    self.assertFalse(store.save(b'5678', 'png', {}))
                    self.assertIsNotNone(store.limit)
                finally:
                    store.close()
                self.assertEqual(len(list((folder/'images').iterdir())), 1)
                self.assertEqual(len((folder/'manifest.jsonl').read_text().splitlines()), 1)

    def test_existing_session_is_never_overwritten(self):
        store = CaptureStore(self.directory)
        store.close()
        with self.assertRaises(FileExistsError):
            CaptureStore(self.directory)

    def test_low_disk_space_stops_collection_before_writing_an_image(self):
        store = CaptureStore(self.directory)
        try:
            with patch('collect_mission.shutil.disk_usage') as usage:
                usage.return_value.free = 10
                self.assertFalse(store.save(b'frame', 'png', {}))
            self.assertEqual(store.limit, 'low_disk_space')
            self.assertEqual(store.count, 0)
            self.assertEqual(list((self.directory/'images').iterdir()), [])
        finally:
            store.close()


if __name__ == '__main__':
    unittest.main()
