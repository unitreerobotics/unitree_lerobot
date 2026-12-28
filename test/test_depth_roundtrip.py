import json
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from unitree_lerobot.eval_robot.utils.episode_writer import EpisodeWriter


class DepthRecordingTest(unittest.TestCase):
    def test_depth_samples_survive_the_episode_writer(self):
        with tempfile.TemporaryDirectory() as folder:
            writer = EpisodeWriter(folder)
            depth = np.array([[0, 1, 255], [256, 1000, 65535]], dtype=np.uint16)
            try:
                self.assertTrue(writer.create_episode())
                writer.add_item(colors={}, depths={"head": depth})
            finally:
                writer.close()

            path = Path(writer.json_path)
            row = json.loads(path.read_text(encoding="utf-8"))["data"][0]
            saved = cv2.imread(str(path.parent / row["depths"]["head"]), cv2.IMREAD_UNCHANGED)
            self.assertEqual(saved.dtype, depth.dtype)
            np.testing.assert_array_equal(saved, depth)
