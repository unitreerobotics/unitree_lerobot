import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from unitree_lerobot.utils.convert_unitree_json_to_lerobot import JsonDataset


class TestEpisodeSampling(unittest.TestCase):
    def test_random_item_uses_one_index_for_images_and_cached_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            for index in range(2):
                path = Path(tmp) / "task" / f"episode_{index:04d}"
                path.mkdir(parents=True)
                frame = {
                    "states": {"left_arm": {"qpos": [index] * 7}, "right_arm": {"qpos": [0] * 7}},
                    "actions": {"left_arm": {"qpos": [index + 1] * 7}, "right_arm": {"qpos": [0] * 7}},
                    "colors": {"color_0": "frame.png"},
                }
                episode = {"data": [frame], "text": {"goal": f"task {index}"}}
                (path / "data.json").write_text(json.dumps(episode), encoding="utf-8")
                self.assertTrue(cv2.imwrite(str(path / "frame.png"), np.full((2, 3, 3), index, dtype=np.uint8)))

            dataset = JsonDataset(Path(tmp), "Unitree_Z1_Dual")
            with patch("numpy.random.choice", side_effect=lambda items: items[1]) as choose:
                sample = dataset.get_item()
                first = dataset.get_item(0)
                choose.assert_called_once()

            self.assertEqual(first["task"], "task 0")
            self.assertEqual(sample["episode_index"], 1)
            self.assertEqual(sample["task"], "task 1")
            self.assertEqual(sample["state"][0, 0], 1)
            self.assertEqual(sample["action"][0, 0], 2)
            self.assertTrue((sample["cameras"]["cam_high"][0] == 1).all())
