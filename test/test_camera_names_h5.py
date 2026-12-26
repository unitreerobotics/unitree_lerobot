import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import h5py
import numpy as np
import torch

from unitree_lerobot.utils.convert_lerobot_to_h5 import H5Writer, LeRobotDataProcessor


class CameraNamesTest(unittest.TestCase):
    @patch("unitree_lerobot.utils.convert_lerobot_to_h5.LeRobotDataset")
    def test_dotted_camera_names_do_not_overwrite_each_other(self, dataset_cls):
        dataset = dataset_cls.return_value
        dataset.meta.episodes = {"dataset_from_index": [0], "dataset_to_index": [1]}
        dataset.__getitem__.return_value = {
            "observation.images.wrist.left": torch.zeros(3, 4, 6),
            "observation.images.wrist.right": torch.ones(3, 4, 6),
            "observation.images.front": torch.zeros(3, 4, 6),
            "observation.state": torch.zeros(2),
            "action": torch.zeros(2),
            "task": "test",
        }

        episode = LeRobotDataProcessor("local").process_episode(0)
        with tempfile.TemporaryDirectory() as tmp:
            H5Writer(Path(tmp)).write_to_h5(episode)
            with h5py.File(Path(tmp) / "episode_0.hdf5", "r") as h5:
                images = h5["observations/images"]
                self.assertEqual(set(images), {"wrist.left", "wrist.right", "front"})
                np.testing.assert_array_equal(images["wrist.left"][0], 0)
                np.testing.assert_array_equal(images["wrist.right"][0], 255)
