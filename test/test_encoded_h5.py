import tempfile
import unittest
from pathlib import Path

import cv2
import h5py
import numpy as np

from unitree_lerobot.utils.convert_lerobot_to_h5 import H5Writer


class EncodedFramesTest(unittest.TestCase):
    def test_unequal_jpeg_sizes(self):
        rng = np.random.default_rng(17)
        frames = [np.zeros((64, 64, 3), np.uint8), rng.integers(0, 256, (64, 64, 3), dtype=np.uint8)]
        encoded = [cv2.imencode(".jpg", frame)[1].tobytes() for frame in frames]
        self.assertLess(len(encoded[0]), len(encoded[1]))
        with tempfile.TemporaryDirectory() as temp:
            episode = {
                "episode_index": 0,
                "episode_length": 2,
                "state": np.zeros((2, 3)),
                "action": np.zeros((2, 3)),
                "task": "test",
                "data_cfg": {"state_dim": 3, "action_dim": 3},
                "cameras": {"front": [np.void(frame) for frame in encoded]},
            }
            H5Writer(Path(temp)).write_to_h5(episode)
            with h5py.File(Path(temp) / "episode_0.hdf5", "r") as h5:
                images = h5["observations/images/front"]
                self.assertEqual([bytes(frame) for frame in images], encoded)
