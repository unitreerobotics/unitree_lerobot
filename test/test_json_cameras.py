import json
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from unitree_lerobot.utils.convert_unitree_json_to_lerobot import populate_dataset


def write_episode(root, missing=None):
    episode = root / "task" / "episode_0"
    episode.mkdir(parents=True)
    frames = []
    for i in range(3):
        path = f"{i}.png"
        assert cv2.imwrite(str(episode / path), np.full((2, 3, 3), i, dtype=np.uint8))
        colors = {"color_0": path, "depth_0": "ignored.png"}
        colors["color_2"] = path
        if i != missing:
            colors["color_1"] = path
        joints = {"left_arm": {"qpos": [i] * 7}, "right_arm": {"qpos": [i] * 7}}
        frames.append({"colors": colors, "states": joints, "actions": joints})
    (episode / "data.json").write_text(json.dumps({"data": frames}), encoding="utf-8")


@pytest.mark.parametrize("missing", [0, 1, 2])
def test_missing_camera_path_fails_before_writing_frames(tmp_path, missing):
    write_episode(tmp_path, missing)
    dataset = Mock()
    with pytest.raises(ValueError, match=rf"color_1.*frame {missing}.*episode_0"):
        populate_dataset(dataset, tmp_path, "Unitree_Z1_Dual")
    dataset.add_frame.assert_not_called()
    dataset.save_episode.assert_not_called()


def test_camera_frames_stay_aligned(tmp_path):
    write_episode(tmp_path)
    dataset = Mock()
    populate_dataset(dataset, tmp_path, "Unitree_Z1_Dual")
    assert dataset.add_frame.call_count == 3
    for i, call in enumerate(dataset.add_frame.call_args_list):
        frame = call.args[0]
        assert frame["observation.state"][0] == i
        assert frame["observation.images.cam_left_wrist"][0, 0, 0] == i
    dataset.save_episode.assert_called_once_with()
