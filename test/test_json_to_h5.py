import json

import cv2
import h5py
import numpy as np
import pytest

from unitree_lerobot.utils.convert_unitree_json_to_h5 import JsonDataset, json_to_h5


def test_export_nested_arm_data(tmp_path):
    episode = tmp_path / "raw" / "task" / "episode_0"
    episode.mkdir(parents=True)
    assert cv2.imwrite(str(episode / "frame.png"), np.zeros((2, 3, 3), dtype=np.uint8))
    frames = []
    for i in range(2):
        frames.append(
            {
                "colors": {"head": "frame.png"},
                "states": {"arm": {"qpos": [i] * 5}, "gripper": {"qpos": [2]}},
                "actions": {"arm": {"qpos": [i + 3] * 5}, "gripper": {"qpos": [5]}},
            }
        )
    (episode / "data.json").write_text(json.dumps({"data": frames}), encoding="utf-8")
    json_to_h5(tmp_path / "raw", tmp_path / "out", "Unitree_Arm_L1")

    with h5py.File(tmp_path / "out" / "episode_0.hdf5") as data:
        np.testing.assert_array_equal(data["observations/qpos"][:], [[0] * 5 + [2], [1] * 5 + [2]])
        np.testing.assert_array_equal(data["action"][:], [[3] * 5 + [5], [4] * 5 + [5]])
        np.testing.assert_array_equal(data["observations/qvel"][:], np.zeros((2, 6)))


def test_configured_scalar_and_velocity_fields(tmp_path):
    dataset = JsonDataset(tmp_path, "Unitree_G1_Lift_Dex1_NoUseWaist")
    frame = {"states": {"torso": {"height": 0.25}}, "actions": {"torso": {"qvel": [0.5]}}}
    episode = {"data": [frame]}

    state = dataset._extract_data(episode, "states", dataset.json_state_data_name)
    action = dataset._extract_data(episode, "actions", dataset.json_action_data_name)
    np.testing.assert_array_equal(state, [[0.25]])
    np.testing.assert_array_equal(action, [[0.5]])
    assert state.dtype == action.dtype == np.float32


def test_bare_part_names_and_missing_data(tmp_path):
    dataset = JsonDataset(tmp_path, "Unitree_Z1_Single")
    episode = {"data": [{"states": {"left_arm": {"qpos": [1, 2]}, "right_arm": None}}]}
    state = dataset._extract_data(episode, "states", ["left_arm", "right_arm"])
    np.testing.assert_array_equal(state, [[1, 2]])
    with pytest.raises(ValueError, match="states.*frame 0"):
        dataset._extract_data(episode, "states", ["right_arm"])


@pytest.mark.parametrize("qpos", [None, []])
def test_no_joint_values(tmp_path, qpos):
    dataset = JsonDataset(tmp_path, "Unitree_Arm_L1")
    episode = {"data": [{"actions": {"arm": {"qpos": qpos}}}]}
    with pytest.raises(ValueError, match="actions.*frame 0"):
        dataset._extract_data(episode, "actions", ["arm.qpos"])
