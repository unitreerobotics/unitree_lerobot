import json
import tempfile
import unittest
from pathlib import Path

from unitree_lerobot.utils.convert_unitree_json_to_h5 import JsonDataset as H5Input
from unitree_lerobot.utils.convert_unitree_json_to_lerobot import JsonDataset as LeRobotInput


class EpisodeDiscoveryTest(unittest.TestCase):
    def test_dataset_and_task_names_are_literal_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            for root_name, task_name in (("run[1]", "pick"), ("run1", "pick"),
                                         ("run", "pick[1]"), ("run", "pick1")):
                episode = Path(tmp) / root_name / task_name / "episode_0"
                episode.mkdir(parents=True)
                (episode / "data.json").write_text(json.dumps({"task": task_name}))

            for dataset in (H5Input, LeRobotInput):
                with self.subTest(dataset=dataset.__module__):
                    root = dataset(Path(tmp) / "run[1]", "Unitree_G1_Dex3")
                    self.assertEqual(root.episode_paths, [str(Path(tmp) / "run[1]/pick/episode_0")])
                    tasks = dataset(Path(tmp) / "run", "Unitree_G1_Dex3")
                    self.assertEqual([row["task"] for row in tasks.episodes_data_cached], ["pick1", "pick[1]"])

    def test_task_notes_are_not_episodes(self):
        with tempfile.TemporaryDirectory() as tmp:
            task = Path(tmp) / "pick"
            episode = task / "episode_0"
            episode.mkdir(parents=True)
            (episode / "data.json").write_text("{}")
            (task / "notes.txt").write_text("notes")
            for dataset in (H5Input, LeRobotInput):
                with self.subTest(dataset=dataset.__module__):
                    data = dataset(Path(tmp), "Unitree_G1_Dex3")
                    self.assertEqual(data.episode_paths, [str(episode)])
                    self.assertEqual(data.episode_ids, [0])
