import tempfile
import unittest
from pathlib import Path

from unitree_lerobot.eval_robot.utils.episode_writer import EpisodeWriter


class EpisodeIdTests(unittest.TestCase):
    def test_resume_after_four_digit_boundary(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for name in ("episode_9999", "episode_10000"):
                (root / name).mkdir()
            saved = root / "episode_10000" / "data.json"
            saved.write_text("previous recording")
            writer = EpisodeWriter(folder)
            try:
                self.assertTrue(writer.create_episode())
                self.assertEqual(writer.episode_id, 10001)
            finally:
                writer.close()
            self.assertEqual(saved.read_text(), "previous recording")

    def test_writers_started_together_reserve_distinct_directories(self):
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder) / "episode_notes.txt").touch()
            first = EpisodeWriter(folder)
            second = EpisodeWriter(folder)
            try:
                self.assertTrue(first.create_episode())
                self.assertTrue(second.create_episode())
                self.assertNotEqual(first.episode_dir, second.episode_dir)
            finally:
                first.close()
                second.close()
