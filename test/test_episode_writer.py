import json
import tempfile
import unittest
from pathlib import Path

from unitree_lerobot.eval_robot.utils.episode_writer import EpisodeWriter


class EpisodeWriterTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)

    def test_resume_after_four_digits(self):
        (self.root / "episode_9999").mkdir()
        previous = self.root / "episode_10000"
        previous.mkdir()
        (previous / "data.json").write_text("previous")

        writer = EpisodeWriter(str(self.root))
        try:
            self.assertTrue(writer.create_episode())
            writer.add_item(colors={}, states={"step": 7})
        finally:
            writer.close()

        self.assertEqual((previous / "data.json").read_text(), "previous")
        saved = json.loads((self.root / "episode_10001" / "data.json").read_text(encoding="utf-8"))
        self.assertEqual(saved["data"][0]["states"], {"step": 7})

    def test_reserve_directory_at_creation(self):
        (self.root / "backup_episode_old").mkdir()
        (self.root / "episode_0002").mkdir()
        writer = EpisodeWriter(str(self.root))
        try:
            # Another recorder starts between initialization and create_episode.
            (self.root / "episode_0003").mkdir()
            self.assertTrue(writer.create_episode())
            self.assertEqual(writer.episode_id, 4)
        finally:
            writer.close()


if __name__ == "__main__":
    unittest.main()
