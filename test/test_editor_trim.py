import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from data_editor import data_editor_CN, data_editor_EN


def make_episode(root, editor):
    episode = root / "episode_0001"
    for folder in ("colors", "depths", "audios"):
        (episode / folder).mkdir(parents=True)
    rows = []
    for index in range(3):
        row = {
            "idx": index,
            "colors": {"color_0": f"colors/{index:06d}_color_0.jpg"},
            "depths": {"depth_0": f"depths/{index:06d}_depth_0.png"},
            "audios": {"mic": f"audios/audio_{index:06d}_mic.npy"},
        }
        for field in ("colors", "depths", "audios"):
            for path in row[field].values():
                (episode / path).write_bytes(bytes([index]))
        rows.append(row)
    (episode / "data.json").write_text(json.dumps({"data": rows}), encoding="utf-8")
    player = SimpleNamespace(root_dir=root, current_episode_name=episode.name,
                             FILE_PATTERN=editor.DatasetPlayer.FILE_PATTERN)
    return episode, player


class EditorTrimTest(unittest.TestCase):
    def test_trim_keeps_sensor_references_on_the_same_frame(self):
        for editor in (data_editor_CN, data_editor_EN):
            with self.subTest(editor=editor.__name__), tempfile.TemporaryDirectory() as root:
                episode, player = make_episode(Path(root), editor)
                for expected in (1, 2):
                    editor.DatasetPlayer.delete_and_renumber_frames(player, [0])
                    rows = json.loads((episode / "data.json").read_text(encoding="utf-8"))["data"]
                    self.assertEqual(rows[0]["idx"], 0)
                    for field in ("colors", "depths", "audios"):
                        for path in rows[0][field].values():
                            self.assertEqual((episode / path).read_bytes(), bytes([expected]))

    def test_invalid_metadata_does_not_change_images(self):
        for editor in (data_editor_CN, data_editor_EN):
            with self.subTest(editor=editor.__name__), tempfile.TemporaryDirectory() as root:
                episode, player = make_episode(Path(root), editor)
                (episode / "data.json").write_text("{", encoding="utf-8")
                with self.assertRaises(json.JSONDecodeError):
                    editor.DatasetPlayer.delete_and_renumber_frames(player, [0])
                for i in range(3):
                    path = episode / "colors" / f"{i:06d}_color_0.jpg"
                    self.assertEqual(path.read_bytes(), bytes([i]))
