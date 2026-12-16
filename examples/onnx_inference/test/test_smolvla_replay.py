# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Test the LeRobot v3 replay exporter using small, synthetic Parquet records."""

import json
import sys
import tempfile
import unittest
from importlib.util import find_spec
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

HAS_REPLAY_DEPS = all(find_spec(name) is not None for name in ("av", "cv2", "numpy", "pyarrow"))

if HAS_REPLAY_DEPS:
    import numpy as np
    import pyarrow as pa
    import pyarrow.parquet as pq

    tools_dir = Path(__file__).resolve().parents[1] / "tools"
    with patch.object(sys, "path", [str(tools_dir), *sys.path]):
        import export_smolvla_replay as replay


@unittest.skipUnless(HAS_REPLAY_DEPS, "host replay tests require PyAV, OpenCV, NumPy and PyArrow")
class TestReplay(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.runtime = self.root / "runtime.txt"
        self.output = self.root / "out.bin"
        self.keys = ("observation.images.wrist", "observation.images.top")
        self.runtime.write_text(
            f"task Pick\nimage_keys {' '.join(self.keys)}\nresize_hw 2 2\nempty_cameras 0\n"
            "state_dim 2\nmax_state_dim 4\nmotor_order arm hand\nstate_mean 1 2\nstate_std 3 4\n"
        )
        (self.root / "meta/episodes").mkdir(parents=True)
        (self.root / "data").mkdir()
        info = {"fps": 10, "codebase_version": "v3.0", "features": {k: {"dtype": "video"} for k in self.keys}}
        info["features"]["observation.state"] = {"names": ["arm.pos", "hand.pos"]}
        (self.root / "meta/info.json").write_text(json.dumps(info))
        ep = {"tasks": ["Pick"], "length": 1}
        video = {"chunk_index": 0, "file_index": 0, "from_timestamp": 0.0, "to_timestamp": 0.1}
        for key in self.keys:
            for field, value in video.items():
                ep[f"videos/{key}/{field}"] = value
        episodes = [
            {**ep, "episode_index": i, "dataset_from_index": i, "dataset_to_index": i + 1} for i in (1, 0)
        ]
        pq.write_table(pa.Table.from_pylist(episodes), self.root / "meta/episodes/meta.parquet")
        self.rows = [
            {
                "index": i,
                "episode_index": i,
                "frame_index": 0,
                "timestamp": 0.0,
                "observation.state": [4.0, 6.0 + 4 * i],
            }
            for i in (1, 0)
        ]
        pq.write_table(pa.Table.from_pylist(self.rows), self.root / "data/states.parquet")

    def test_layout_camera_order_state_and_padding(self):
        def image(root, key, ep, offset, fps):
            return np.full((1, 2, 3), 255 if key == self.keys[0] else 0, dtype=np.uint8)

        with patch.object(replay, "read_rgb", image):
            self.assertEqual(replay.export(self.root, self.runtime, self.output), 2)
            records = np.fromfile(self.output, dtype="<f4").reshape(2, 28)
            np.testing.assert_array_equal(records[0, :12], [-1, -1, 1, 1] * 3)
            np.testing.assert_array_equal(records[:, 12:24], -1)
            np.testing.assert_array_equal(records[:, 24:], [[1, 1, 0, 0], [1, 2, 0, 0]])
            with self.assertRaises(FileExistsError):
                replay.export(self.root, self.runtime, self.output)
            part = self.root / "part.bin"
            replay.export(self.root, self.runtime, part, start_episode=1, count=1)
            self.assertEqual(part.read_bytes(), records[1].tobytes())

    def test_misaligned_state_leaves_no_partial_output(self):
        self.rows[0]["timestamp"] = 0.1
        pq.write_table(pa.Table.from_pylist(self.rows), self.root / "data/states.parquet")
        mock_camera = patch.object(replay, "read_rgb", return_value=np.zeros((2, 2, 3), dtype=np.uint8))
        with mock_camera, self.assertRaisesRegex(ValueError, "misaligned state"):
            replay.export(self.root, self.runtime, self.output)
        self.assertFalse(self.output.exists())

    def test_misaligned_video(self):
        with patch.object(replay.av, "open") as source:
            reader = source.return_value.__enter__.return_value
            reader.streams.video = [SimpleNamespace(time_base=0.01)]
            reader.decode.return_value = [SimpleNamespace(time=0.1)]
            with self.assertRaisesRegex(ValueError, "no aligned video"):
                replay.export(self.root, self.runtime, self.output)
        self.assertFalse(self.output.exists())

    def test_invalid_inputs(self):
        for start, count in [(-1, 1), (0, 0), (1, 2)]:
            with self.assertRaisesRegex(ValueError, "episode range"):
                replay.export(self.root, self.runtime, self.output, start, count)
        self.runtime.write_text(self.runtime.read_text().replace("state_std 3", "state_std 0"))
        with self.assertRaisesRegex(ValueError, "state normalization"):
            replay.export(self.root, self.runtime, self.output)


if __name__ == "__main__":
    unittest.main()
