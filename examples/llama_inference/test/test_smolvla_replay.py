# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0

"""Test deterministic replay conversion and reject damaged deployment inputs."""

import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

with patch.object(sys, "path", [str(Path(__file__).resolve().parents[1] / "tools"), *sys.path]):
    import export_smolvla_replay as replay
    import prepare_smolvla_k3 as setup


class TestReplay(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.frames = self.root / "frames.bin"
        self.runtime = self.root / "runtime.txt"
        self.output = self.root / "obs"
        self.runtime.write_text(
            "task Place the green cube into the box\n"
            "image_keys observation.images.top observation.images.wrist\n"
            "motor_order shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper\n"
            "state_dim 6\nmax_state_dim 32\nresize_hw 512 512\n"
            "state_mean 1 2 3 4 5 6\nstate_std 10 10 10 10 10 10\n"
        )

    def test_round_trip(self):
        row = np.zeros(replay.RECORD_SIZE, dtype="<f4")
        pixels = row[:-32].reshape(2, 3, 512, 512)
        pixels[0] = np.array([1, -1, -1])[:, None, None]
        pixels[1] = -pixels[0]
        row[-32:-26] = np.arange(6)
        row.tofile(self.frames)
        noise = self.root / "noise.f32"
        np.arange(1600, dtype="<f4").tofile(noise)
        replay.export(self.frames, self.runtime, self.output, noise)
        sample = self.output / "obs000000"
        obs = json.loads((sample / "observation.json").read_text())
        self.assertEqual(obs["state"]["state"], [1, 12, 23, 34, 45, 56])
        self.assertEqual((sample / "top.u8").read_bytes()[:3], bytes([255, 0, 0]))
        self.assertEqual((sample / "wrist.u8").read_bytes()[:3], bytes([0, 255, 255]))
        self.assertEqual((sample / "noise.f32").read_bytes(), noise.read_bytes())
        with self.assertRaises(FileExistsError):
            replay.export(self.frames, self.runtime, self.output)

    def test_invalid_replay(self):
        self.frames.write_bytes(b"incomplete")
        with self.assertRaisesRegex(ValueError, "length"):
            replay.export(self.frames, self.runtime, self.output)
        data = np.zeros(replay.RECORD_SIZE, dtype="<f4")
        data[-32] = np.nan
        data.tofile(self.frames)
        with self.assertRaisesRegex(ValueError, "observation"):
            replay.export(self.frames, self.runtime, self.output)
        self.assertFalse(self.output.exists())

    def test_invalid_numeric_inputs(self):
        row = np.zeros(replay.RECORD_SIZE, dtype="<f4")
        row[: replay.IMAGE_SIZE] = -1
        for index, value, error in (
            (-32, np.finfo(np.float32).max, "joint state overflow"),
            (0, 1.1, "out-of-range RGB"),
            (0, 0, "non-RGB8"),
        ):
            with self.subTest(index=index, value=value):
                record = row.copy()
                record[index] = value
                record.tofile(self.frames)
                with self.assertRaisesRegex(ValueError, error):
                    replay.export(self.frames, self.runtime, self.output)
                self.assertFalse(self.output.exists())

    def test_noise_failure_leaves_no_partial_replay(self):
        rows = np.zeros((2, replay.RECORD_SIZE), dtype="<f4")
        rows[:, : replay.IMAGE_SIZE] = 1
        rows.tofile(self.frames)
        noise = self.root / "noise.f32"
        data = np.zeros((2, replay.NOISE_SIZE), dtype="<f4")
        data[-1, -1] = np.inf
        data.tofile(noise)
        with self.assertRaisesRegex(ValueError, "invalid noise 1"):
            replay.export(self.frames, self.runtime, self.output, noise)
        self.assertFalse(self.output.exists())

    def test_incomplete_install_preserves_existing_model(self):
        bundle = self.root / "bundle"
        bundle.mkdir()
        manifest = b"test manifest"
        (bundle / "SHA256SUMS").write_bytes(manifest)
        runtime = self.output / "runtime"
        runtime.mkdir(parents=True)
        (runtime / "SHA256SUMS").write_bytes(manifest)
        model = self.output / "models/smolvla-k3/model.gguf"
        model.parent.mkdir(parents=True)
        model.write_bytes(b"existing")
        digest = hashlib.sha256(manifest).hexdigest()
        with patch.object(setup, "MANIFEST_SHA256", digest), patch.object(setup.subprocess, "run"):
            self.assertRaisesRegex(FileExistsError, "incomplete", setup.prepare, bundle, self.output)
        self.assertEqual(model.read_bytes(), b"existing")

    def test_invalid_bundle(self):
        (self.root / "SHA256SUMS").write_bytes(b"wrong package")
        with self.assertRaisesRegex(ValueError, "SHA256SUMS"):
            setup.prepare(self.root, self.output)
        self.assertFalse(self.output.exists())


if __name__ == "__main__":
    unittest.main()
