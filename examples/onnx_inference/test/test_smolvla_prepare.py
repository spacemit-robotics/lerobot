# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Exercise the green cube bundle setup without network access or robot hardware."""

import hashlib
import io
import json
import sys
import tarfile
import tempfile
import unittest
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import prepare_smolvla_k3 as setup  # noqa: E402


class TestPrepareSmolVLA(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        cache = patch.dict("os.environ", {"SMOLVLA_MODEL_CACHE": str(self.root / "cache")})
        cache.start()
        self.addCleanup(cache.stop)
        self.bundle = self.root / "model"
        self.runtime = self.bundle / "runtime.txt"
        self.calibration = self.root / "follower.json"
        fields = setup.runtime_fields(setup.TEMPLATE.read_text().splitlines())
        self.motors = {
            name: {"id": index, "drive_mode": 0, "range_min": 100, "range_max": 3900}
            for index, name in enumerate(fields["motor_order"], 1)
        }
        self.calibration.write_text(json.dumps(self.motors))
        self.make_bundle()

    def make_bundle(self):
        self.bundle.mkdir()
        for name in setup.GRAPHS:
            (self.bundle / name).write_bytes(b"test")
        lines = []
        for line in setup.TEMPLATE.read_text().splitlines():
            if line.startswith("tokenizer_max_length "):
                line = "tokenizer_max_length 8"
            elif line.startswith(("lang_tokens ", "lang_masks ")):
                line = " ".join(line.split()[:9])
            lines.append(line)
        self.runtime.write_text("\n".join(lines + ["# custom entry", ""]))

    def test_offline_calibration_is_idempotent(self):
        self.runtime.write_text(self.runtime.read_text().replace("n_action_steps 50", "n_action_steps 25"))
        with ExitStack() as stack:
            stack.enter_context(patch.dict(sys.modules, {"onnx": None, "optimize_smolvla_k3": None}))
            stack.enter_context(
                patch.object(setup, "build_opener", side_effect=AssertionError("unexpected download"))
            )
            setup.prepare(self.bundle, calibration=self.calibration)
            text = self.runtime.read_text()
            self.assertEqual(text.count("\ncalib "), 6)
            self.assertIn("# custom entry", text)
            self.assertIn("n_action_steps 25", text)
            self.assertNotIn("no calibration provided", text)
            setup.prepare(self.bundle)
            setup.prepare(self.bundle, calibration=self.calibration)
            self.motors["gripper"]["range_max"] -= 1
            self.calibration.write_text(json.dumps(self.motors))
            with self.assertRaisesRegex(ValueError, "already contains calibration"):
                setup.prepare(self.bundle, calibration=self.calibration)
            self.assertEqual(self.runtime.read_text(), text)

    def test_invalid_calibration_preserves_runtime(self):
        before = self.runtime.read_bytes()
        for invalid in [
            {"id": 5},
            {"drive_mode": True},
            {"range_max": 100},
            {"range_min": -1},
            {"range_max": 4096},
        ]:
            with self.subTest(invalid=invalid):
                data = {**self.motors, "gripper": {**self.motors["gripper"], **invalid}}
                self.calibration.write_text(json.dumps(data))
                with self.assertRaises(ValueError):
                    setup.prepare(self.bundle, calibration=self.calibration)
                self.assertEqual(before, self.runtime.read_bytes())

    def test_incompatible_model(self):
        self.runtime.write_bytes(setup.TEMPLATE.read_bytes())
        with self.assertRaisesRegex(ValueError, "tokenizer_max_length"):
            setup.prepare(self.bundle, calibration=self.calibration)
        (self.bundle / setup.GRAPHS[0]).unlink()
        with self.assertRaisesRegex(ValueError, "incomplete"):
            setup.prepare(self.bundle)

    def test_existing_calibration_checked_even_without_new_json(self):
        header = self.runtime.read_text()
        lines = setup.calibration_lines(self.calibration)
        valid = "\n".join(lines)
        for malformed in (
            "\n".join(lines[:-1]),
            valid + "\n" + lines[0],
            valid.replace("id 6", "id 1"),
            valid.replace("drive_mode 0", "drive_mode 2"),
            valid.replace("range_min 100", "range_min 4000"),
            valid.replace("range_max 3900", "range_max 4096"),
            valid.replace("range_min 100", "range_min 1_00"),
            valid.replace("range_max 3900", "range_min 3900"),
            valid.replace("RANGE_0_100", "DEGREES"),
        ):
            with self.subTest(calibration=malformed):
                self.runtime.write_text(header + malformed)
                with self.assertRaises(ValueError):
                    setup.prepare(self.bundle, published=True)
                self.assertEqual(self.runtime.read_text(), header + malformed)

    def test_archive_checksum_and_graph_selection(self):
        archive = self.root / "sample.tar.gz"
        with tarfile.open(archive, "w:gz") as tar:
            for name in (*setup.GRAPHS, "export_config.json", "../other.onnx"):
                member = tarfile.TarInfo(f"{setup.MODEL}/{name}")
                member.size = 4
                tar.addfile(member, io.BytesIO(b"test"))

        def fake_optimize(source, template, output):
            self.assertEqual({p.name for p in source.iterdir()}, set(setup.GRAPHS))
            self.assertEqual(template, setup.TEMPLATE)
            self.assertEqual(output, self.root / "new")

        with patch.dict(sys.modules, {"optimize_smolvla_k3": SimpleNamespace(optimize=fake_optimize)}):
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                setup.prepare_graphs(self.root / "new", archive)
            with patch.object(setup, "SHA256", hashlib.sha256(archive.read_bytes()).hexdigest()):
                setup.prepare_graphs(self.root / "new", archive)
                with patch.object(setup, "build_opener") as factory:
                    download = factory.return_value.open
                    download.return_value = io.BytesIO(archive.read_bytes())
                    setup.prepare_graphs(self.root / "new", None)
                    setup.prepare_graphs(self.root / "new", None)
                    download.assert_called_once()
                    self.assertTrue(download.call_args.args[0].endswith("_100k_fp32.tar.gz"))

    def test_download_rejects_unknown_model_and_insecure_redirect(self):
        with self.assertRaisesRegex(ValueError, "unknown SmolVLA model"):
            setup.fetch_archive(self.root, "../another-model", setup.SHA256)
        with self.assertRaisesRegex(ValueError, "HTTPS"):
            setup._ArchiveRedirect().redirect_request(None, None, 302, "", {}, "http://example.org/model")

    def test_published_bundle_needs_no_conversion(self):
        archive = self.root / "optimized.tar.gz"
        with tarfile.open(archive, "w:gz") as tar:
            for item in self.bundle.iterdir():
                tar.add(item, arcname=f"smolvla-k3/{item.name}")
        destination = self.root / "published"
        with ExitStack() as stack:
            stack.enter_context(patch.dict(sys.modules, {"onnx": None, "optimize_smolvla_k3": None}))
            stack.enter_context(
                patch.object(setup, "OPTIMIZED_SHA256", hashlib.sha256(archive.read_bytes()).hexdigest())
            )
            factory = stack.enter_context(patch.object(setup, "build_opener"))
            download = factory.return_value.open
            download.return_value = io.BytesIO(archive.read_bytes())
            setup.prepare(destination, published=True)
            self.assertTrue(download.call_args.args[0].endswith("_100k_fp16_k3_optimized.tar.gz"))
            self.assertEqual((destination / "runtime.txt").read_bytes(), self.runtime.read_bytes())
            setup.prepare(destination, calibration=self.calibration, published=True)
            self.assertEqual((destination / "runtime.txt").read_text().count("\ncalib "), 6)
            download.assert_called_once()

    def test_incomplete_published_bundle_is_not_installed(self):
        archive = self.root / "broken.tar.gz"
        with tarfile.open(archive, "w:gz") as tar:
            tar.add(self.runtime, arcname="smolvla-k3/runtime.txt")
        destination = self.root / "partial"
        archive_hash = patch.object(
            setup, "OPTIMIZED_SHA256", hashlib.sha256(archive.read_bytes()).hexdigest()
        )
        with archive_hash, self.assertRaisesRegex(ValueError, "incomplete"):
            setup.prepare(destination, archive=archive, published=True)
        self.assertFalse(destination.exists())


if __name__ == "__main__":
    unittest.main()
