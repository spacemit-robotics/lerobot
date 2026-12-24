# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Check the bundled K3 interface using a small stand-in model."""

import io
import shutil
import sys
import tarfile
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

with patch.object(sys, "path", [str(Path(__file__).resolve().parents[1] / "tools"), *sys.path]):
    import prepare_smolvla_k3 as setup


def archive(path: Path, *files: str) -> Path:
    with tarfile.open(path, "w:gz") as tar:
        for name in files:
            info = tarfile.TarInfo(name)
            data = name.encode()
            info.size = len(data)
            tar.addfile(info, io.BytesIO(data))
    return path


class TestInstall(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.model = archive(
            self.root / "model.tar.gz", "smolvla_so101/model.gguf", "smolvla_so101/mmproj.gguf"
        )
        self.sdk = self.root / setup.SDK_ARCHIVE.name
        shutil.copyfile(setup.SDK_ARCHIVE, self.sdk)
        constants = patch.multiple(
            setup,
            SDK_ARCHIVE=self.sdk,
            MODEL_SHA256=setup.sha256(self.model),
        )
        constants.start()
        self.addCleanup(constants.stop)

    def test_deb_install_and_repeat(self):
        setup.prepare_model(self.model, self.root)
        setup.prepare_model(self.model, self.root)
        model = self.root / "models/smolvla-k3"
        runtime = self.root / "runtime"
        self.assertEqual((model / "model.gguf").read_text(), "smolvla_so101/model.gguf")
        self.assertTrue((model / "mmproj.gguf").is_file())
        self.assertEqual((model / "sample/reference.f32").stat().st_size, 50 * 6 * 4)
        self.assertTrue((runtime / "include/vla_service.h").is_file())
        self.assertEqual(list((runtime / "lib").iterdir()), [runtime / "lib/libvla.so"])
        self.assertFalse((runtime / "engine").exists())

    def test_unverified_archives_are_never_extracted(self):
        for path in (self.model, self.sdk):
            with self.subTest(path=path):
                original = path.read_bytes()
                path.write_bytes(original + b"unexpected")
                with self.assertRaisesRegex(ValueError, "SHA256 mismatch"):
                    setup.prepare_model(self.model, self.root)
                path.write_bytes(original)
                self.assertFalse((self.root / "models").exists())
                self.assertFalse((self.root / "runtime").exists())

    def test_missing_bundled_interface(self):
        self.sdk.unlink()
        with self.assertRaisesRegex(FileNotFoundError, "missing SO-101 interface archive"):
            setup.prepare_model(self.model, self.root)
        self.assertFalse((self.root / "runtime").exists())

    def prepare_legacy(self, *, model_content="smolvla_so101/model.gguf"):
        def populate(sdk, pair):
            (sdk / "engine").mkdir()
            (sdk / "engine/old.so").write_bytes(b"old engine")
            (sdk / "lib").mkdir()
            (sdk / "lib/libspert.so.1").write_bytes(b"old runtime")
            (pair / "model.gguf").write_text(model_content)
            (pair / "mmproj.gguf").write_text("smolvla_so101/mmproj.gguf")
            with tarfile.open(self.sdk) as tar:
                (pair / "sample").mkdir()
                for item in tar:
                    if item.name.startswith("sample/"):
                        (pair / item.name).write_bytes(tar.extractfile(item).read())

        setup.install(self.root, b"legacy release", populate)
        pin = patch.object(setup, "MANIFEST_SHA256", setup.sha256(self.root / "runtime/SHA256SUMS"))
        pin.start()
        self.addCleanup(pin.stop)

    def test_migration_reuses_model_and_backs_up_engine_once(self):
        self.prepare_legacy()
        model = self.root / "models/smolvla-k3/model.gguf"
        inode = model.stat().st_ino
        setup.prepare_model(self.model, self.root)
        setup.prepare_model(self.model, self.root)
        self.assertEqual(model.stat().st_ino, inode)
        (backup,) = (self.root / "output").glob("legacy-*/runtime")
        self.assertEqual((backup / "engine/old.so").read_bytes(), b"old engine")
        self.assertTrue((backup / "lib/libspert.so.1").is_file())
        self.assertFalse((self.root / "runtime/engine").exists())
        self.assertFalse((self.root / "runtime/lib/libspert.so.1").exists())
        self.assertTrue((self.root / "runtime/lib/libvla.so").is_file())

    def test_different_model_cannot_trigger_migration(self):
        self.prepare_legacy(model_content="different checkpoint")
        with self.assertRaisesRegex(FileExistsError, "differs"):
            setup.prepare_model(self.model, self.root)
        self.assertTrue((self.root / "runtime/engine").is_dir())
        self.assertFalse((self.root / "output").exists())

    def test_migration_restores_runtime_if_rename_fails(self):
        self.prepare_legacy()
        runtime = self.root / "runtime"
        with self.assertRaises(FileNotFoundError):
            setup.replace_legacy_runtime(runtime, self.root / "missing")
        self.assertEqual((runtime / "engine/old.so").read_bytes(), b"old engine")

    def test_incomplete_legacy_engine_is_preserved(self):
        engine = self.root / "runtime/engine"
        engine.mkdir(parents=True)
        with self.assertRaisesRegex(FileExistsError, "different installation"):
            setup.prepare_model(self.model, self.root)
        self.assertTrue(engine.is_dir())
        self.assertFalse((self.root / "models").exists())


if __name__ == "__main__":
    unittest.main()
