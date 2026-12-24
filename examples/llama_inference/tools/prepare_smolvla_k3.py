# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Prepare the SO-101 model, C++ interface and sample for K3 inference."""

import argparse
import hashlib
import shutil
import subprocess
import tempfile
from collections.abc import Callable
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Pin the paired SO-101 policy and its reference observation independently of the engine.
MODEL_SHA256 = "27e049a79496eee4fa506e42e1200b34d89e6718c32d139c8e14e8bef72543e1"
SDK_ARCHIVE = ROOT / "assets" / "smolvla-so101-sdk-20261224.tar.gz"
SDK_SHA256 = "f5d61b9659c93bf564b5eda212eeab0434d690b6ce8c045d03a636f6d7d7030b"
MANIFEST_SHA256 = "c63a5e056d22fddd109a713036929bd1a24a49d7b2c4f799c2bb6cd033feca3d"


def system_tool(name: str) -> str:
    """Resolve the host utilities independently of the caller's working directory."""
    path = shutil.which(name, path="/usr/bin:/bin")
    if path is None:
        raise FileNotFoundError(f"missing system utility: {name}")
    return path


def sha256(file: Path) -> str:
    digest = hashlib.sha256()
    with file.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def replace_legacy_runtime(runtime: Path, sdk: Path) -> None:
    """Keep the private engine intact and restore it if the switch fails."""
    output = runtime.parent / "output"
    output.mkdir(exist_ok=True)
    backup = Path(tempfile.mkdtemp(prefix="legacy-", dir=output)) / "runtime"
    runtime.rename(backup)
    try:
        sdk.rename(runtime)
    except OSError:
        backup.rename(runtime)
        raise
    print(f"Backed up legacy runtime to {backup}")


def install(
    root: Path, manifest: bytes, populate: Callable[[Path, Path], None], *, migrate_legacy: bool = False
) -> None:
    """Stage a fresh install or switch a verified legacy bundle to system libraries."""
    runtime = root / "runtime"
    model = root / "models" / "smolvla-k3"
    marker = runtime / "SHA256SUMS"
    migrate = False
    if runtime.exists() or model.exists():
        checksums = runtime / "installed.sha256"
        previous = marker.read_bytes() if marker.is_file() else None
        migrate = (
            migrate_legacy
            and previous is not None
            and hashlib.sha256(previous).hexdigest() == MANIFEST_SHA256
            and (runtime / "engine").is_dir()
            and not runtime.is_symlink()
            and not model.is_symlink()
        )
        if not (migrate or previous == manifest) or not checksums.is_file() or not model.is_dir():
            raise FileExistsError(
                "incomplete or different installation, refusing to overwrite. "
                "Back up and move aside runtime/ and models/smolvla-k3/ before retrying."
            )
        subprocess.run(
            [system_tool("sha256sum"), "--check", "--quiet", "runtime/installed.sha256"], cwd=root, check=True
        )
        if not migrate:
            print("Verified existing installation")
            return

    with tempfile.TemporaryDirectory(dir=root) as tmp:
        stage = Path(tmp)
        sdk = stage / "runtime"
        pair = stage / "models" / "smolvla-k3"
        sdk.mkdir()
        pair.mkdir(parents=True)
        populate(sdk, pair)
        (sdk / marker.name).write_bytes(manifest)
        checks = []
        for file in sorted(stage.rglob("*")):
            if file.is_file() and not file.is_symlink():
                digest = sha256(file)
                relative = file.relative_to(stage)
                if migrate and file.is_relative_to(pair) and sha256(root / relative) != digest:
                    raise FileExistsError(f"existing file differs from the downloaded release: {relative}")
                checks.append(f"{digest}  {relative}\n")
        (sdk / "installed.sha256").write_text("".join(checks), encoding="utf-8")
        if migrate:
            replace_legacy_runtime(runtime, sdk)
            print(f"Reused verified model and sample in {model}")
            return
        model.parent.mkdir(exist_ok=True)
        pair.rename(model)
        try:
            sdk.rename(runtime)
        except OSError:
            # Undo only the model directory installed by this call.
            model.rename(pair)
            raise
    print(f"Prepared {model} and {runtime}")


def prepare_model(model: Path, root: Path) -> None:
    """Use system llama and SPERT libraries installed by apt."""
    if not SDK_ARCHIVE.is_file():
        raise FileNotFoundError(f"missing SO-101 interface archive in the example source: {SDK_ARCHIVE}")
    for file, expected in ((SDK_ARCHIVE, SDK_SHA256), (model, MODEL_SHA256)):
        if sha256(file) != expected:
            raise ValueError(f"SHA256 mismatch: {file}")
    manifest = f"{MODEL_SHA256}  SmolVLA-SO101-GGUF.tar.gz\n{SDK_SHA256}  {SDK_ARCHIVE.name}\n"

    def unpack(sdk: Path, pair: Path) -> None:
        tar = system_tool("tar")
        subprocess.run(
            [
                tar,
                "-xzf",
                model,
                "-C",
                pair,
                "--strip-components=1",
                "smolvla_so101/model.gguf",
                "smolvla_so101/mmproj.gguf",
            ],
            check=True,
        )
        subprocess.run([tar, "-xzf", SDK_ARCHIVE, "-C", sdk], check=True)
        (sdk / "sample").rename(pair / "sample")

    install(root, manifest.encode(), unpack, migrate_legacy=True)


def prepare(bundle: Path, root: Path) -> None:
    """Validate the pinned release before unpacking its runtime into the example directory."""
    bundle = bundle.resolve(strict=True)
    manifest = (bundle / "SHA256SUMS").read_bytes()
    if hashlib.sha256(manifest).hexdigest() != MANIFEST_SHA256:
        raise ValueError("expected the SmolVLA-K3-SO101 100000-step release (different SHA256SUMS)")
    sha256sum = system_tool("sha256sum")
    subprocess.run([sha256sum, "--check", "--quiet", "SHA256SUMS"], cwd=bundle, check=True)

    def copy_bundle(sdk: Path, pair: Path) -> None:
        for line in manifest.decode().splitlines():
            _, rel = line.split(maxsplit=1)
            if rel.startswith(("lib/", "include/")):
                dest = sdk / rel
            elif rel.startswith("model/"):
                dest = pair / Path(rel).name
            elif rel.startswith("sample/"):
                dest = pair / rel
            else:
                continue
            dest.parent.mkdir(exist_ok=True)
            shutil.copy2(bundle / rel, dest)
        deb = bundle / "deb/llama.cpp-tools-spacemit_0.0.1_riscv64.deb"
        subprocess.run([system_tool("dpkg-deb"), "-x", deb, sdk / "engine"], check=True)

    install(root, manifest, copy_bundle)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sources = parser.add_mutually_exclusive_group(required=True)
    sources.add_argument("--model-archive", type=Path, help="SmolVLA-SO101-GGUF.tar.gz")
    sources.add_argument("--bundle", type=Path, help="legacy unpacked SmolVLA-K3-SO101 directory")
    args = parser.parse_args()
    try:
        if args.bundle:
            prepare(args.bundle, ROOT)
        else:
            prepare_model(args.model_archive, ROOT)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f"Preparation failed: {exc}\n")
