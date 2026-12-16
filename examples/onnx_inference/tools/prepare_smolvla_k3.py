#!/usr/bin/env python3
# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Build the SO-101 K3 policy from FP32, install its published bundle, or add local calibration."""

import argparse
import hashlib
import json
import os
import shutil
import tarfile
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, build_opener

if __package__:
    from .smolvla_calibration import validate_calibration, validate_runtime_calibration
else:
    from smolvla_calibration import validate_calibration, validate_runtime_calibration

TOOLS = Path(__file__).resolve().parent
TEMPLATE = TOOLS / "smolvla_native/so101_green_cube.txt"
DEFAULT_OUTPUT = TOOLS.parent / "models/onnx/smolvla-k3"
MODEL = "so101_smolvla_pick_green_cube_2cam_100k_fp32"
BASE_URL = "https://archive.spacemit.com/spacemit-ai/model_zoo/vla/smolvla/models/onnx"
SHA256 = "cf9de2dc9f30ecfd6e22c851f96d50b108756d5998107ff379b8d30a0143d8f9"
OPTIMIZED = "so101_smolvla_pick_green_cube_2cam_100k_fp16_k3_optimized"
OPTIMIZED_SHA256 = "7adcdfabdbbf6b1531e3702a7dae51673e69c499a031accc3767738a8536e518"
GRAPHS = ("vision_encoder.onnx", "connector.onnx", "prefill_lm.onnx", "denoise_step.onnx")


class _ArchiveRedirect(HTTPRedirectHandler):
    """Keep the model download on HTTPS when the archive redirects to a mirror."""

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        if urlsplit(newurl).scheme != "https":
            raise ValueError("model download requires an HTTPS redirect")
        return super().redirect_request(req, fp, code, msg, headers, newurl)


def verify_archive(archive: Path, expected: str) -> None:
    digest = hashlib.sha256()
    with archive.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    if digest.hexdigest() != expected:
        raise ValueError(f"SHA-256 mismatch for {archive}")


def fetch_archive(cache: Path, model: str, expected: str) -> Path:
    if model not in (MODEL, OPTIMIZED):
        raise ValueError("unknown SmolVLA model archive")
    archive = cache / f"{model}.tar.gz"
    if archive.exists():
        verify_archive(archive, expected)
        return archive
    cache.mkdir(parents=True, exist_ok=True)
    url = f"{BASE_URL}/{archive.name}"
    print(f"Downloading {url}", flush=True)
    with TemporaryDirectory(dir=cache) as temp:
        partial = Path(temp) / archive.name
        opener = build_opener(_ArchiveRedirect)
        with opener.open(url, timeout=120) as response, partial.open("wb") as stream:
            shutil.copyfileobj(response, stream)
        verify_archive(partial, expected)
        return partial.replace(archive)


def prepare_graphs(output: Path, archive: Path | None, *, published: bool = False) -> None:
    model, expected = (OPTIMIZED, OPTIMIZED_SHA256) if published else (MODEL, SHA256)
    if archive is None:
        cache = Path(os.environ.get("SMOLVLA_MODEL_CACHE") or output.parent / ".cache")
        archive = fetch_archive(cache, model, expected)
    else:
        verify_archive(archive, expected)

    prefix = "smolvla-k3" if published else MODEL
    names = (*GRAPHS, "runtime.txt") if published else GRAPHS
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as temp:
        source = Path(temp)
        with tarfile.open(archive, "r|gz") as tar:
            for member in tar:
                name = Path(member.name).name
                if member.name == f"{prefix}/{name}" and name in names and member.isfile():
                    with tar.extractfile(member) as src, (source / name).open("xb") as dst:
                        shutil.copyfileobj(src, dst)
        if not all((source / name).is_file() and (source / name).stat().st_size for name in names):
            raise ValueError(f"incomplete model archive: {archive}")
        if published:
            validate_bundle(source)
            source.rename(output)
        else:
            # Graph conversion runs on the PC only. Deployment needs no ONNX toolchain.
            if __package__:
                from .optimize_smolvla_k3 import optimize
            else:
                from optimize_smolvla_k3 import optimize

            optimize(source, TEMPLATE, output)


def calibration_lines(path: Path) -> list[str]:
    if __package__:
        from .export_smolvla_runtime import _calibration_lines
    else:
        from export_smolvla_runtime import _calibration_lines

    data = json.loads(path.read_text(encoding="utf-8"))
    validate_calibration(data)
    # Export the validated snapshot even if the local calibration file changes.
    with TemporaryDirectory() as temp:
        snapshot = Path(temp) / "calibration.json"
        snapshot.write_text(json.dumps(data), encoding="utf-8")
        return _calibration_lines(snapshot)


def runtime_fields(lines: list[str]) -> dict[str, list[str]]:
    fields = {}
    for line in lines:
        parts = line.split()
        if not parts or parts[0].startswith("#") or parts[0] == "calib":
            continue
        key, *values = parts
        if key in fields:
            raise ValueError(f"duplicate runtime field: {key}")
        fields[key] = values
    return fields


def validate_bundle(output: Path) -> list[str]:
    for name in (*GRAPHS, "runtime.txt"):
        path = output / name
        if not path.is_file() or not path.stat().st_size:
            raise ValueError(f"incomplete model bundle: missing or empty {path}")

    runtime = output / "runtime.txt"
    lines = runtime.read_text(encoding="utf-8").splitlines()
    expected = runtime_fields(TEMPLATE.read_text(encoding="utf-8").splitlines())
    expected["tokenizer_max_length"] = ["8"]
    for key in ("lang_tokens", "lang_masks"):
        expected[key] = expected[key][:8]
    fields = runtime_fields(lines)
    validate_runtime_calibration(lines, fields.get("motor_order", []))
    # The action queue length is a runtime choice, independent of the exported graph.
    queue = fields.get("n_action_steps", [])
    if len(queue) != 1 or not 1 <= int(queue[0]) <= int(expected["chunk_size"][0]):
        raise ValueError(f"{runtime}: invalid n_action_steps")
    del expected["n_action_steps"]
    for key, values in expected.items():
        if fields.get(key) != values:
            raise ValueError(f"{runtime}: {key} does not match the published K3 green cube policy")
    return lines


def prepare(
    output: Path, archive: Path | None = None, calibration: Path | None = None, *, published: bool = False
) -> None:
    new_lines = calibration_lines(calibration) if calibration else []
    if output.exists() and archive is not None:
        raise FileExistsError(f"choose a new --output-dir for the archive: {output}")
    if not output.exists():
        prepare_graphs(output, archive, published=published)
    lines = validate_bundle(output)
    runtime = output / "runtime.txt"
    existing = [line for line in lines if line.split()[:1] == ["calib"]]
    if not new_lines or new_lines == existing:
        return
    if existing:
        raise ValueError(f"{runtime} already contains calibration. Choose a separate --output-dir")
    lines = [line for line in lines if not line.startswith("# (no calibration provided;")]
    with TemporaryDirectory(dir=output) as temp:
        updated = Path(temp) / runtime.name
        updated.write_text("\n".join(lines + new_lines) + "\n", encoding="utf-8")
        updated.replace(runtime)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--published", action="store_true", help="Install the optimized release without conversion"
    )
    parser.add_argument("--archive", type=Path, help="Local FP32 archive, or K3 release with --published")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT, help="K3 model directory")
    parser.add_argument("--calibration", type=Path, help="SO-101 follower calibration JSON")
    args = parser.parse_args()
    try:
        prepare(args.output_dir, args.archive, args.calibration, published=args.published)
    except (OSError, ImportError, ValueError, tarfile.TarError) as exc:
        parser.error(str(exc))
    print(f"SmolVLA K3 model: {args.output_dir}")


if __name__ == "__main__":
    main()
