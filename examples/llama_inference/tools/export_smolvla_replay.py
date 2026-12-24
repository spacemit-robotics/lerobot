# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Recover packed RGB8 and physical state from LeRobot's paired SO-101 ONNX replay."""

import argparse
import json
import tempfile
from pathlib import Path

import numpy as np

CAMERAS = ("top", "wrist")
ORDER = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
IMAGE_SIZE = 2 * 3 * 512 * 512
RECORD_SIZE = IMAGE_SIZE + 32
NOISE_SIZE = 50 * 32


def export(frames: Path, runtime: Path, output: Path, noise: Path | None = None) -> None:
    """Write one libvla observation per record, publishing only a complete replay."""
    meta = {}
    for line in runtime.read_text(encoding="utf-8").splitlines():
        fields = line.split()
        if fields and fields[0] not in ("#", "calib"):
            meta[fields[0]] = fields[1:]
    if (
        meta["motor_order"] != ORDER
        or meta["image_keys"] != [f"observation.images.{name}" for name in CAMERAS]
        or meta["resize_hw"] != ["512", "512"]
        or meta["state_dim"] != ["6"]
        or meta["max_state_dim"] != ["32"]
    ):
        raise ValueError("expected SO-101 top/wrist replay with six joints")
    mean, std = (np.asarray(meta[k], dtype="<f4") for k in ("state_mean", "state_std"))
    if mean.shape != (6,) or std.shape != (6,) or not np.isfinite([mean, std]).all() or (std <= 0).any():
        raise ValueError("invalid normalization")
    count, extra = divmod(frames.stat().st_size, RECORD_SIZE * 4)
    if not count or extra:
        raise ValueError("invalid replay length")
    if noise and noise.stat().st_size != count * NOISE_SIZE * 4:
        raise ValueError("expected one 50x32 FP32 noise tensor per observation")
    if output.exists():
        raise FileExistsError(output)
    records = np.memmap(frames, mode="r", dtype="<f4", shape=(count, RECORD_SIZE))
    tensors = np.memmap(noise, mode="r", dtype="<f4", shape=(count, NOISE_SIZE)) if noise else None
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        stage = Path(tmp) / "replay"
        for i, row in enumerate(records):
            if not np.isfinite(row).all() or row[-26:].any():
                raise ValueError(f"invalid observation {i}")
            directory = stage / f"obs{i:06}"
            directory.mkdir(parents=True)
            # A finite normalized input can overflow when scaled back to joint units.
            with np.errstate(over="raise", invalid="raise"):
                try:
                    state = (mean + row[-32:-26] * std).tolist()
                except FloatingPointError as exc:
                    raise ValueError(f"joint state overflow in observation {i}") from exc
            obs = {"instruction": " ".join(meta["task"]), "state": {"state": state}, "cameras": {}}
            for name, image in zip(CAMERAS, row[:IMAGE_SIZE].reshape(2, 3, 512, 512), strict=True):
                if image.min() < -1 or image.max() > 1:
                    raise ValueError(f"out-of-range RGB in observation {i}")
                values = (image.transpose(1, 2, 0) + 1) * 127.5
                rgb = np.rint(values).astype("uint8")
                if np.max(np.abs(values - rgb)) > 0.001:
                    raise ValueError(f"non-RGB8 frame {i}")
                rgb.tofile(directory / f"{name}.u8")
                obs["cameras"][name] = {"width": 512, "height": 512, "file": f"{name}.u8"}
            if tensors is not None:
                if not np.isfinite(tensors[i]).all():
                    raise ValueError(f"invalid noise {i}")
                tensors[i].tofile(directory / "noise.f32")
                obs.update(noise_f32="noise.f32", noise_count=NOISE_SIZE)
            (directory / "observation.json").write_text(json.dumps(obs, allow_nan=False), encoding="utf-8")
        stage.rename(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", required=True, type=Path)
    parser.add_argument("--runtime", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--noise", type=Path, help="optional concatenated little-endian FP32 tensors")
    args = parser.parse_args()
    export(args.frames, args.runtime, args.output, args.noise)
