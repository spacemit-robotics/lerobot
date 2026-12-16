#!/usr/bin/env python3
# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Export synchronized LeRobot v3 video and state samples for the SmolVLA C++ --replay option."""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import av
import cv2
import numpy as np
import pyarrow.parquet as pq
from prepare_smolvla_k3 import runtime_fields

# Sample different stages of the task, once per episode, in a reproducible order.
PHASES = (0.02, 0.32, 0.55, 0.85, 0.43, 0.71, 0.2, 0.6)


def preprocess(rgb, height, width):
    """Match the C++ runner's bottom-right aligned resize and [-1, 1] normalization."""
    h, w = rgb.shape[:2]
    ratio = max(w / width, h / height)
    h, w = int(h / ratio), int(w / ratio)
    if min(h, w) < 1:
        raise ValueError("invalid image dimensions")
    image = np.full((height, width, 3), -1, dtype="<f4")
    image[-h:, -w:] = cv2.resize(rgb, (w, h), interpolation=cv2.INTER_LINEAR).astype(np.float32) / 127.5 - 1
    return image.transpose(2, 0, 1)


def read_rgb(root, key, episode, offset, fps):
    prefix = f"videos/{key}/"
    start = episode[prefix + "from_timestamp"]
    timestamp = start + offset
    if not (0 <= start <= timestamp < episode[prefix + "to_timestamp"]):
        raise ValueError(f"invalid {key} time range for episode {episode['episode_index']}")
    chunk, file = episode[prefix + "chunk_index"], episode[prefix + "file_index"]
    path = root / "videos" / key / f"chunk-{chunk:03d}" / f"file-{file:03d}.mp4"
    with av.open(str(path)) as container:
        stream = container.streams.video[0]
        container.seek(int(timestamp / stream.time_base), stream=stream, backward=True)
        for frame in container.decode(stream):
            if frame.time is None:
                continue
            if abs(frame.time - timestamp) <= 0.45 / fps:
                return frame.to_ndarray(format="rgb24")
            if frame.time > timestamp:
                break
    raise ValueError(f"no aligned video frame at {timestamp:.6f}s in {path}")


def select_samples(root, keys, task, start, count):
    columns = ["episode_index", "tasks", "length", "dataset_from_index", "dataset_to_index"]
    for key in keys:
        columns.extend(
            f"videos/{key}/{k}" for k in ("chunk_index", "file_index", "from_timestamp", "to_timestamp")
        )
    episodes = pq.read_table(root / "meta/episodes", columns=columns).to_pylist()
    by_id = {ep["episode_index"]: ep for ep in episodes}
    stop = len(episodes) if count is None else start + count
    if len(by_id) != len(episodes) or not 0 <= start < stop <= len(episodes):
        raise ValueError("invalid episode range or duplicate episode index")
    selected = []
    for i in range(start, stop):
        ep = by_id[i]
        length = ep["length"]
        if (
            ep["tasks"] != [task]
            or length <= 0
            or ep["dataset_to_index"] - ep["dataset_from_index"] != length
        ):
            raise ValueError(f"episode {i} does not match the task or frame range")
        frame = int(PHASES[(i - start) % len(PHASES)] * (length - 1))
        selected.append((ep, frame, ep["dataset_from_index"] + frame))

    columns = ["index", "episode_index", "frame_index", "timestamp", "observation.state"]
    indices = [index for _, _, index in selected]
    table = pq.read_table(root / "data", columns=columns, filters=[("index", "in", indices)])
    states = {row["index"]: row for row in table.to_pylist()}
    if len(table) != len(selected) or set(states) != set(indices):
        raise ValueError("missing or duplicate state samples")
    return [(ep, frame, states[index]) for ep, frame, index in selected]


def export(
    dataset: Path, runtime: Path, output: Path, start_episode: int = 0, count: int | None = None
) -> int:
    if output.exists() or output.is_symlink():
        raise FileExistsError(f"choose a new output path: {output}")
    info = json.loads((dataset / "meta/info.json").read_text(encoding="utf-8"))
    fps = info["fps"]
    if not info["codebase_version"].startswith("v3.") or not np.isfinite(fps) or fps <= 0:
        raise ValueError("expected a LeRobot v3 dataset with a positive frame rate")
    meta = runtime_fields(runtime.read_text(encoding="utf-8").splitlines())
    keys = meta["image_keys"]
    height, width = map(int, meta["resize_hw"])
    if len(keys) != 2 or len(set(keys)) != 2 or meta["empty_cameras"] != ["0"] or min(height, width) <= 0:
        raise ValueError("expected two distinct cameras and a positive resize_hw")
    for key in keys:
        if (
            not key.startswith("observation.images.")
            or "/" in key
            or info["features"][key]["dtype"] != "video"
        ):
            raise ValueError(f"invalid video key: {key}")
    dim, padded = int(meta["state_dim"][0]), int(meta["max_state_dim"][0])
    mean, std = (np.array(meta[k], dtype=np.float32) for k in ("state_mean", "state_std"))
    names = info["features"]["observation.state"]["names"]
    if not (0 < dim <= padded and len(names) == dim and mean.shape == std.shape == (dim,)):
        raise ValueError("invalid observation state dimensions")
    if [name.removesuffix(".pos") for name in names] != meta["motor_order"]:
        raise ValueError("dataset motor order does not match runtime.txt")
    if not np.isfinite([mean, std]).all() or (std <= 0).any():
        raise ValueError("invalid state normalization")

    samples = select_samples(dataset, keys, " ".join(meta["task"]), start_episode, count)
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as temp:
        partial = Path(temp) / "replay.bin"
        with partial.open("wb") as stream:
            for ep, frame, row in samples:
                offset = frame / fps
                if (row["episode_index"], row["frame_index"]) != (ep["episode_index"], frame) or not (
                    abs(row["timestamp"] - offset) <= 0.45 / fps
                ):
                    raise ValueError(f"misaligned state at row {row['index']}")
                raw = np.array(row["observation.state"], dtype=np.float32)
                if raw.shape != (dim,) or not np.isfinite(raw).all():
                    raise ValueError(f"invalid observation state at row {row['index']}")
                state = np.zeros(padded, dtype="<f4")
                state[:dim] = (raw - mean) / std
                if not np.isfinite(state).all():
                    raise ValueError(f"invalid normalized state at row {row['index']}")
                for key in keys:
                    rgb = read_rgb(dataset, key, ep, offset, fps)
                    preprocess(rgb, height, width).tofile(stream)
                state.tofile(stream)
        output.hardlink_to(partial)
    return len(samples)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True, help="LeRobot v3 dataset root")
    parser.add_argument("--runtime", type=Path, required=True, help="Model runtime.txt")
    parser.add_argument("--output", type=Path, required=True, help="New binary replay file")
    parser.add_argument("--start-episode", type=int, default=0, help="First episode index (zero-based)")
    parser.add_argument("--count", type=int, help="Number of episodes (default: all remaining)")
    args = parser.parse_args()
    try:
        size = export(args.dataset, args.runtime, args.output, args.start_episode, args.count)
    except (OSError, ValueError, KeyError, TypeError, IndexError, av.FFmpegError, cv2.error) as exc:
        parser.error(str(exc))
    print(f"Wrote {size} records to {args.output}")


if __name__ == "__main__":
    main()
