#!/usr/bin/env python3
# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Build a K3-optimized FP16 SmolVLA bundle from the SO-101 two-camera FP32 export."""

import argparse
import shutil
import subprocess
import sys
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import onnx
from google.protobuf.message import DecodeError
from onnx import TensorProto, helper, numpy_helper

if __package__:
    from .smolvla_calibration import validate_runtime_calibration
else:
    from smolvla_calibration import validate_runtime_calibration

# The prefill graph consumes 64 tokens per camera, then the prompt and one state.
IMAGE_TOKENS = 128
PROMPT_LENGTH = 48
ACTIVE_TOKENS = 8
PREFIX_LENGTH = IMAGE_TOKENS + PROMPT_LENGTH + 1
TRIMMED_LENGTH = IMAGE_TOKENS + ACTIVE_TOKENS + 1
CHUNK_SIZE = 50
VOCAB_SIZE = 49280


def require(ok, why):
    if not ok:
        raise ValueError(why)


def prune(graph):
    """Remove unreachable ONNX nodes and their unused initializers."""
    live = {o.name for o in graph.output}
    for i in reversed(range(len(graph.node))):
        node = graph.node[i]
        if live.intersection(node.output):
            live.update(node.input)
        else:
            del graph.node[i]
    for i in reversed(range(len(graph.initializer))):
        if graph.initializer[i].name not in live:
            del graph.initializer[i]


def const(graph, name, value):
    graph.initializer.append(
        numpy_helper.from_array(np.asarray(value, dtype=np.int64 if isinstance(value, list) else None), name)
    )
    return name


def specialize_vision(model):
    """Resolve dynamic attention reshapes for the top and wrist image pair."""
    batch = 2
    graph = model.graph
    check_layout(
        graph,
        [
            ("image", TensorProto.FLOAT, [0, 3, 512, 512]),
            ("image_hidden_states", TensorProto.FLOAT, [0, 1024, 768]),
        ],
    )
    for info in (graph.input[0], graph.output[0]):
        info.type.tensor_type.shape.dim[0].dim_value = batch
    tensors = {
        t.name: numpy_helper.to_array(t) for t in graph.initializer if t.data_type == onnx.TensorProto.INT64
    }
    replacements = {}
    for node in graph.node:
        if node.op_type == "Concat" and "/self_attn/" in node.name:
            shape = [batch] + [int(tensors[k].item()) for k in node.input[1:]]
            if shape not in ([batch, 1024, 12, 64], [batch, 1024, 768]):
                raise ValueError(f"Unexpected attention reshape {shape}")
            replacements[node.output[0]] = f"vision_shape_{len(shape)}d"
            if not any(t.name == replacements[node.output[0]] for t in graph.initializer):
                graph.initializer.append(
                    numpy_helper.from_array(np.array(shape, dtype=np.int64), replacements[node.output[0]])
                )
    modified = 0
    for node in graph.node:
        if node.op_type == "Reshape" and node.input[1] in replacements:
            node.input[1] = replacements[node.input[1]]
            modified += 1
    if modified != 48 or len(replacements) != 24:
        raise ValueError("Expected four dynamic reshapes in each of twelve layers")
    prune(graph)
    del graph.value_info[:]
    return onnx.shape_inference.infer_shapes(model, strict_mode=True)


def move_kv(prefill, denoise):
    """Cache the 16 prompt-only projections shared by all diffusion steps."""
    prefill_producers = {value: node for node in prefill.node for value in node.output}
    denoise_producers = {value: node for node in denoise.node for value in node.output}
    by_name = {n.name: n for n in denoise.node}
    init = {v.name: v for v in denoise.initializer}
    flat = const(prefill, "kv_flat", [1, PREFIX_LENGTH, 320])
    heads = const(prefill, "kv_heads", [1, PREFIX_LENGTH, 5, 64])
    add_before, bypass = {}, {}
    for output, short in [("past_keys", "k"), ("past_values", "v")]:
        cast = prefill_producers[output]
        stack = prefill_producers[cast.input[0]]
        require(
            cast.op_type == "Cast" and stack.op_type == "Concat" and len(stack.input) == 16,
            "unexpected prefill cache layout",
        )
        for layer in range(1, 16, 2):
            insert = prefill_producers[stack.input[layer]]
            proj = by_name[f"/{short}_proj_{layer}/MatMul"]
            before = denoise_producers[proj.input[0]]
            gather = denoise_producers[before.input[0]]
            source = denoise_producers[gather.input[0]]
            (after,) = (n for n in denoise.node if proj.output[0] in n.input)
            weight = init[proj.input[1]]
            require(
                insert.op_type == "Unsqueeze"
                and proj.op_type == "MatMul"
                and before.op_type == after.op_type == "Reshape"
                and gather.op_type == "Gather"
                and source.op_type == "Cast"
                and source.input[0] == output
                and list(weight.dims) == [320, 320]
                and numpy_helper.to_array(init[gather.input[1]]).item() == layer,
                f"unsupported projection {proj.name}",
            )
            name = f"cached_{short}_{layer}"
            w = const(prefill, name + "_w", numpy_helper.to_array(weight))
            add_before[insert.name] = [
                helper.make_node("Reshape", [insert.input[0], flat], [name + "_in"], name=name + "_flat"),
                helper.make_node("MatMul", [name + "_in", w], [name + "_out"], name=name + "_proj"),
                helper.make_node("Reshape", [name + "_out", heads], [name], name=name + "_heads"),
            ]
            insert.input[0] = name
            bypass[after.output[0]] = gather.output[0]
    nodes = []
    for n in prefill.node:
        nodes.extend(add_before.get(n.name, []))
        nodes.append(n)
    del prefill.node[:]
    prefill.node.extend(nodes)
    for n in denoise.node:
        n.input[:] = [bypass.get(inp, inp) for inp in n.input]
    prune(denoise)


def trim_prefix(graph):
    """Drop padding and move the final state token with its causal mask."""
    seq = TRIMMED_LENGTH
    for spec in [*graph.input, *graph.output]:
        for dim in spec.type.tensor_type.shape.dim:
            if dim.dim_value == PREFIX_LENGTH:
                dim.dim_value = seq
            elif spec.name in ("lang_tokens", "lang_masks") and dim.dim_value == PROMPT_LENGTH:
                dim.dim_value = ACTIVE_TOKENS
    for v in graph.initializer:
        if v.name == "/LessOrEqual_output_0":
            indices = [*range(seq - 1), PREFIX_LENGTH - 1]
            mask = numpy_helper.to_array(v)[:, indices, :][:, :, indices]
            v.CopyFrom(numpy_helper.from_array(mask, v.name))
        elif v.data_type == TensorProto.INT64 and np.prod(v.dims) <= 8:
            a = numpy_helper.to_array(v).copy()
            if np.any(a == PREFIX_LENGTH) or np.any(a == PREFIX_LENGTH + CHUNK_SIZE):
                a[a == PREFIX_LENGTH] = seq
                a[a == PREFIX_LENGTH + CHUNK_SIZE] = seq + CHUNK_SIZE
                v.CopyFrom(numpy_helper.from_array(a, v.name))


def grouped_query(graph, seq, is_prefill):
    """Compute 5 groups of 3 queries without materializing repeated key/value heads."""
    qlen = seq if is_prefill else CHUNK_SIZE
    producers = {out: n for n in graph.node for out in n.output}
    inputs = {v.name: v for v in graph.initializer}
    new_nodes = []
    rewritten = 0
    for node in graph.node:
        if node.op_type != "MatMul" or not node.name.startswith("/MatMul"):
            new_nodes.append(node)
            continue
        transpose = producers[node.input[1]]
        reshape = producers[transpose.input[0]]
        expand = producers[reshape.input[0]]
        unsqueeze = producers[expand.input[0]]
        require(
            (transpose.op_type, reshape.op_type, expand.op_type, unsqueeze.op_type)
            == ("Transpose", "Reshape", "Expand", "Unsqueeze"),
            "unexpected GQA layout",
        )
        dims = numpy_helper.to_array(inputs[expand.input[1]]).tolist()
        klen = dims[1]
        require(dims == [1, klen, 5, 3, 64] and klen in (seq, seq + CHUNK_SIZE), "unexpected groups")
        transpose.input[0] = unsqueeze.input[0]
        is_qk = rewritten % 2 == 0
        width_in, width_out = (64, klen) if is_qk else (klen, 64)
        name = "gqa_" + str(rewritten)
        x, y = node.input[0], node.output[0]
        before = const(graph, name + "_before", [1, 5, qlen * 3, width_in])
        after = const(graph, name + "_after", [1, 15, qlen, width_out])
        node.input[0], node.output[0] = name + "_x", name + "_y"
        new_nodes.extend(
            [
                helper.make_node("Reshape", [x, before], [node.input[0]], name=name + "_group"),
                node,
                helper.make_node("Reshape", [node.output[0], after], [y], name=name + "_ungroup"),
            ]
        )
        rewritten += 1
    require(rewritten == (30 if is_prefill else 32), "unexpected attention count")
    del graph.node[:]
    graph.node.extend(new_nodes)
    prune(graph)


def static_masks(graph, seq, is_prefill):
    """Use only with fully populated right-trimmed language metadata."""
    arrays = {v.name: v for v in graph.initializer}
    # Exporter versions assign different numbers to Unsqueeze nodes. Locate
    # the full and prefix-only masks by their producers instead of their IDs.
    producers = {out: n for n in graph.node for out in n.output}
    conditions = {node.input[0] for node in graph.node if node.op_type == "Where"}
    if is_prefill:
        prefix = numpy_helper.to_array(arrays["/LessOrEqual_output_0"])[:, None, :, :]
        require(len(conditions) == 1, "expected a single prefill attention mask")
        masks = {next(iter(conditions)): prefix}
    else:
        prefix = np.ones((1, 1, CHUNK_SIZE, seq), dtype=bool)
        sources = {}
        for condition in conditions:
            expand = producers[condition]
            require(expand.op_type == "Unsqueeze", "unexpected attention mask rank")
            source = producers[expand.input[0]]
            sources[source.op_type] = (condition, source)
        require(len(conditions) == 2 and set(sources) == {"Concat", "Slice"}, "unexpected denoise masks")
        full, concat = sources["Concat"]
        partial, sliced = sources["Slice"]
        require(sliced.input[0] == concat.output[0], "unexpected prefix mask source")
        suffix = numpy_helper.to_array(arrays[concat.input[1]])[:, None, :, :]
        require(suffix.shape == (1, 1, CHUNK_SIZE, CHUNK_SIZE), "unexpected suffix mask shape")
        masks = {full: np.concatenate((prefix, suffix), axis=-1), partial: prefix}
    bias = {}
    for name, mask in masks.items():
        if not mask.all():
            bias[name] = const(graph, "bias" + name, np.where(mask, 0.0, -10000.0).astype(np.float16))
    alias = {}
    for node in graph.node:
        node.input[:] = [alias.get(x, x) for x in node.input]
        if node.op_type == "Where":
            condition, score, false_val = node.input
            require(
                condition in masks and numpy_helper.to_array(arrays[false_val]).item() == -10000.0,
                "unexpected attention mask",
            )
            if condition in bias:
                node.input[:] = [score, bias[condition]]
                node.op_type = "Add"
            else:
                alias[node.output[0]] = score
    prune(graph)


def fold_positions(graph, seq, is_prefill):
    """Fold prefix-dependent RoPE only. Never freeze the diffusion timestep."""
    params = {v.name: v for v in graph.initializer}
    producers = {out: n for n in graph.node for out in n.output}
    starts = {"": (0, seq)} if is_prefill else {"_1": (seq, CHUNK_SIZE), "_3": (0, CHUNK_SIZE)}
    names = {n.name: n for n in graph.node}
    replace = {}
    for suffix, (start, size) in starts.items():
        pos = np.arange(start, start + size, dtype=np.float32).reshape(1, size, 1, 1)
        for op, fn in [("Sin", np.sin), ("Cos", np.cos)]:
            node = names["/" + op + suffix]
            require(node.op_type == op, "unexpected RoPE")
            unsqueeze = producers[node.input[0]]
            division = producers[unsqueeze.input[0]]
            require(
                unsqueeze.op_type == "Unsqueeze" and division.op_type == "Div",
                "unexpected RoPE frequency path",
            )
            denominator = numpy_helper.to_array(params[division.input[1]])
            require(
                denominator.shape == (1, 1, 32) and np.all(denominator > 0), "unexpected RoPE frequencies"
            )
            omega = denominator.astype(np.float32).reshape(1, 1, 1, 32)
            value = fn(pos / omega).astype(np.float16)
            replace[node.output[0]] = const(graph, "rope" + node.name, value)
    for node in graph.node:
        node.input[:] = [replace.get(x, x) for x in node.input]
    prune(graph)


def half_cache(prefill, denoise):
    """Change only key/value transport to FP16; requires a typed runner."""
    for cache in ("past_keys", "past_values"):
        (dst,) = (v for v in prefill.output if v.name == cache)
        (src,) = (v for v in denoise.input if v.name == cache)
        dst.type.tensor_type.elem_type = src.type.tensor_type.elem_type = TensorProto.FLOAT16
        (outcast,) = (n for n in prefill.node if cache in n.output)
        (incast,) = (n for n in denoise.node if cache in n.input)
        require(outcast.op_type == incast.op_type == "Cast", "unsupported cache conversion")
        (concat,) = (n for n in prefill.node if outcast.input[0] in n.output)
        require(concat.op_type == "Concat" and len(concat.output) == 1, "unsupported cache")
        concat.output[0] = cache
        prefill.node.remove(outcast)
        for node in denoise.node:
            node.input[:] = [cache if x == incast.output[0] else x for x in node.input]
        denoise.node.remove(incast)


def trim_runtime(text: str) -> str:
    """Validate the two-camera SO-101 runtime and preserve stats and calibration verbatim."""
    lines = text.splitlines()
    fields = {}
    for line in lines:
        parts = line.split()
        if not parts or parts[0].startswith("#") or parts[0] == "calib":
            continue
        key, *values = parts
        require(key not in fields, f"duplicate runtime field: {key}")
        fields[key] = values
    expected = {
        "resize_hw": [512, 512],
        "tokenizer_max_length": [PROMPT_LENGTH],
        "empty_cameras": [0],
        "state_dim": [6],
        "action_dim": [6],
        "max_state_dim": [32],
        "max_action_dim": [32],
        "chunk_size": [CHUNK_SIZE],
    }
    for key, values in expected.items():
        require(fields.get(key) == list(map(str, values)), f"expected {key} {' '.join(map(str, values))}")
    for field, size in (("image_keys", 2), ("motor_order", 6)):
        keys = fields.get(field, [])
        require(len(keys) == len(set(keys)) == size, f"expected {size} distinct names in {field}")
    validate_runtime_calibration(lines, fields["motor_order"])
    steps = fields.get("n_action_steps", [])
    require(len(steps) == 1 and 0 < int(steps[0]) <= CHUNK_SIZE, "invalid n_action_steps")
    for key in ("state_mean", "state_std", "action_mean", "action_std"):
        stats = np.asarray(fields.get(key, []), dtype=np.float32)
        require(stats.shape == (6,) and np.isfinite(stats).all(), f"invalid runtime field: {key}")
        if key.endswith("_std"):
            require((stats > 0).all(), f"non-positive runtime field: {key}")
    masks = fields.get("lang_masks", [])
    tokens = fields.get("lang_tokens", [])
    require(
        masks == ["1"] * ACTIVE_TOKENS + ["0"] * (PROMPT_LENGTH - ACTIVE_TOKENS),
        f"expected {ACTIVE_TOKENS} active tokens followed by right padding",
    )
    require(
        len(tokens) == PROMPT_LENGTH and all(0 <= int(t) < VOCAB_SIZE for t in tokens[:ACTIVE_TOKENS]),
        "invalid lang_tokens",
    )
    replacements = {
        "tokenizer_max_length": [str(ACTIVE_TOKENS)],
        "lang_tokens": tokens[:ACTIVE_TOKENS],
        "lang_masks": masks[:ACTIVE_TOKENS],
    }
    for i, line in enumerate(lines):
        if line.strip():
            key = line.split(maxsplit=1)[0]
            if key in replacements:
                lines[i] = " ".join([key, *replacements[key]])
    return "\n".join(lines) + "\n"


def load_model(source: Path, name: str, *, allow_fp32: bool = False):
    try:
        model = onnx.load(source / name, load_external_data=False)
    except DecodeError as exc:
        raise ValueError(f"invalid ONNX file: {name}") from exc
    require(
        not any(t.data_location == TensorProto.EXTERNAL for t in model.graph.initializer),
        f"{name} must contain its weights",
    )
    require(
        allow_fp32 or any(t.data_type == TensorProto.FLOAT16 for t in model.graph.initializer),
        f"expected FP16 weights in {name}",
    )
    return model


def check_layout(graph, specs):
    # The published FP32 export predates the SDK's new vision tensor names.
    # Only the names differ. Keep checking every dimension, type and position.
    aliases = {"pixel_values": "image", "vision_tokens": "image_hidden_states", "text_tokens": "image_embs"}
    actual = [
        (
            aliases.get(v.name, v.name),
            v.type.tensor_type.elem_type,
            [d.dim_value for d in v.type.tensor_type.shape.dim],
        )
        for v in (*graph.input, *graph.output)
    ]
    require(actual == specs, f"unexpected input/output layout in {graph.name}: {actual}")


def optimize_fp16_graphs(source: Path, dest: Path):
    """Optimize the converted graphs and check every artifact before publication."""
    connector = load_model(source, "connector.onnx")
    check_layout(
        connector.graph,
        [
            ("image_hidden_states", TensorProto.FLOAT, [0, 1024, 768]),
            ("image_embs", TensorProto.FLOAT, [0, 64, 960]),
        ],
    )
    onnx.checker.check_model(connector)
    shutil.copyfile(source / "connector.onnx", dest / "connector.onnx")

    vision = specialize_vision(load_model(source, "vision_encoder.onnx"))
    onnx.checker.check_model(vision, full_check=True)
    onnx.save(vision, dest / "vision_encoder.onnx")
    del vision, connector

    prefill = load_model(source, "prefill_lm.onnx")
    denoise = load_model(source, "denoise_step.onnx")
    cache = [(key, TensorProto.FLOAT, [16, 1, PREFIX_LENGTH, 5, 64]) for key in ("past_keys", "past_values")]
    masks = ("prefix_pad_masks", TensorProto.BOOL, [1, PREFIX_LENGTH])
    check_layout(
        prefill.graph,
        [
            ("image_embs", TensorProto.FLOAT, [1, IMAGE_TOKENS, 960]),
            ("lang_tokens", TensorProto.INT64, [1, PROMPT_LENGTH]),
            ("lang_masks", TensorProto.INT64, [1, PROMPT_LENGTH]),
            ("state", TensorProto.FLOAT, [1, 32]),
            *cache,
            masks,
        ],
    )
    check_layout(
        denoise.graph,
        [
            ("x_t", TensorProto.FLOAT, [1, CHUNK_SIZE, 32]),
            ("timestep", TensorProto.FLOAT, [1]),
            masks,
            *cache,
            ("v_t", TensorProto.FLOAT, [1, CHUNK_SIZE, 32]),
        ],
    )

    prune(prefill.graph)
    prune(denoise.graph)
    move_kv(prefill.graph, denoise.graph)
    for graph, is_prefill in ((prefill.graph, True), (denoise.graph, False)):
        trim_prefix(graph)
        static_masks(graph, TRIMMED_LENGTH, is_prefill)
        grouped_query(graph, TRIMMED_LENGTH, is_prefill)
        fold_positions(graph, TRIMMED_LENGTH, is_prefill)
    half_cache(prefill.graph, denoise.graph)

    for name, model in (("prefill_lm.onnx", prefill), ("denoise_step.onnx", denoise)):
        onnx.save(model, dest / name)
        onnx.checker.check_model(str(dest / name))


def optimize_graphs(source: Path, dest: Path):
    # The exported inputs and outputs remain FP32 even after conversion. The
    # connector projection weights distinguish FP32 from an existing FP16 set.
    connector = load_model(source, "connector.onnx", allow_fp32=True)
    types = {t.data_type for t in connector.graph.initializer if len(t.dims) == 2}
    del connector
    if types == {TensorProto.FLOAT16}:
        optimize_fp16_graphs(source, dest)
        return
    require(types == {TensorProto.FLOAT}, "expected FP32 or FP16 connector projection weights")
    require(find_spec("xslim") is not None, "FP32 conversion requires xslim; install it on the host PC")

    tools = Path(__file__).resolve().parent
    with TemporaryDirectory(dir=dest) as tmp:
        fp16 = Path(tmp) / "fp16"
        repaired = Path(tmp) / "repaired"
        for script, src, dst, options in (
            ("convert_smolvla_fp32_to_fp16.py", source, fp16, []),
            ("surgery_smolvla_fp16.py", fp16, repaired, ["--no-smoke"]),
        ):
            command = [sys.executable, tools / script, "--input-dir", src, "--output-dir", dst, *options]
            try:
                subprocess.run(command, check=True)
            except subprocess.CalledProcessError as exc:
                raise ValueError(f"{script} failed with exit status {exc.returncode}") from exc
        optimize_fp16_graphs(repaired, dest)


def optimize(model_dir: Path, runtime: Path, output_dir: Path) -> None:
    """Stage the complete set beside its destination to keep the source and prior outputs intact."""
    if output_dir.is_symlink() or output_dir.exists():
        raise FileExistsError(f"choose a new output directory: {output_dir}")
    require(
        not output_dir.resolve().is_relative_to(model_dir.resolve()), "output must be outside --model-dir"
    )
    metadata = trim_runtime(runtime.read_text(encoding="utf-8"))
    output_dir.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".smolvla-", dir=output_dir.parent) as tmp:
        staging = Path(tmp)
        try:
            optimize_graphs(model_dir, staging)
        except (
            IndexError,
            KeyError,
            onnx.checker.ValidationError,
            onnx.shape_inference.InferenceError,
        ) as exc:
            raise ValueError(f"unsupported SmolVLA graph layout: {exc}") from exc
        (staging / "runtime.txt").write_text(metadata, encoding="utf-8")
        staging.rename(output_dir)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--model-dir", type=Path, required=True, help="SmolVLA FP32 export or existing repaired FP16 graphs"
    )
    parser.add_argument("--runtime", type=Path, required=True, help="Metadata from export_smolvla_runtime.py")
    parser.add_argument("--output-dir", type=Path, required=True, help="New K3 model directory")
    args = parser.parse_args()
    try:
        optimize(args.model_dir, args.runtime, args.output_dir)
    except (OSError, ValueError) as exc:
        parser.error(f"cannot optimize SmolVLA: {exc}")
    print(f"Wrote K3 SmolVLA models and runtime.txt to {args.output_dir}")


if __name__ == "__main__":
    main()
