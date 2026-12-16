# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Host-side tests for the K3 SmolVLA optimizer. No cameras or robot SDK required."""

import os
import subprocess
import sys
import unittest
from contextlib import ExitStack
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

TOOLS = Path(__file__).resolve().parents[1] / "tools"
RUNTIME = TOOLS / "smolvla_native" / "so101_green_cube.txt"
HAS_ONNX = find_spec("onnx") is not None

if HAS_ONNX:
    import numpy as np
    import onnx
    from onnx import TensorProto, helper, numpy_helper

    with patch.object(sys, "path", [str(TOOLS), *sys.path]):
        import optimize_smolvla_k3 as optimizer


@unittest.skipUnless(HAS_ONNX, "host-side optimizer tests require onnx")
class RuntimeTest(unittest.TestCase):
    def setUp(self):
        self.metadata = RUNTIME.read_text(encoding="utf-8")

    def test_trim_only_padding(self):
        output = optimizer.trim_runtime(self.metadata)
        self.assertIn("tokenizer_max_length 8\n", output)
        self.assertIn("lang_tokens 21781 260 2654 20636 618 260 3985 198\n", output)
        self.assertIn("lang_masks 1 1 1 1 1 1 1 1\n", output)
        self.assertNotIn("\ncalib ", output)

    def test_calibration_preserved(self):
        names = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
        calibration = "".join(
            f"calib {name} id {index} drive_mode 0 range_min 100 range_max 4000 "
            f"norm_mode {'RANGE_0_100' if name == 'gripper' else 'DEGREES'}\n"
            for index, name in enumerate(names, 1)
        )
        self.assertTrue(optimizer.trim_runtime(self.metadata + calibration).endswith(calibration))
        with self.assertRaisesRegex(ValueError, "six-motor"):
            optimizer.trim_runtime(self.metadata + calibration.splitlines()[0])
        with self.assertRaisesRegex(ValueError, "motor ID"):
            optimizer.trim_runtime(self.metadata + calibration.replace("id 6", "id 1"))
        with self.assertRaisesRegex(ValueError, "motor_order"):
            optimizer.trim_runtime(self.metadata.replace("gripper", "unknown") + calibration)

    def test_incompatible_inputs(self):
        for old, new in (
            ("resize_hw 512 512", "resize_hw 256 256"),
            ("observation.images.wrist", "observation.images.top"),
            ("lang_masks 1 1", "lang_masks 1 0"),
            ("lang_masks 1 1", "lang_masks 1 1 1"),
            ("tokenizer_max_length 48", "tokenizer_max_length 8"),
            ("lang_tokens 21781", "lang_tokens -1"),
            ("action_std ", "action_std nan "),
            ("chunk_size 50", "chunk_size 25"),
            ("n_action_steps 50", "n_action_steps 51"),
        ):
            with self.subTest(field=new), self.assertRaises(ValueError):
                optimizer.trim_runtime(self.metadata.replace(old, new))
        with self.assertRaises(ValueError):
            optimizer.trim_runtime(self.metadata + "chunk_size 50\n")


@unittest.skipUnless(HAS_ONNX, "host-side optimizer tests require onnx")
class GraphTest(unittest.TestCase):
    def test_published_tensor_names_preserve_shape_checks(self):
        for name, canonical in (
            ("pixel_values", "image"),
            ("vision_tokens", "image_hidden_states"),
            ("text_tokens", "image_embs"),
        ):
            value = helper.make_tensor_value_info(name, TensorProto.FLOAT, [None, 64, 960])
            graph = helper.make_graph([], "io", [value], [])
            optimizer.check_layout(graph, [(canonical, TensorProto.FLOAT, [0, 64, 960])])
            with self.assertRaisesRegex(ValueError, "layout"):
                optimizer.check_layout(graph, [(canonical, TensorProto.FLOAT, [0, 128, 960])])

    def make_source(self, work, dtype):
        source = Path(work) / "model inputs"
        source.mkdir()
        weight = numpy_helper.from_array(np.ones((2, 3), dtype=dtype), "projection")
        graph = helper.make_graph([], "connector", [], [], initializer=[weight])
        onnx.save(helper.make_model(graph), source / "connector.onnx")
        return source

    def test_fp32_conversion_pipeline(self):
        commands = []

        def convert(cmd, check):
            self.assertTrue(check)
            self.assertEqual(cmd[0], sys.executable)
            script = Path(cmd[1])
            self.assertEqual(script.parent, TOOLS)
            src = Path(cmd[cmd.index("--input-dir") + 1])
            dst = Path(cmd[cmd.index("--output-dir") + 1])
            self.assertEqual(src, commands[-1][1] if commands else source)
            dst.mkdir()
            commands.append((script.name, dst))

        def finalize(src, dst):
            self.assertEqual(src, commands[-1][1])
            self.assertTrue(src.exists())
            (dst / "connector.onnx").write_bytes(b"optimized")

        with ExitStack() as stack:
            work = stack.enter_context(TemporaryDirectory())
            stack.enter_context(patch.object(optimizer, "find_spec", return_value=True))
            stack.enter_context(patch.object(subprocess, "run", side_effect=convert))
            stack.enter_context(patch.object(optimizer, "optimize_fp16_graphs", side_effect=finalize))
            source = self.make_source(work, np.float32)
            target = Path(work) / "optimized"
            optimizer.optimize(source, RUNTIME, target)
            self.assertEqual(
                [name for name, _ in commands],
                ["convert_smolvla_fp32_to_fp16.py", "surgery_smolvla_fp16.py"],
            )
            self.assertEqual({p.name for p in target.iterdir()}, {"runtime.txt", "connector.onnx"})
            self.assertEqual(
                (target / "runtime.txt").read_text(), optimizer.trim_runtime(RUNTIME.read_text())
            )
            self.assertEqual(set(Path(work).iterdir()), {source, target})

    def test_fp16_skips_conversion(self):
        with ExitStack() as stack:
            work = stack.enter_context(TemporaryDirectory())
            stack.enter_context(patch.object(optimizer, "find_spec", return_value=None))
            convert = stack.enter_context(patch.object(subprocess, "run"))
            finalize = stack.enter_context(patch.object(optimizer, "optimize_fp16_graphs"))
            source = self.make_source(work, np.float16)
            target = Path(work) / "optimized"
            optimizer.optimize_graphs(source, target)
            finalize.assert_called_once_with(source, target)
            convert.assert_not_called()

    def test_failed_conversion_keeps_source_and_cleans_temporary_files(self):
        with TemporaryDirectory() as work:
            source = self.make_source(work, np.float32)
            target = Path(work) / "optimized"
            missing_xslim = patch.object(optimizer, "find_spec", return_value=None)
            with missing_xslim, self.assertRaisesRegex(ValueError, "requires xslim"):
                optimizer.optimize(source, RUNTIME, target)
            with ExitStack() as stack:
                stack.enter_context(patch.object(optimizer, "find_spec", return_value=True))
                stack.enter_context(
                    patch.object(subprocess, "run", side_effect=subprocess.CalledProcessError(1, "convert"))
                )
                stack.enter_context(
                    self.assertRaisesRegex(ValueError, "convert_smolvla_fp32_to_fp16.py failed")
                )
                optimizer.optimize(source, RUNTIME, target)
            self.assertEqual(list(Path(work).iterdir()), [source])
            self.assertTrue((source / "connector.onnx").is_file())

    def test_trim_keeps_final_state_and_causal_mask(self):
        seq = optimizer.PREFIX_LENGTH
        mask = np.tri(seq, dtype=bool)[None]
        graph = helper.make_graph(
            [],
            "prefix",
            [helper.make_tensor_value_info("lang_tokens", TensorProto.INT64, [1, 48])],
            [],
            initializer=[
                numpy_helper.from_array(mask, "/LessOrEqual_output_0"),
                numpy_helper.from_array(np.array([1, seq, seq + 50]), "shape"),
            ],
        )
        optimizer.trim_prefix(graph)
        self.assertEqual(graph.input[0].type.tensor_type.shape.dim[1].dim_value, 8)
        np.testing.assert_array_equal(
            numpy_helper.to_array(graph.initializer[0]), np.tri(137, dtype=bool)[None]
        )
        np.testing.assert_array_equal(numpy_helper.to_array(graph.initializer[1]), [1, 137, 187])

    def test_existing_output_and_source_protected(self):
        with TemporaryDirectory() as work:
            source = Path(work) / "source"
            source.mkdir()
            output = Path(work) / "output"
            output.mkdir()
            sentinel = output / "runtime.txt"
            sentinel.write_text("keep")
            with self.assertRaises(FileExistsError):
                optimizer.optimize(source, RUNTIME, output)
            self.assertEqual(sentinel.read_text(), "keep")
            with self.assertRaises(ValueError):
                optimizer.optimize(source, RUNTIME, source / "nested")
            self.assertFalse((source / "nested").exists())

    def test_failed_graph_does_not_publish_partial_results(self):
        def interrupt(source, staging):
            (staging / "connector.onnx").write_bytes(b"partial")
            raise ValueError("incompatible encoder")

        with TemporaryDirectory() as work, patch.object(optimizer, "optimize_graphs", side_effect=interrupt):
            root = Path(work)
            with self.assertRaisesRegex(ValueError, "incompatible encoder"):
                optimizer.optimize(root / "source", RUNTIME, root / "target")
            self.assertEqual(list(root.iterdir()), [])

    @unittest.skipUnless(
        os.getenv("SMOLVLA_FP32_DIR") or os.getenv("SMOLVLA_FP16_DIR"),
        "set SMOLVLA_FP32_DIR or SMOLVLA_FP16_DIR to the published graph set",
    )
    def test_published_models(self):
        source = Path(os.environ.get("SMOLVLA_FP32_DIR") or os.environ["SMOLVLA_FP16_DIR"])
        with TemporaryDirectory() as work:
            target = Path(work) / "optimized"
            optimizer.optimize(source, RUNTIME, target)
            self.assertEqual(
                (target / "runtime.txt").read_text(), optimizer.trim_runtime(RUNTIME.read_text())
            )
            vision = onnx.load(target / "vision_encoder.onnx").graph
            self.assertEqual(vision.input[0].type.tensor_type.shape.dim[0].dim_value, 2)
            del vision
            for name in ("prefill_lm", "denoise_step"):
                graph = onnx.load(target / f"{name}.onnx").graph
                tensors = graph.output if name == "prefill_lm" else graph.input
                caches = [v.type.tensor_type for v in tensors if v.name in ("past_keys", "past_values")]
                self.assertEqual(len(caches), 2)
                for cache in caches:
                    self.assertEqual(cache.elem_type, TensorProto.FLOAT16)
                    self.assertEqual([d.dim_value for d in cache.shape.dim], [16, 1, 137, 5, 64])
                if name == "denoise_step":
                    self.assertTrue(any("timestep" in node.input for node in graph.node))
                del graph


if __name__ == "__main__":
    unittest.main()
