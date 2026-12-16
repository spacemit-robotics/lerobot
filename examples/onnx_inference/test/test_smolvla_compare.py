# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Check input parity between the original and optimized SmolVLA pipelines."""

import io
import sys
import unittest
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

HAS_ORT = find_spec("onnxruntime") is not None
if HAS_ORT:
    import numpy as np

    with patch.object(sys, "path", [str(Path(__file__).resolve().parents[1] / "tools"), *sys.path]):
        import compare_smolvla_onnx as compare


@unittest.skipUnless(HAS_ORT, "host-side comparison requires onnxruntime")
class ComparisonTest(unittest.TestCase):
    def test_nonpositive_steps_fail_before_loading_models(self):
        argv = ["compare", "--fp32-dir", "ref", "--fp16-dir", "candidate", "--denoise-steps"]
        for steps in ("0", "-1"):
            with self.subTest(steps=steps), patch.object(sys, "argv", [*argv, steps]), patch(
                "sys.stderr", new_callable=io.StringIO
            ) as errors, self.assertRaises(SystemExit) as exc:
                compare.parse_args()
            self.assertEqual(exc.exception.code, 2)
            self.assertIn("--denoise-steps must be positive", errors.getvalue())

    def test_padded_reference_has_same_active_tokens(self):
        with TemporaryDirectory() as tmp:
            runtime = Path(tmp) / "runtime.txt"
            runtime.write_text("lang_tokens 1 2 3 4 5 6 7 8\nlang_masks 1 1 1 1 1 1 1 1\n")
            ref, candidate = compare._comparison_prompts(np.random.default_rng(0), 48, 8, runtime)
            self.assertEqual(ref[0].shape, (1, 48))
            self.assertEqual(candidate[0].shape, (1, 8))
            np.testing.assert_array_equal(ref[0][:, :8], candidate[0])
            np.testing.assert_array_equal(ref[1][:, :8], candidate[1])
            np.testing.assert_array_equal(ref[1][:, 8:], 0)
            with self.assertRaisesRegex(ValueError, "active prompt tokens"):
                compare._comparison_prompts(np.random.default_rng(0), 48, 7, runtime)

    def test_original_models_keep_seeded_random_prompt(self):
        ref, candidate = compare._comparison_prompts(np.random.default_rng(1), 48, 48, Path("unused"))
        expected = np.random.default_rng(1).integers(0, 1000, size=(1, 48), dtype=np.int64)
        for tokens, mask in [ref, candidate]:
            np.testing.assert_array_equal(tokens, expected)
            np.testing.assert_array_equal(mask, 1)

    def test_camera_order_is_preserved_across_batch_layouts(self):
        images = np.arange(12, dtype=np.float32).reshape(1, 2, 3, 1, 2)
        for batch, calls in [("dynamic", 2), (1, 2), (2, 1)]:
            with self.subTest(batch=batch):
                vision, connector = Mock(), Mock()
                for session in [vision, connector]:
                    session.get_inputs.return_value = [
                        SimpleNamespace(name="x", type="tensor(float)", shape=[batch])
                    ]
                    session.run.side_effect = lambda _, feed: [feed["x"].reshape(len(feed["x"]), 3, 2)]
                output = compare._image_embeddings(vision, connector, images)
                np.testing.assert_array_equal(output, images.reshape(1, 6, 2))
                self.assertEqual(vision.run.call_count, calls)
                self.assertEqual(connector.run.call_count, calls)
                if batch == 2:
                    with self.assertRaisesRegex(ValueError, "expects 2 cameras"):
                        compare._image_embeddings(vision, connector, images[:, :1])


if __name__ == "__main__":
    unittest.main()
