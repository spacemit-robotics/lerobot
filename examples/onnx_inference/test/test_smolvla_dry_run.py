# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Optional dry-run integration test with a simulated SO-101 serial bus.

Set SMOLVLA_TEST_CAMERAS to the top and wrist indices (e.g. "11,9") to enable.
Requires the K3 graph bundle and a built pipeline. No arm or calibration is needed.
"""

import os
import select
import signal
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models/onnx/smolvla-k3"
BINARY = Path(os.getenv("SMOLVLA_TEST_BINARY", ROOT / "cpp/build_smolvla_robot/smolvla_robot_pipeline"))


def calibration(names):
    for i, name in enumerate(names, 1):
        mode = "RANGE_0_100" if name == "gripper" else "DEGREES"
        yield f"calib {name} id {i} drive_mode 0 range_min 0 range_max 4095 norm_mode {mode}"


@unittest.skipUnless(BINARY.is_file(), "build the C++ runner to test argument and calibration checks")
class TestPreflight(unittest.TestCase):
    def test_missing_value_does_not_consume_dry_run(self):
        result = subprocess.run(
            [str(BINARY), "--model-dir", "/nonexistent", "--ep-affinity", "--dry-run", "--cpu"],
            capture_output=True,
            text=True,
            timeout=10,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("--ep-affinity requires a value", result.stderr)

    def test_invalid_metadata_rejected_before_loading_graphs(self):
        template = (ROOT / "tools/smolvla_native/so101_green_cube.txt").read_text()
        names = next(s.split()[1:] for s in template.splitlines() if s.startswith("motor_order "))
        rows = list(calibration(names))
        valid = template + "\n" + "\n".join(rows) + "\n"
        cases = [
            (valid + rows[0], "duplicate calibration"),
            (valid.replace("id 6", "id 5"), "invalid SO-101 calibration"),
            (valid.replace("drive_mode 0", "drive_mode 2"), "invalid SO-101 calibration"),
            (valid.replace("range_max 4095", "range_max 0"), "invalid SO-101 calibration"),
            (valid.replace("range_min 0", "range_min -1"), "invalid SO-101 calibration"),
            (valid.replace("range_max 4095", "range_max 4096"), "invalid SO-101 calibration"),
            (valid.replace("RANGE_0_100", "DEGREES"), "invalid SO-101 calibration"),
            (valid.replace("drive_mode 0", ""), "incomplete or duplicate calibration"),
            (valid.replace("action_dim 6", "action_dim 5"), "action dimensions"),
            (valid.replace("n_action_steps 50", "n_action_steps 0"), "metadata is incomplete"),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            runtime = Path(tmp) / "runtime.txt"
            for text, message in cases:
                with self.subTest(message=message):
                    runtime.write_text(text)
                    result = subprocess.run(
                        [str(BINARY), "--dry-run", "--cpu", "--model-dir", tmp, "--runtime", str(runtime)],
                        capture_output=True,
                        text=True,
                        timeout=10,
                    )
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn(message, result.stderr)


@unittest.skipUnless(os.getenv("SMOLVLA_TEST_CAMERAS"), "set SMOLVLA_TEST_CAMERAS to enable camera tests")
class TestReadOnlyBus(unittest.TestCase):
    def run_case(self, case):
        top, wrist = map(int, os.environ["SMOLVLA_TEST_CAMERAS"].split(","))
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        cmd = [
            str(BINARY),
            "--dry-run",
            "--max-iters",
            "1",
            "--model-dir",
            str(MODEL),
            "--port",
            os.ttyname(slave),
            "--camera",
            f"top={top}",
            "--camera",
            f"wrist={wrist}",
        ]
        if os.getenv("SMOLVLA_TEST_CPU") == "1":
            cmd.append("--cpu")
        else:
            cmd.append("--global-ep-pool")
        if case == "no-motors":
            cmd.append("--no-motors")
        lines = [s for s in (MODEL / "runtime.txt").read_text().splitlines() if not s.startswith("calib ")]
        names = next(s.split()[1:] for s in lines if s.startswith("motor_order "))
        if case != "no-calibration":
            lines.extend(calibration(names))
        if case == "nonfinite":
            for key in ("action_mean", "action_std"):
                lines = [key + " 3.4e38" * 6 if s.startswith(key + " ") else s for s in lines]
        with tempfile.NamedTemporaryFile(mode="w") as runtime, tempfile.TemporaryFile() as log:
            runtime.write("\n".join(lines) + "\n")
            runtime.flush()
            cmd.extend(["--runtime", runtime.name])
            with subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT) as process:
                try:
                    seen = self.emulate(master, process, case)
                finally:
                    if process.poll() is None:
                        process.kill()
            log.seek(0)
            output = log.read().decode(errors="replace")
        expected = case in {"valid", "no-motors"}
        self.assertEqual(process.returncode == 0, expected, output)
        self.assertEqual("[iter " in output, expected, output)
        if case in {"no-motors", "no-calibration"}:
            self.assertEqual(seen, [])
        elif case == "interrupt":
            self.assertEqual(process.returncode, 130, output)
            self.assertNotIn("[robot] done", output)
        elif case in {"valid", "nonfinite"}:
            self.assertEqual(seen, list(range(1, 7)))
            if case == "nonfinite":
                self.assertIn("non-finite action chunk", output)
        else:
            self.assertEqual(seen[-1], 3)
            self.assertIn("SO-101 position for elbow_flex", output)

    def emulate(self, master, process, case):
        seen = []
        pending = b""
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline:
            if not select.select([master], [], [], 0.1)[0]:
                if process.poll() is not None:
                    self.assertFalse(pending, "truncated servo request")
                    return seen
                continue
            pending += os.read(master, 1024)
            while len(pending) >= 8:
                request, pending = pending[:8], pending[8:]
                self.assertEqual(request[:2], b"\xff\xff")
                self.assertEqual(
                    request[3:7], bytes([4, 2, 56, 2]), f"unexpected servo command {request.hex()}"
                )
                self.assertEqual(sum(request[2:]) % 256, 255)
                motor = request[2]
                seen.append(motor)
                if motor == 3 and case == "timeout":
                    continue
                if motor == 6 and case == "interrupt":
                    process.send_signal(signal.SIGINT)
                raw = 4096 if motor == 3 and case == "invalid" else 2048 + motor
                body = bytes([motor, 4, 0, raw & 255, raw >> 8])
                os.write(master, b"\xff\xff" + body + bytes([~sum(body) & 255]))
        self.fail("dry-run timeout")

    def test_dry_run(self):
        for case in ("valid", "timeout", "invalid", "no-motors", "no-calibration", "nonfinite", "interrupt"):
            with self.subTest(case=case):
                self.run_case(case)


if __name__ == "__main__":
    unittest.main()
