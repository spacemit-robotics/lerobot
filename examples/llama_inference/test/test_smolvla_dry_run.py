# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Check mode isolation and audit every byte sent by the K3 program on a pseudo-terminal."""

import json
import os
import select
import shutil
import signal
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "cpp/run_smolvla_robot_pipeline.sh"
BUILT = (ROOT / "cpp/build/smolvla_robot_pipeline").is_file()
CAMERAS = os.getenv("SMOLVLA_TEST_CAMERAS")
PREVIEW = os.getenv("SMOLVLA_TEST_PREVIEW")
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def calibration():
    return {
        name: {"id": n, "drive_mode": 0, "range_min": 0, "range_max": 4095} for n, name in enumerate(NAMES, 1)
    }


def packet(payload):
    return b"\xff\xff" + payload + bytes([~sum(payload) & 255])


def observe(master, process, respond):
    """Allow only STS3215 READ position requests. Drain the PTY even after process exit."""
    pending = b""
    seen = []
    deadline = time.monotonic() + 90
    while time.monotonic() < deadline:
        if not select.select([master], [], [], 0.05)[0]:
            if process.poll() is None:
                continue
            if pending:
                raise AssertionError(f"truncated request {pending.hex()}")
            return seen
        pending += os.read(master, 4096)
        while len(pending) >= 8:
            request, pending = pending[:8], pending[8:]
            motor = request[2]
            if not 1 <= motor <= 6 or request != packet(bytes([motor, 4, 2, 56, 2])):
                raise AssertionError(f"forbidden servo request {request.hex()}")
            seen.append(motor)
            reply = respond(motor)
            if reply:
                os.write(master, reply)
    raise TimeoutError("serial monitor timeout")


@unittest.skipUnless(BUILT, "K3 runner required")
class Preflight(unittest.TestCase):
    def test_conflicting_modes(self):
        for args in (
            ["--execute", "--dry-run"],
            ["--offline", "--execute"],
            ["--port", "--dry-run"],
            ["--execute", "--preview-pair", "/nonexistent"],
            ["--dry-run", "--camera", "top=1", "--camera", "wrist=1"],
            ["--dry-run", "--camera", "top=1", "--camera", "top=2"],
            ["--dry-run", "--replay", "sample"],
            ["--dry-run", "--camera", "top=1", "--preview-pair", "pair"],
            ["--dry-run", "--calibration", "a.json", "--preview-pair", "pair", "--dump-actions"],
            ["--max-iters", "2147483648"],
            ["--n-action-steps", "51"],
            ["--n-action-steps", "0"],
        ):
            with self.subTest(args=args):
                result = subprocess.run([RUN, *args], capture_output=True, text=True, timeout=10)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("Error:", result.stderr)
                self.assertNotIn("load_ms=", result.stdout)

    def test_replay_rejects_overflow_and_bad_reference(self):
        # Copy only the sample. All test invocations stay in offline mode.
        with tempfile.TemporaryDirectory() as tmp:
            replay = Path(tmp) / "replay"
            shutil.copytree(ROOT / "models/smolvla-k3/sample", replay)
            path = replay / "observation.json"
            original = path.read_text()
            data = json.loads(original)
            data["state"]["state"][0] = 1e100
            path.write_text(json.dumps(data))
            command = [RUN, "--offline", "--replay", replay, "--warmup", "0"]
            result = subprocess.run(command, capture_output=True, text=True, timeout=30)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("state outside FP32 range", result.stderr)
            self.assertNotIn("[offline ", result.stdout)

            path.write_text(original)
            reference = replay / "reference.f32"
            bad = bytearray(reference.read_bytes())
            bad[-1] ^= 1
            reference.write_bytes(bad)
            result = subprocess.run(command, capture_output=True, text=True, timeout=30)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("actions differ from reference.f32", result.stderr)
            self.assertNotIn("reference=PASS", result.stdout)

    def test_invalid_calibrations(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "arm.json"
            for field, value in (
                ("id", 2),
                ("range_min", -1),
                ("range_max", 0),
                ("drive_mode", 2),
                ("id", "1"),
            ):
                data = calibration()
                data[NAMES[0]][field] = value
                path.write_text(json.dumps(data))
                result = subprocess.run(
                    [
                        RUN,
                        "--dry-run",
                        "--calibration",
                        path,
                        "--camera",
                        "top=11",
                        "--camera",
                        "wrist=9",
                    ],
                    capture_output=True,
                    text=True,
                    timeout=10,
                )
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("calibration", result.stderr)
                self.assertNotIn("load_ms=", result.stdout)


@unittest.skipUnless(BUILT and (CAMERAS or PREVIEW), "set SMOLVLA_TEST_CAMERAS or SMOLVLA_TEST_PREVIEW on K3")
class ReadOnlyBus(unittest.TestCase):
    def run_case(self, case):
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        with tempfile.TemporaryDirectory() as tmp, tempfile.TemporaryFile() as log:
            path = Path(tmp) / "arm.json"
            path.write_text(json.dumps(calibration()))
            cmd = [
                RUN,
                "--dry-run",
                "--calibration",
                path,
                "--port",
                os.ttyname(slave),
                "--max-iters",
                "3",
            ]
            cmd.extend(["--n-action-steps", "2", "--print-actions"])
            if PREVIEW:
                cmd.extend(["--preview-pair", PREVIEW])
            else:
                top, wrist = CAMERAS.split(",")
                cmd.extend(["--camera", f"top={top}", "--camera", f"wrist={wrist}"])
            if case == "every":
                cmd.append("--infer-every-tick")
            with subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT) as proc:

                def respond(motor):
                    if case == "timeout" and motor == 3:
                        return None
                    if case == "interrupt" and motor == 6:
                        proc.send_signal(signal.SIGINT)
                    raw = 4096 if case == "invalid" and motor == 3 else 2048 + motor
                    return packet(bytes([motor, 4, 0, raw & 255, raw >> 8]))

                try:
                    seen = observe(master, proc, respond)
                finally:
                    if proc.poll() is None:
                        proc.kill()
            log.seek(0)
            output = log.read().decode(errors="replace")
        tail = output[-2000:]
        if case in ("queue", "every"):
            self.assertEqual(proc.returncode, 0, tail)
            self.assertEqual(seen, list(range(1, 7)) * 3)
            self.assertEqual(output.count("target_ticks=["), 3)
            self.assertEqual(output.count("first_step_delta=["), 3 if case == "every" else 2)
            self.assertIn(f"ticks=3 predictions={3 if case == 'every' else 2} commands=0", output)
        elif case == "interrupt":
            self.assertEqual(proc.returncode, 130, tail)
        else:
            self.assertNotEqual(proc.returncode, 0)
            self.assertEqual(seen[-1:], [3], tail)
            self.assertNotIn("[live ", output)

    def test_read_only(self):
        for case in ("queue", "every", "invalid", "timeout", "interrupt"):
            with self.subTest(case=case):
                self.run_case(case)


if __name__ == "__main__":
    unittest.main()
