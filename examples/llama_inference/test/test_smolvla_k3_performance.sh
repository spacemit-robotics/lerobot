#!/usr/bin/env bash
# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
# Check IME2 execution and measure twelve offline predictions.

set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
readonly LOG_DIR="${SROBOTIS_TEST_ARTIFACT_DIR:-$PWD/output}/logs"
mkdir -p "$LOG_DIR"
if [[ -n "${SMOLVLA_BUNDLE:-}" ]]; then
    python3 tools/prepare_smolvla_k3.py --bundle "$SMOLVLA_BUNDLE"
fi
bash cpp/build_smolvla_robot_cpp.sh > "$LOG_DIR/build.log" 2>&1 || {
    tail -n 30 "$LOG_DIR/build.log"
    exit 1
}
readonly LOG_FILE="$LOG_DIR/offline.log"
cpp/run_smolvla_robot_pipeline.sh --offline --warmup 4 --max-iters 12 > "$LOG_FILE" 2>&1 || {
    tail -n 20 "$LOG_FILE"
    exit 1
}
python3 - "$LOG_FILE" <<'PY' | tee "$LOG_DIR/summary.txt"
import re
import statistics
import sys
from pathlib import Path

log = Path(sys.argv[1]).read_text(errors="replace")
matches = re.findall(r"^\[offline \d+\] infer_ms=([0-9.]+) shape=50x6 reference=PASS$", log, re.M)
if len(matches) != 12 or "use_ime2=1" not in log:
    raise SystemExit("missing IME2 or reference results")
times = [float(t) for t in matches]
print(f"n={len(times)} mean_ms={statistics.mean(times):.3f} min_ms={min(times):.3f} max_ms={max(times):.3f}")
print("PERF_OK")
PY
