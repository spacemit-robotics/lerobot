#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
module_root="$(cd "$script_dir/.." && pwd)"
artifact_dir="${SROBOTIS_TEST_ARTIFACT_DIR:-${SROBOTIS_OUTPUT_ROOT:-$PWD/output}/test-artifacts/components/thirdparty/lerobot/examples/onnx_inference/${SROBOTIS_TEST_NAME:-smolvla-k3-performance}}"
log_dir="$artifact_dir/logs"
log_file="$log_dir/smolvla_k3_performance.log"
summary_file="$log_dir/smolvla_k3_performance_summary.txt"
iters="${SMOLVLA_PERF_ITERS:-3}"
warmup="${SMOLVLA_PERF_WARMUP:-1}"
max_avg_ms="${SMOLVLA_PERF_MAX_AVG_MS:-1600}"
case "${1:-}" in
    --k3-optimized|"") ;;
    *) echo "usage: $0 [--k3-optimized]" >&2; exit 2 ;;
esac

mkdir -p "$log_dir"
export SMOLVLA_MODEL_CACHE="${SMOLVLA_MODEL_CACHE:-/tmp/smolvla_models}"
# Benchmark the verified archive, independent of the operator's model and calibration.
work_dir="$(mktemp -d)"
trap 'rm -rf -- "$work_dir"' EXIT
model_dir="$work_dir/smolvla-k3"

parse_average() {
    python3 - "$log_file" "$summary_file" "$max_avg_ms" "$warmup" <<'PY'
from __future__ import annotations

import re
import sys
from pathlib import Path

log_path = Path(sys.argv[1])
summary_path = Path(sys.argv[2])
max_avg_ms = float(sys.argv[3])
warmup = int(sys.argv[4])
text = log_path.read_text(encoding="utf-8", errors="replace")
samples = [
    float(m.group(1))
    for m in re.finditer(r"\[(?:iter|warmup)\s+\d+\]\s+infer=([0-9.]+)\s+ms", text)
]
if not samples:
    print("[error] no infer samples found", file=sys.stderr)
    raise SystemExit(1)
if len(samples) <= warmup:
    print(f"[error] only {len(samples)} infer samples found; warmup={warmup}", file=sys.stderr)
    raise SystemExit(1)
samples = samples[warmup:]
avg = sum(samples) / len(samples)
summary = (
    f"samples={len(samples)}\n"
    f"avg_ms={avg:.3f}\n"
    f"min_ms={min(samples):.3f}\n"
    f"max_ms={max(samples):.3f}\n"
    f"threshold_ms={max_avg_ms:.3f}\n"
)
summary_path.write_text(summary, encoding="utf-8")
print(summary, end="")
if avg > max_avg_ms:
    print(f"[error] avg_ms {avg:.3f} exceeds threshold {max_avg_ms:.3f}", file=sys.stderr)
    raise SystemExit(1)
PY
}

run_benchmark() {
    echo "[info] module_root=$module_root"
    echo "[info] artifact_dir=$artifact_dir"
    echo "[info] SMOLVLA_PERF_ITERS=$iters"
    echo "[info] SMOLVLA_PERF_WARMUP=$warmup"
    echo "[info] SMOLVLA_PERF_MAX_AVG_MS=$max_avg_ms"
    echo "[info] benchmark_mode=synthetic-inputs"

    cd "$module_root"
    unset SPACEMIT_ORT_DIR PER_CAMERA_VISION per_camera_vision EP_AFFINITY
    python3 tools/prepare_smolvla_k3.py --published --output-dir "$model_dir"
    cpp/build_smolvla_robot_cpp.sh SYSTEM
    cpp/run_smolvla_robot_pipeline.sh --k3-optimized --offline \
        --model-dir "$model_dir" --runtime "$model_dir/runtime.txt" \
        --ep-threads 8 --denoise-steps 10 \
        --warmup "$warmup" --max-iters "$iters"
}

run_benchmark 2>&1 | tee "$log_file"
parse_average 2>&1 | tee -a "$log_file"
echo "PERF_OK" | tee -a "$log_file"

grep -q "PERF_OK" "$log_file"
