#!/usr/bin/env bash
# Exercise argument and backend selection without loading ORT or opening devices.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
build="$tmp/cpp/build_smolvla_robot"
legacy="$tmp/spacemit-ort.riscv64.2.0.4_yyx"
mkdir -p "$build" "$legacy/lib" "$tmp/custom sdk/lib" "$tmp/bin"
cp "$root/cpp/run_smolvla_robot_pipeline.sh" "$tmp/cpp/"
printf '#!/bin/sh\nexit 0\n' > "$tmp/bin/spacemit-tcm-smi"
cat > "$build/smolvla_robot_pipeline" <<'EOF'
#!/usr/bin/env bash
printf 'cwd=%s\nort=%s\nlibs=%s\nlegacy=%s\nskip=%s\n' "$PWD" "${SPACEMIT_ORT_DIR:-}" \
  "${LD_LIBRARY_PATH:-}" "${SPACEMIT_EP_PWCONV_INT8_USE:-}" "${SMOLVLA_SKIP_EP_ENV_DEFAULTS:-}"
printf '%s\n' "$@"
EOF
chmod +x "$build/smolvla_robot_pipeline" "$tmp/bin/spacemit-tcm-smi"
runner=(env -i "HOME=$tmp" "PATH=$tmp/bin:/usr/bin:/bin")
script="$tmp/cpp/run_smolvla_robot_pipeline.sh"

expect_line() {
  grep -Fxq -- "$1" <<< "$result" || { echo "missing: $1" >&2; exit 1; }
}

reject_line() {
  if grep -Fxq -- "$1" <<< "$result"; then
    echo "unexpected: $1" >&2
    exit 1
  fi
}

# A pre-existing build without metadata keeps the original defaults.
result="$("${runner[@]}" bash "$script")"
for item in "cwd=$tmp" "ort=$legacy" legacy=1 skip=1 --per-camera-vision \
  models/onnx/smolvla-fp16-surgeried models/onnx/smolvla_runtime.txt top=15 wrist=13; do
  expect_line "$item"
done
result="$("${runner[@]}" PER_CAMERA_VISION=0 DRY_RUN=1 bash "$script" \
  --model-dir "my model" --runtime=other.txt --camera eye=2 --spacemit-ort-dir "$tmp/custom sdk" --warmup-only)"
for item in "my model" other.txt eye=2 --dry-run --no-motors --warmup-only "ort=$tmp/custom sdk"; do
  expect_line "$item"
done
reject_line --per-camera-vision
reject_line top=15

printf 'SPACEMIT_EP:STRING=SYSTEM\nSPACEMIT_ORT_DIR:PATH=\n' > "$build/CMakeCache.txt"
for option in --spacemit-ort-dir --ep-affinity --model-dir --port --camera --runtime; do
  for flag in --dry-run --offline --no-motors; do
    if "${runner[@]}" bash "$script" --k3-optimized "$option" "$flag" > /dev/null 2>&1; then
      echo "$option consumed $flag" >&2
      exit 1
    fi
  done
done
if "${runner[@]}" bash "$script" --spacemit-ort-dir=--dry-run > /dev/null 2>&1; then
  echo "accepted a mode flag as the SDK directory" >&2
  exit 1
fi
result="$("${runner[@]}" bash "$script" --k3-optimized --ep-affinity= --dry-run --max-iters 1)"
expect_line --dry-run
reject_line --no-motors
result="$("${runner[@]}" bash "$script" --k3-optimized --warmup 0 --replay "recording data.bin")"
for item in ort= libs= legacy= skip=1 models/onnx/smolvla-k3 models/onnx/smolvla-k3/runtime.txt \
  --warmup 0 --replay "recording data.bin"; do
  expect_line "$item"
done
reject_line --k3-optimized
reject_line --per-camera-vision
result="$("${runner[@]}" "SPACEMIT_ORT_DIR=$legacy" "LD_LIBRARY_PATH=$legacy/lib:$tmp/keep:$legacy" \
  SPACEMIT_EP_PWCONV_INT8_USE=1 bash "$script" --k3-optimized --offline --max-iters 2)"
for item in ort= legacy= "libs=$tmp/keep" --offline --max-iters 2; do
  expect_line "$item"
done
result="$("${runner[@]}" bash "$script" --model-dir=custom --k3-optimized)"
expect_line custom/runtime.txt
result="$("${runner[@]}" bash "$script" --k3-optimized --runtime "custom runtime" --model-dir=custom)"
expect_line "custom runtime"
reject_line custom/runtime.txt
result="$("${runner[@]}" bash "$script" --warmup-only)"
expect_line --per-camera-vision
expect_line models/onnx/smolvla-fp16-surgeried
expect_line ort=
expect_line legacy=

if "${runner[@]}" bash "$script" --per-camera-vision --k3-optimized > /dev/null 2>&1; then
  echo "batched model accepted --per-camera-vision" >&2
  exit 1
fi
printf 'SPACEMIT_EP:STRING=EP204\nSPACEMIT_ORT_DIR:PATH=%s\n' "$tmp/custom sdk" > "$build/CMakeCache.txt"
result="$("${runner[@]}" bash "$script" --warmup-only)"
expect_line "ort=$tmp/custom sdk"
expect_line legacy=1
if "${runner[@]}" bash "$script" --k3-optimized > /dev/null 2>&1; then
  echo "batched model accepted EP204" >&2
  exit 1
fi
