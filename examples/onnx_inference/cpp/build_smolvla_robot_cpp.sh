#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: cpp/build_smolvla_robot_cpp.sh [EP]

EP:
  EP204      custom SpaceMIT ORT 2.0.4 under $SPACEMIT_ORT_DIR or ~/spacemit-ort.riscv64.2.0.4_yyx
  SYSTEM     system onnxruntime under /usr
  clean      remove build directory

Output:
  cpp/build_smolvla_robot/smolvla_robot_pipeline
EOF
}

EP="${1:-EP204}"
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="$ROOT_DIR/cpp/build_smolvla_robot"

case "$EP" in
  help|-h|--help) usage; exit 0 ;;
  clean)
    rm -rf "$BUILD_DIR"
    echo "cleaned: $BUILD_DIR"
    exit 0
    ;;
  EP204|SYSTEM) ;;
  *)
    echo "unknown EP: $EP" >&2
    usage >&2
    exit 1
    ;;
esac

# Do not accidentally pick up a legacy SDK exported for an earlier EP204 build.
ort_dir="${SPACEMIT_ORT_DIR:-}"
if [[ "$EP" == SYSTEM && "$ort_dir" == *spacemit-ort.riscv64.2.0.4_yyx* ]]; then
  ort_dir=""
fi

# Also clear a previous SDK override when switching back to the system package.
cmake -S "$ROOT_DIR/cpp/smolvla_robot" -B "$BUILD_DIR" \
  -DCMAKE_BUILD_TYPE=Release \
  -DSPACEMIT_EP:STRING="$EP" \
  -DSPACEMIT_ORT_DIR:PATH="$ort_dir"
cmake --build "$BUILD_DIR" --target smolvla_robot_pipeline -j2

echo
echo "built: $BUILD_DIR/smolvla_robot_pipeline"
