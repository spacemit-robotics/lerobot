#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage:
  cpp/run_smolvla_robot_pipeline.sh [--k3-optimized] [pipeline options]

  --k3-optimized  Use the SYSTEM build with batched vision, models/onnx/smolvla-k3
                  and runtime.txt inside that directory.
  --offline       Run synthetic inputs without cameras or motors.
  --replay FILE   Run recorded inputs offline. By default, use every record.
  --dump-actions  Print all actions in each offline output chunk.
  --velocity-correction  Apply velocity correction for offline 2/3/5-step runs.
  --dry-run       Read devices without sending predicted actions.

Default configuration:
  --model-dir models/onnx/smolvla-fp16-surgeried
  --runtime models/onnx/smolvla_runtime.txt
  --port /dev/ttyACM0
  --camera top=15 --camera wrist=13
  --use-spacemit-ep --ep-threads 8 --ep-affinity "8;9;10;11;12;13;14;15"
  --denoise-steps 10 --episode-time 60 --print-actions --global-ep-pool
  --spacemit-ort-dir DIR  Override the SDK selected at build time

Camera mapping examples:
  --camera top=15 --camera wrist=13
  --camera camera1=15 --camera camera2=13 --camera camera3=5

Examples:
  cpp/run_smolvla_robot_pipeline.sh --k3-optimized --offline --max-iters 3
  cpp/run_smolvla_robot_pipeline.sh --k3-optimized --replay models/replay.bin --seed 42
  cpp/run_smolvla_robot_pipeline.sh --camera top=3 --camera wrist=1 --dry-run --max-iters 1
  cpp/run_smolvla_robot_pipeline.sh --camera camera1=3 --camera camera2=1 --camera camera3=5 --dry-run --max-iters 1
  cpp/run_smolvla_robot_pipeline.sh --dry-run --no-motors --max-iters 1
EOF
}

# Never consume a mode flag such as --dry-run or --offline as another option's value.
require_option_value() {
  if [[ "${2-}" == --* || $# -lt 2 || ( -z "${2-}" && "$1" != --ep-affinity ) ]]; then
    echo "$1 requires a value" >&2
    exit 1
  fi
}

optimized=0
model_dir_arg="${MODEL_DIR:-}"
runtime_arg="${RUNTIME:-}"
per_camera_arg="${per_camera_vision:-${PER_CAMERA_VISION:-}}"
port_arg="${PORT:-/dev/ttyACM0}"
spacemit_ort_dir_arg=""
ep_threads_arg="${EP_THREADS:-8}"
ep_affinity_arg="${EP_AFFINITY:-8;9;10;11;12;13;14;15}"
denoise_steps_arg="${DENOISE_STEPS:-10}"
episode_time_arg="${EPISODE_TIME:-60}"
n_action_steps_arg="${N_ACTION_STEPS:-}"
warmup_arg="${WARMUP:-}"
camera_arg="${camera:-${CAMERA:-}}"
camera_specs=()
passthrough_args=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --k3-optimized)
      optimized=1
      shift
      ;;
    --per-camera-vision)
      per_camera_arg=1
      shift
      ;;
    --model-dir)
      require_option_value "$@"
      model_dir_arg="$2"
      shift 2
      ;;
    --model-dir=*)
      require_option_value "${1%%=*}" "${1#*=}"
      model_dir_arg="${1#--model-dir=}"
      shift
      ;;
    --runtime)
      require_option_value "$@"
      runtime_arg="$2"
      shift 2
      ;;
    --runtime=*)
      require_option_value "${1%%=*}" "${1#*=}"
      runtime_arg="${1#--runtime=}"
      shift
      ;;
    --port)
      require_option_value "$@"
      port_arg="$2"
      shift 2
      ;;
    --port=*)
      require_option_value "${1%%=*}" "${1#*=}"
      port_arg="${1#--port=}"
      shift
      ;;
    --spacemit-ort-dir)
      require_option_value "$@"
      spacemit_ort_dir_arg="$2"
      shift 2
      ;;
    --spacemit-ort-dir=*)
      require_option_value "${1%%=*}" "${1#*=}"
      spacemit_ort_dir_arg="${1#--spacemit-ort-dir=}"
      shift
      ;;
    --ep-threads)
      require_option_value "$@"
      ep_threads_arg="$2"
      shift 2
      ;;
    --ep-threads=*)
      require_option_value "${1%%=*}" "${1#*=}"
      ep_threads_arg="${1#--ep-threads=}"
      shift
      ;;
    --ep-affinity)
      require_option_value "$@"
      ep_affinity_arg="$2"
      shift 2
      ;;
    --ep-affinity=*)
      require_option_value "${1%%=*}" "${1#*=}"
      ep_affinity_arg="${1#--ep-affinity=}"
      shift
      ;;
    --denoise-steps)
      require_option_value "$@"
      denoise_steps_arg="$2"
      shift 2
      ;;
    --denoise-steps=*)
      require_option_value "${1%%=*}" "${1#*=}"
      denoise_steps_arg="${1#--denoise-steps=}"
      shift
      ;;
    --episode-time)
      require_option_value "$@"
      episode_time_arg="$2"
      shift 2
      ;;
    --episode-time=*)
      require_option_value "${1%%=*}" "${1#*=}"
      episode_time_arg="${1#--episode-time=}"
      shift
      ;;
    --n-action-steps)
      require_option_value "$@"
      n_action_steps_arg="$2"
      shift 2
      ;;
    --n-action-steps=*)
      require_option_value "${1%%=*}" "${1#*=}"
      n_action_steps_arg="${1#--n-action-steps=}"
      shift
      ;;
    --warmup)
      require_option_value "$@"
      warmup_arg="$2"
      shift 2
      ;;
    --warmup=*)
      require_option_value "${1%%=*}" "${1#*=}"
      warmup_arg="${1#--warmup=}"
      shift
      ;;
    --camera)
      require_option_value "$@"
      camera_specs+=("$2")
      shift 2
      ;;
    --camera=*)
      require_option_value "${1%%=*}" "${1#*=}"
      camera_specs+=("${1#--camera=}")
      shift
      ;;
    *)
      passthrough_args+=("$1")
      shift
      ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BIN="$SCRIPT_DIR/build_smolvla_robot/smolvla_robot_pipeline"
cache="$SCRIPT_DIR/build_smolvla_robot/CMakeCache.txt"

if [[ "$optimized" == 1 ]]; then
  model_dir_arg="${model_dir_arg:-models/onnx/smolvla-k3}"
  runtime_arg="${runtime_arg:-$model_dir_arg/runtime.txt}"
  if [[ "$per_camera_arg" == 1 ]]; then
    echo "--k3-optimized requires batched vision, remove --per-camera-vision or PER_CAMERA_VISION=1" >&2
    exit 1
  fi
  per_camera_arg=0
  backend=SYSTEM
else
  model_dir_arg="${model_dir_arg:-models/onnx/smolvla-fp16-surgeried}"
  runtime_arg="${runtime_arg:-models/onnx/smolvla_runtime.txt}"
  per_camera_arg="${per_camera_arg:-1}"
  backend=EP204
fi

if [[ ! -x "$BIN" ]]; then
  echo "binary not found: $BIN" >&2
  echo "run: cpp/build_smolvla_robot_cpp.sh $backend" >&2
  exit 1
fi

# Match the linked runtime, including builds using a custom SDK.
build_ort_dir=""
if [[ -r "$cache" ]]; then
  build_ep="$(sed -n 's/^SPACEMIT_EP:[^=]*=//p' "$cache")"
  backend="${build_ep:-$backend}"
  build_ort_dir="$(sed -n 's/^SPACEMIT_ORT_DIR:[^=]*=//p' "$cache")"
fi
if [[ "$optimized" == 1 && "$backend" != SYSTEM ]]; then
  echo "--k3-optimized requires cpp/build_smolvla_robot_cpp.sh SYSTEM" >&2
  exit 1
fi
if [[ "$backend" == EP204 ]]; then
  build_ort_dir="${SPACEMIT_ORT_DIR:-${build_ort_dir:-$HOME/spacemit-ort.riscv64.2.0.4_yyx}}"
else
  unset SPACEMIT_ORT_DIR
  # Preserve unrelated library search paths, but do not preload the old EP.
  if [[ "${LD_LIBRARY_PATH:-}" == *spacemit-ort.riscv64.2.0.4_yyx* ]]; then
    IFS=: read -r -a paths <<< "$LD_LIBRARY_PATH"
    unset LD_LIBRARY_PATH
    for path in "${paths[@]}"; do
      if [[ -n "$path" && "$path" != *spacemit-ort.riscv64.2.0.4_yyx* ]]; then
        export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$path"
      fi
    done
  fi
fi
spacemit_ort_dir_arg="${spacemit_ort_dir_arg:-$build_ort_dir}"
if [[ "$optimized" == 1 && "$spacemit_ort_dir_arg" == *spacemit-ort.riscv64.2.0.4_yyx* ]]; then
  echo "--k3-optimized cannot use the EP204 SDK" >&2
  exit 1
fi
if [[ -n "$spacemit_ort_dir_arg" ]]; then
  export SPACEMIT_ORT_DIR="$spacemit_ort_dir_arg"
  if [[ -d "$SPACEMIT_ORT_DIR/lib" ]]; then
    export LD_LIBRARY_PATH="$SPACEMIT_ORT_DIR/lib:$SPACEMIT_ORT_DIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  fi
fi

# Only the legacy EP needs operator overrides.
export SMOLVLA_SKIP_EP_ENV_DEFAULTS=1
legacy_ep_settings=(
  SPACEMIT_EP_PWCONV_INT8_USE=1
  SPACEMIT_EP_CONVTRANSPOSE_4X4_FP16_USE=1
  SPACEMIT_EP_CONVTRANSPOSE_4X4_FP16_LOG=1
  SPACEMIT_EP_CONVTRANSPOSE_3X3_FP16_USE=1
  ORT_CPU_EP_DIV_FP32_RVV_USE=1
  SPACEMIT_EP_CONCAT_FP16_RVV_USE=1
  SPACEMIT_EP_GATHER_FP16_RVV_USE=1
  SPACEMIT_EP_MUL_FP16_RVV_USE=1
  SPACEMIT_EP_ERF_FP16_RVV_USE=1
  SPACEMIT_EP_SIN_FP16_RVV_USE=1
  SPACEMIT_EP_COS_FP16_RVV_USE=1
  SPACEMIT_EP_WHERE_FP16_USE=1
  SPACEMIT_EP_POW_FP16_RVV_USE=0
  SPACEMIT_EP_REDUCEMEAN_FP16_RVV_USE=1
  SPACEMIT_EP_SOFTMAX_FP16_USE=0
  SPACEMIT_EP_CONV3D_RVV_USE=1
  SPACEMIT_EP_REDUCESUM_FP32_USE=1
  SPACEMIT_EP_SEPDWCONV_USE=1
  SPACEMIT_EP_DWCONV_3X3_FP32_USE=1
  SPACEMIT_EP_DWCONV_3X3_S2_FP32_USE=1
  SPACEMIT_EP_ADD_QDQ_RVV_USE=1
  SPACEMIT_EP_REDUCEMEAN_QDQ_RVV_USE=1
  SPACEMIT_EP_SOFTMAX_QDQ_INT8_USE=1
  SPACEMIT_EP_GELU_QDQ_INT8_USE=1
  SPACEMIT_EP_LAYERNORM_QDQ_INT8_USE=1
  SPACEMIT_EP_CONVTRANSPOSE_3X3_USE=1
  SPACEMIT_EP_CONVTRANSPOSE_4X4_USE=1
  SPACEMIT_EP_POW2_REDUCEMEAN_USE=0
)
if [[ "$backend" == EP204 ]]; then
  if command -v spacemit-tcm-smi >/dev/null 2>&1; then
    spacemit-tcm-smi -c 2>/dev/null || true
  fi
  export "${legacy_ep_settings[@]}"
else
  for setting in "${legacy_ep_settings[@]}"; do
    unset "${setting%%=*}"
  done
  unset SPACEMIT_EP_SOFTMAX_FP32_USE
fi

cd "$ROOT_DIR"

extra_args=()
if [[ -n "$n_action_steps_arg" ]]; then
  extra_args+=(--n-action-steps "$n_action_steps_arg")
fi
if [[ "${dry_run:-${DRY_RUN:-0}}" == "1" ]]; then
  extra_args+=(--dry-run --no-motors)
fi
if [[ -n "$warmup_arg" ]]; then
  extra_args+=(--warmup "$warmup_arg")
fi
if [[ "$per_camera_arg" == "1" ]]; then
  extra_args+=(--per-camera-vision)
fi
camera_args=()
if [[ ${#camera_specs[@]} -gt 0 ]]; then
  for camera_spec in "${camera_specs[@]}"; do
    camera_args+=(--camera "$camera_spec")
  done
elif [[ -n "$camera_arg" ]]; then
  env_camera_specs="${camera_arg//,/ }"
  for camera_spec in $env_camera_specs; do
    camera_args+=(--camera "$camera_spec")
  done
else
  camera_args+=(
    --camera "top=${top_cam:-${TOP_CAM:-15}}"
    --camera "wrist=${wrist_cam:-${WRIST_CAM:-13}}"
  )
fi

exec "$BIN" \
  --model-dir "$model_dir_arg" \
  --runtime "$runtime_arg" \
  --port "$port_arg" \
  "${camera_args[@]}" \
  --use-spacemit-ep \
  --ep-threads "$ep_threads_arg" \
  --ep-affinity "$ep_affinity_arg" \
  --denoise-steps "$denoise_steps_arg" \
  --episode-time "$episode_time_arg" \
  --print-actions \
  --global-ep-pool \
  "${extra_args[@]}" \
  "${passthrough_args[@]}"
