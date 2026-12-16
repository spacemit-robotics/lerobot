#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
module_root="$(cd "$script_dir/.." && pwd)"
artifact_dir="${SROBOTIS_TEST_ARTIFACT_DIR:-${SROBOTIS_OUTPUT_ROOT:-$PWD/output}/test-artifacts/components/thirdparty/lerobot/examples/onnx_inference/${SROBOTIS_TEST_NAME:-onnx-inference-static-functional}}"
log_dir="$artifact_dir/logs"
log_file="$log_dir/onnx_inference_static_functional.log"

mkdir -p "$log_dir"

{
    echo "[info] module_root=$module_root"
    echo "[info] artifact_dir=$artifact_dir"

    required_files=(
        README.md
        tools/README.md
        cpp/README.md
        cpp/build_smolvla_robot_cpp.sh
        cpp/run_smolvla_robot_pipeline.sh
        tools/surgery_smolvla_fp16.py
        tools/surgery_vision_self_attn_nhwc.py
        tools/compare_smolvla_onnx.py
        tools/optimize_smolvla_k3.py
        tools/convert_smolvla_fp32_to_fp16.py
        tools/prepare_smolvla_k3.py
        tools/smolvla_calibration.py
        tools/export_smolvla_replay.py
        tools/smolvla_native/so101_green_cube.txt
        test/test_smolvla_launch.sh
        test/test_act_k3_performance.sh
        test/test_smolvla_k3_performance.sh
    )
    for rel in "${required_files[@]}"; do
        test -f "$module_root/$rel"
        echo "[check] exists: $rel"
    done

    bash -n "$module_root/cpp/build_smolvla_robot_cpp.sh"
    bash -n "$module_root/cpp/run_smolvla_robot_pipeline.sh"
    bash -n "$module_root/test/test_act_k3_performance.sh"
    bash -n "$module_root/test/test_smolvla_k3_performance.sh"
    bash "$module_root/test/test_smolvla_launch.sh"

    python3 -m py_compile \
        "$module_root/tools/surgery_smolvla_fp16.py" \
        "$module_root/tools/surgery_vision_self_attn_nhwc.py" \
        "$module_root/tools/compare_smolvla_onnx.py" \
        "$module_root/tools/export_smolvla_runtime.py" \
        "$module_root/tools/optimize_smolvla_k3.py" \
        "$module_root/tools/convert_smolvla_fp32_to_fp16.py" \
        "$module_root/tools/prepare_smolvla_k3.py" \
        "$module_root/tools/smolvla_calibration.py" \
        "$module_root/tools/export_smolvla_replay.py" \
        "$module_root/python/smolvla_evaluate.py"

    grep -q -- '--k3-optimized' "$module_root/README.md"
    grep -q -- '--published' "$module_root/test/test_smolvla_k3_performance.sh"
    if grep -En 'fp16_surgeried[.]tar[.]gz|spacemit-ort.*[.]tar[.]gz' \
        "$module_root/tools/prepare_smolvla_k3.py" "$module_root/test/test_smolvla_k3_performance.sh"; then
        echo "[error] obsolete SmolVLA model or runtime download"
        exit 1
    fi
    grep -q -- '--offline' "$module_root/cpp/smolvla_robot_pipeline.cpp"
    grep -R "VisionSelfAttnNHWC" \
        "$module_root/tools/README.md" \
        "$module_root/tools/surgery_vision_self_attn_nhwc.py" >/dev/null

    if grep -R "EP203\|EP204_REF\|spacemit-ort.riscv64.2.0.3_yyx" \
        "$module_root/README.md" \
        "$module_root/tools/README.md" \
        "$module_root/cpp/README.md" \
        "$module_root/cpp/build_smolvla_robot_cpp.sh" \
        "$module_root/cpp/run_smolvla_robot_pipeline.sh" \
        "$module_root/cpp/smolvla_robot/CMakeLists.txt"; then
        echo "[error] stale EP203 or 2.0.3 reference found"
        exit 1
    fi

    echo "STATIC_OK"
} | tee "$log_file"

grep -q "STATIC_OK" "$log_file"
