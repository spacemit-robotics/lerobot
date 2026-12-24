#!/usr/bin/env bash
# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
# Run SmolVLA with the paired GGUF model and its matching runtime.

set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
BINARY="$ROOT/cpp/build/smolvla_robot_pipeline"
readonly ROOT BINARY
if [[ ! -x "$BINARY" ]]; then
    echo "Run cpp/build_smolvla_robot_cpp.sh on K3 first" >&2
    exit 1
fi
if [[ -d "$ROOT/runtime/engine" ]]; then
    export LD_LIBRARY_PATH="$ROOT/runtime/lib:$ROOT/runtime/engine/usr/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
else
    # Do not let a previous unpacked engine override the installed K3 libraries.
    export LD_LIBRARY_PATH="$ROOT/runtime/lib:/usr/lib"
fi
export GGML_SPACEMIT_BACKEND=1 GGML_SPACEMIT_WORKERS=8
exec "$BINARY" "$@"
