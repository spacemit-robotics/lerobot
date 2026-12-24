#!/usr/bin/env bash
# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
# Run shell syntax checks and discover the hardware-independent tests.

set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
for script in cpp/*.sh tools/*.sh test/*.sh; do bash -n "$script"; done
python3 -B -m unittest discover -s test -p 'test_smolvla*.py'
echo STATIC_OK
