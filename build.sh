#!/usr/bin/env bash
set -euo pipefail

OUT_ROOT="/home/zirgham/.bazel_output_${PWD##*/}"
mkdir -p "$OUT_ROOT"
chmod 700 "$OUT_ROOT"

bazel --output_user_root="$OUT_ROOT" shutdown || true
bazel --output_user_root="$OUT_ROOT" build //:quadcopter_sim --cxxopt='-std=c++20' --verbose_failures