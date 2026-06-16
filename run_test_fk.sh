#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${ROOT_DIR}/build/test_fk"
BIN="${OUT_DIR}/test_fk"

mkdir -p "${OUT_DIR}"

g++ -std=c++17 -O2 \
  -isystem "${ROOT_DIR}/src/system/lib" \
  -I"${ROOT_DIR}/src/arm/src" \
  -I"${ROOT_DIR}/src/arm/external" \
  "${ROOT_DIR}/src/tools/test_fk.cpp" \
  "${ROOT_DIR}/src/arm/src/vfa7_kinematic_solver.cpp" \
  -o "${BIN}"

if [[ "$#" -eq 0 ]]; then
  set -- 0 0 0 0 0 0 0
fi

exec "${BIN}" "$@"
