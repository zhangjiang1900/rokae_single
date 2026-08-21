#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd -- "${script_dir}/../.." && pwd)"
sdk_root="${ROKAE_SDK_ROOT:-${repo_root}/src/xCoreSDK-v0.7.1.ar_5}"
source_file="${script_dir}/rokae_servol_ik_probe.cpp"
output_file="${ROKAE_SERVOL_IK_PROBE_BIN:-/tmp/rokae_servol_ik_probe}"
cxx="${CXX:-g++}"

sdk_lib_dir="${sdk_root}/lib/Linux/x86_64"
g3log_lib="${sdk_root}/external/g3log/lib/x86_64/libg3log.a"
kdl_lib="${sdk_root}/external/kdl/lib/x86_64/liborocos-kdl.a"

required_files=(
  "${source_file}"
  "${sdk_root}/include/rokae/robot.h"
  "${sdk_lib_dir}/libxCoreSDK.so.0.7.1"
  "${sdk_lib_dir}/libxMateModel.a"
  "${g3log_lib}"
  "${kdl_lib}"
)

for required_file in "${required_files[@]}"; do
  if [[ ! -f "${required_file}" ]]; then
    echo "Missing required file: ${required_file}" >&2
    exit 1
  fi
done

"${cxx}" \
  -std=c++17 \
  -O2 \
  -Wall \
  -Wextra \
  -Wpedantic \
  -DXMATEMODEL_LIB_SUPPORTED \
  -I"${sdk_root}/include" \
  -I"${sdk_root}/external" \
  -I"${sdk_root}/external/g3log/include" \
  -I"${sdk_root}/external/kdl/include" \
  "${source_file}" \
  "${sdk_lib_dir}/libxCoreSDK.so.0.7.1" \
  "${sdk_lib_dir}/libxMateModel.a" \
  "${g3log_lib}" \
  "${kdl_lib}" \
  -Wl,-rpath,"${sdk_lib_dir}" \
  -pthread \
  -ldl \
  -o "${output_file}"

echo "Built ${output_file} against ${sdk_root}"

if [[ "${1:-}" == "--build-only" ]]; then
  if [[ "$#" -ne 1 ]]; then
    echo "--build-only cannot be combined with probe arguments" >&2
    exit 2
  fi
  exit 0
fi

exec "${output_file}" "$@"
