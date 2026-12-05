#!/bin/sh
set -eu

usage() {
  echo "usage: $0 [build-directory]"
  echo "  requires SDK_ROOT and the Tronlong toolchain in the SDK"
}

if [ "$#" -gt 1 ]; then
  usage >&2
  exit 64
fi

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
repo_root=$(CDPATH= cd -- "$script_dir/../../../../" && pwd)
build_dir=${1:-"$repo_root/build/raitdog_parameter_identification_aarch64"}

if [ -z "${SDK_ROOT:-}" ]; then
  echo "SDK_ROOT is required, for example: export SDK_ROOT=\$HOME/DR1/SDK_2025.1" >&2
  exit 64
fi

toolchain="$repo_root/src/deploy/raitdog_rt_gateway/cmake/toolchains/tronlong-buildroot-aarch64.cmake"
cmake -S "$repo_root/src/tools/raitdog_parameter_identification/standalone" \
  -B "$build_dir" \
  -DCMAKE_TOOLCHAIN_FILE="$toolchain" \
  -DCMAKE_BUILD_TYPE=Release \
  -DRAITDOG_IDENTIFICATION_BUILD_TESTS=OFF
cmake --build "$build_dir" -j"$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 1)"

binary="$build_dir/single_module_identification"
if [ ! -f "$binary" ]; then
  echo "build completed but binary was not found: $binary" >&2
  exit 66
fi
file "$binary"
echo "built: $binary"
