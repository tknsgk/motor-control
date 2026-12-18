#!/usr/bin/env bash
# Configure and build the firmware on Linux.
#   tools/build.sh            # Release
#   tools/build.sh Debug
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
type="${1:-Release}"
build="$root/build/$(echo "$type" | tr '[:upper:]' '[:lower:]')"

cmake -S "$root" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE="$type" \
      -DCMAKE_TOOLCHAIN_FILE="$root/cmake/arm-none-eabi.cmake"
cmake --build "$build"
echo "output: $build"
