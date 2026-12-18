#!/usr/bin/env bash
# Build and run the host unit tests on Linux.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
cmake -S "$root" -B "$root/build/tests" -G Ninja
cmake --build "$root/build/tests"
ctest --test-dir "$root/build/tests" --output-on-failure
