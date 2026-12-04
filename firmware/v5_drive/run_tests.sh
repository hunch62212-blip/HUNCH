#!/usr/bin/env bash
# Build and run the host tests for drive_core.h and avoid_core.h (no hardware or PROS needed).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
for t in test_drive_core test_avoid_core; do
  clang++ -std=c++17 -O2 -Wall -Wextra -Werror -I"$here/include" -I"$here/../vex_common" "$here/test/$t.cpp" -o "$tmp/$t"
  "$tmp/$t"
done
