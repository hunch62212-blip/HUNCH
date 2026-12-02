#!/usr/bin/env bash
# Build and run the host test for arm_core.h (no hardware or PROS needed).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -I"$here/include" -I"$here/../vex_common" "$here/test/test_arm_core.cpp" -o "$tmp/test_arm_core"
"$tmp/test_arm_core"
