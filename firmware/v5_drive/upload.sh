#!/usr/bin/env bash
# Sync the repo sources into the PROS project, test, build and upload to the V5 Brain.
# Usage: ./upload.sh            (Brain on USB and switched on)
#        ./upload.sh --build    (no Brain: test and build only)
# Project folder: ~/aegis_v5_pros (override with V5_PROJECT=...). Edit sources here in the repo, not there.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
proj="${V5_PROJECT:-$HOME/aegis_v5_pros}"
[ -f "$HOME/.venvs/pros/env.sh" ] && . "$HOME/.venvs/pros/env.sh"
command -v arm-none-eabi-g++ >/dev/null || { echo "ARM compiler not on PATH (see README, Toolchain)"; exit 1; }
"$here/run_tests.sh"
if [ ! -d "$proj" ]; then
  "$here/make_pros_project.sh" "$proj"
else
  cp "$here/include/avoid_core.h" "$here/include/drive_core.h" "$here/include/v5_config.h" "$here/../vex_common/link.h" "$proj/include/"
  cp "$here/src/main.cpp" "$proj/src/main.cpp"
fi
cd "$proj"
pros make
[ "${1:-}" = "--build" ] && { echo "Built. Plug in the Brain and run: $here/upload.sh"; exit 0; }
if pros lsusb 2>&1 | grep -q "no connected VEX EDR V5 System"; then
  echo "No V5 Brain found. Check the USB cable and that the Brain is on, then run again."; exit 1
fi
pros upload
