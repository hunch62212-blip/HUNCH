#!/usr/bin/env bash
# Create a ready-to-upload PROS 4 project from these sources.
# Usage: ./make_pros_project.sh ~/aegis_v5_pros        (needs: pip install pros-cli; internet for the kernel template)
# Then: cd ~/aegis_v5_pros && pros make && pros upload   (Brain connected by USB)
set -euo pipefail
dest="${1:?usage: make_pros_project.sh <new-project-dir>}"
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
command -v pros >/dev/null || { echo "pros-cli not found. Install: python3 -m pip install pros-cli (see docs/prototype/MANUAL.md)"; exit 1; }
[ -e "$dest" ] && { echo "$dest already exists; choose a new folder"; exit 1; }
pros conduct new-project "$dest" v5 --force-refresh >/dev/null
cp "$here/include/avoid_core.h" "$here/include/drive_core.h" "$here/include/v5_config.h" "$here/../vex_common/link.h" "$dest/include/"
cp "$here/src/main.cpp" "$dest/src/main.cpp"
echo "Project ready in $dest. Edit include/v5_config.h (ports, motor direction), then: cd $dest && pros make && pros upload"
