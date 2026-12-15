#!/usr/bin/env bash
# Deploy pi/ and firmware/ from the Mac to the rover Pi (~/aegis).
# Usage: pi/deploy.sh [--test] [--restart] [--clean]
# Env:   ROVER_HOST (default: rover)
set -euo pipefail

HOST="${ROVER_HOST:-rover}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TEST=0; RESTART=0; CLEAN=0
for a in "$@"; do
  case "$a" in
    --test) TEST=1 ;;
    --restart) RESTART=1 ;;
    --clean) CLEAN=1 ;;
    -h|--help) sed -n '2,5p' "$0"; exit 0 ;;
    *) echo "unknown option: $a" >&2; exit 2 ;;
  esac
done

SSH=(ssh -o BatchMode=yes)
OPTS=(-az --exclude=__pycache__ --exclude=.pytest_cache --exclude=ws/build --exclude=ws/install --exclude=ws/log)
[ "$CLEAN" = 1 ] && OPTS+=(--delete)

"${SSH[@]}" "$HOST" 'mkdir -p ~/aegis'
cd "$ROOT"
rsync "${OPTS[@]}" -e "${SSH[*]}" pi firmware "$HOST":aegis/
echo "synced pi/ and firmware/ to $HOST:~/aegis$([ "$CLEAN" = 1 ] && echo ' (clean)')"

if [ "$RESTART" = 1 ]; then
  "${SSH[@]}" "$HOST" 'u=$(systemctl list-units "aegis-*.service" --state=active --no-legend --plain | awk "{print \$1}" | grep -v -e aegis-health); \
    if [ -z "$u" ]; then echo "no aegis-* units installed"; else sudo systemctl restart $u && echo "restarted: $u"; fi'
fi

if [ "$TEST" = 1 ]; then
  "${SSH[@]}" "$HOST" 'cd ~/aegis && python3 -m pytest -q pi/tests firmware/pi_link'
fi
