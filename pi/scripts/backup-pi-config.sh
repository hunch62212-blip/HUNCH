#!/usr/bin/env bash
# Run on the Mac. Pulls a tarball of the pi-top's important config (no secrets).
# Usage: pi/scripts/backup-pi-config.sh [dest_dir]   (default ~/rover-backups/<date>/)
set -euo pipefail
HOST="${ROVER_HOST:-rover}"
DEST="${1:-$HOME/rover-backups/$(date +%Y-%m-%d)}"
mkdir -p "$DEST"
OUT="$DEST/pi-config-$(date +%H%M%S).tar.gz"

# Build the extra files (package list, enabled units, crontabs) on the Pi, then tar.
ssh -o BatchMode=yes "$HOST" 'bash -s' <<'REMOTE' > "$OUT"
set -e
S=/tmp/aegis-backup-extra
sudo rm -rf "$S"; mkdir -p "$S"
dpkg --get-selections > "$S/dpkg-selections.txt"
systemctl list-unit-files --state=enabled --no-legend > "$S/enabled-units.txt"
crontab -l > "$S/crontab-pi.txt" 2>/dev/null || true
sudo sh -c 'for f in /var/spool/cron/crontabs/*; do [ -f "$f" ] && cp "$f" "'"$S"'/crontab-$(basename "$f").txt"; done' 2>/dev/null || true
sudo tar -czf - \
  --exclude=/etc/shadow --exclude='/etc/shadow-' \
  --exclude=/etc/gshadow --exclude='/etc/gshadow-' \
  --exclude='/etc/ssh/ssh_host_*' \
  --exclude=/etc/aegis \
  --exclude='/etc/NetworkManager/system-connections' \
  --exclude='/etc/ssl/private' \
  --exclude='/etc/wpa_supplicant/wpa_supplicant.conf' \
  --exclude='/etc/ppp/*secrets' \
  /etc /home/pi/.bashrc "$S" 2>/dev/null || [ $? -eq 1 ]
sudo rm -rf "$S"
REMOTE
chmod 600 "$OUT"
echo "Saved $OUT ($(du -h "$OUT" | cut -f1))"
