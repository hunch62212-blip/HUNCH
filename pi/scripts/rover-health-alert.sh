#!/bin/bash
# Push health alerts to the owner's phone via ntfy. Usage: rover-health-alert.sh [check|boot|test]
# Settings (NTFY_URL, NTFY_TOPIC, optional NTFY_TOKEN) come from /etc/aegis/ntfy.env (root, 600).
set -u
ENVF=/etc/aegis/ntfy.env
STATE_DIR=/var/lib/aegis
STATE=$STATE_DIR/health-alert.state   # lines: key epoch_last_sent
REPEAT_S=${AEGIS_ALERT_REPEAT_S:-3600}
TEMP_MAX=75; BATT_MIN=25; DISK_MAX=90

# shellcheck disable=SC1090
. "$ENVF" 2>/dev/null || { echo "cannot read $ENVF" >&2; exit 1; }
[ -n "${NTFY_URL:-}" ] && [ -n "${NTFY_TOPIC:-}" ] || { echo "NTFY_URL/NTFY_TOPIC missing" >&2; exit 1; }
mkdir -p "$STATE_DIR"; touch "$STATE"

send() { # title priority tags message
  local auth=()
  [ -n "${NTFY_TOKEN:-}" ] && auth=(-H "Authorization: Bearer $NTFY_TOKEN")
  curl -fsS -m 15 "${auth[@]}" -H "Title: $1" -H "Priority: $2" -H "Tags: $3" \
    -d "$4" "${NTFY_URL%/}/${NTFY_TOPIC}" >/dev/null
}

# alert KEY title priority tags msg : sends at most once per REPEAT_S per key
alert() {
  local now last; now=$(date +%s)
  last=$(awk -v k="$1" '$1==k{print $2}' "$STATE")
  if [ -n "$last" ] && [ $((now - last)) -lt "$REPEAT_S" ]; then return; fi
  if send "$2" "$3" "$4" "$5"; then
    grep -v "^$1 " "$STATE" > "$STATE.tmp"; echo "$1 $now" >> "$STATE.tmp"; mv "$STATE.tmp" "$STATE"
  fi
}
clear_key() { grep -q "^$1 " "$STATE" && { grep -v "^$1 " "$STATE" > "$STATE.tmp"; mv "$STATE.tmp" "$STATE"; }; return 0; }

host=$(hostname)
mode=${1:-check}

case "$mode" in
test) send "Rover test" default white_check_mark "Test notification from $host"; exit $? ;;
boot)
  ip=""
  for _ in $(seq 1 30); do ip=$(tailscale ip -4 2>/dev/null | head -1); [ -n "$ip" ] && break; sleep 5; done
  send "Rover online" default rocket "$host booted. Tailscale IP: ${ip:-unknown}"; exit $? ;;
esac

# CPU temperature
t=$(vcgencmd measure_temp 2>/dev/null | sed 's/[^0-9.]//g'); t=${t%.*}
if [ -n "$t" ] && [ "$t" -gt "$TEMP_MAX" ]; then
  alert temp "Rover hot" high fire "$host CPU ${t} C (limit $TEMP_MAX)"; else clear_key temp; fi

# Throttling / undervoltage (bit 0 undervolt, 1 freq cap, 2 throttled, 3 soft temp limit now; 16-19 since boot)
th=$(vcgencmd get_throttled 2>/dev/null | sed 's/.*=//')
if [ -n "$th" ]; then
  now_flags=$(( th & 0xF ))
  if [ "$now_flags" -ne 0 ]; then
    alert throttle "Rover throttled" high warning "$host get_throttled=$th (undervolt/cap/throttle active now)"
  else clear_key throttle; fi
fi

# Battery
b=$(pi-top battery 2>/dev/null)
cap=$(echo "$b" | awk -F': *' '/^Capacity/{print $2+0; exit}')
chg=$(echo "$b" | awk -F': *' '/^Charging State/{print $2+0; exit}')
# Charging State: 0 = discharging, 1 = charging, 2 = full/on AC
if [ -n "$cap" ] && [ "${chg:-}" = "0" ] && [ "$cap" -lt "$BATT_MIN" ]; then
  alert batt "Rover battery low" urgent battery "$host battery ${cap}% and not charging"; else clear_key batt; fi

# Disk
d=$(df --output=pcent / | tail -1 | tr -dc 0-9)
if [ -n "$d" ] && [ "$d" -gt "$DISK_MAX" ]; then
  alert disk "Rover disk full" high floppy_disk "$host root disk ${d}% used"; else clear_key disk; fi
exit 0
