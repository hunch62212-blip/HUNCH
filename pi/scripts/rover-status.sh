#!/bin/bash
# rover-status: short health summary of the rover brain (pi-top [4], bullseye armhf).
# Read-only. Safe to run any time.
export PATH="$PATH:/usr/sbin:/sbin:/opt/vc/bin"

echo "== $(hostname) | $(uptime -p | sed 's/^up //') up | $(date '+%F %T') =="

# CPU temp + throttling
temp=$(vcgencmd measure_temp 2>/dev/null | sed "s/temp=//")
thr=$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)
msg=""
if [ -n "$thr" ]; then
  v=$((thr))
  [ $((v & 0x1)) -ne 0 ]     && msg="$msg under-voltage NOW;"
  [ $((v & 0x2)) -ne 0 ]     && msg="$msg freq capped NOW;"
  [ $((v & 0x4)) -ne 0 ]     && msg="$msg throttled NOW;"
  [ $((v & 0x8)) -ne 0 ]     && msg="$msg soft temp limit NOW;"
  [ $((v & 0x10000)) -ne 0 ] && msg="$msg under-voltage since boot;"
  [ $((v & 0x20000)) -ne 0 ] && msg="$msg freq capped since boot;"
  [ $((v & 0x40000)) -ne 0 ] && msg="$msg throttled since boot;"
  [ $((v & 0x80000)) -ne 0 ] && msg="$msg soft temp limit since boot;"
  [ -z "$msg" ] && msg="OK, no throttling or under-voltage"
fi
echo "CPU:     ${temp:-?} | power/throttle: ${msg:-unknown} (${thr:-n/a})"

# Battery
bat=$(timeout 5 pi-top battery 2>/dev/null)
cap=$(echo "$bat" | awk -F': *' '/Capacity/{print $2}')
cs=$(echo "$bat" | awk -F': *' '/Charging State/{print $2}')
case "$cs" in
  0) cst="discharging (on battery)";;
  1) cst="charging";;
  2) cst="full / on external power";;
  *) cst="state ${cs:-unknown}";;
esac
echo "Battery: ${cap:-?}% , $cst"

# Network
ts_ip=$(tailscale ip -4 2>/dev/null | head -1)
ts_state=$(tailscale status --json 2>/dev/null | grep -m1 '"BackendState"' | sed 's/.*: *"\(.*\)".*/\1/')
echo "Tailscale: ${ts_ip:-none} (${ts_state:-unknown})"
for i in eth0 wlan0; do
  ip4=$(ip -4 -o addr show "$i" 2>/dev/null | awk '{print $4}' | head -1)
  echo "$i: ${ip4:-no address}"
done | paste -sd' ' | sed 's/^/Network:  /'

# Disk + RAM
disk=$(df -h / | awk 'NR==2{print $3" of "$2" ("$5")"}')
ram=$(free -m | awk '/^Mem:/{printf "%d of %d MB (%d%%)", $3, $2, $3*100/$2}')
echo "Disk /:  $disk | RAM: $ram"

# VEX Brain
vx=$(ls /dev/ttyACM* /dev/vex_drive 2>/dev/null | tr '\n' ' ')
if [ -n "$vx" ]; then echo "VEX Brain: present ($vx)"; else echo "VEX Brain: NOT detected (no /dev/ttyACM*, /dev/vex_drive)"; fi

# aegis units
units=$(systemctl list-units 'aegis-*' --all --no-legend --plain 2>/dev/null | awk '{print $1" "$3"/"$4}')
if [ -n "$units" ]; then echo "$units" | sed 's/^/aegis:    /'; else echo "aegis:    no aegis-* units installed"; fi
