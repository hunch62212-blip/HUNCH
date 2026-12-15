#!/usr/bin/env bash
# Read-only check of the VEX Brain USB serial link. Never sends anything to the Brain.
#   vex-link-check.sh [wait_seconds]   (default 30; 0 = do not wait)
# 1) waits for a USB device with vendor 2888  2) lists its ports with interface numbers
# 3) if /dev/vex_drive exists, listens 3 s and counts valid 0xAA 0x55 CRC16 frames (firmware/pi_link codec).
# Exit: 0 link OK, 1 no Brain found, 2 Brain found but no port/frames, 3 setup problem.
WAIT="${1:-30}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LINKDIR="${VEX_PI_LINK_DIR:-$HERE/../../firmware/pi_link}"
[ -d "$LINKDIR" ] || LINKDIR="$HOME/aegis/firmware/pi_link"

list_ports() {
  local found=1 d
  for d in /dev/ttyACM* /dev/ttyUSB*; do
    [ -e "$d" ] || continue
    local p; p="$(udevadm info -q property -n "$d" 2>/dev/null)"
    echo "$p" | grep -q '^ID_VENDOR_ID=2888$' || continue
    found=0
    echo "== $d  vid=2888 pid=$(echo "$p" | sed -n 's/^ID_MODEL_ID=//p')  interface=$(echo "$p" | sed -n 's/^ID_USB_INTERFACE_NUM=//p')  model=$(echo "$p" | sed -n 's/^ID_MODEL=//p')"
  done
  return $found
}

have_vex_usb() {
  local v
  for v in /sys/bus/usb/devices/*/idVendor; do
    [ -e "$v" ] && [ "$(cat "$v")" = "2888" ] && return 0
  done
  return 1
}

echo "Waiting up to ${WAIT}s for a VEX device (vendor 2888)..."
t=0
until have_vex_usb; do
  if [ "$t" -ge "$WAIT" ]; then
    echo "No Brain found: no USB device with vendor 2888. Check the cable, Brain power and 'lsusb'."
    exit 1
  fi
  sleep 1; t=$((t + 1))
done
echo "VEX USB device present."
sleep 1  # let udev create the tty nodes
if ! list_ports; then
  echo "Brain on USB but no /dev/ttyACM* or ttyUSB* port yet (is cdc_acm loaded? is the Brain booted?)."
  exit 2
fi
echo "User port = the interface number set in /etc/udev/rules.d/99-vex.rules (ID_USB_INTERFACE_NUM)."

if [ ! -e /dev/vex_drive ]; then
  echo "/dev/vex_drive missing: the udev interface number in 99-vex.rules does not match any port above. Set it, then 'sudo udevadm control --reload && sudo udevadm trigger'."
  exit 2
fi
[ -d "$LINKDIR" ] || { echo "pi_link codec not found (set VEX_PI_LINK_DIR)."; exit 3; }

echo "Listening read-only on /dev/vex_drive for 3 s..."
python3 - "$LINKDIR" <<'PY'
import sys, time, collections
sys.path.insert(0, sys.argv[1])
import serial
from vexlink import FrameParser
try:
    port = serial.Serial("/dev/vex_drive", 115200, timeout=0.1)
except Exception as e:
    print("Cannot open /dev/vex_drive: %s (is user in dialout? is another process using it?)" % e); sys.exit(3)
p = FrameParser(); n = 0; raw = 0; ids = collections.Counter()
end = time.time() + 3
while time.time() < end:
    d = port.read(256); raw += len(d)
    for mid, _ in p.feed(d):
        n += 1; ids[mid] += 1
print("bytes=%d valid_frames=%d crc_or_format_errors=%d ids=%s" % (
    raw, n, p.errors, {hex(k): v for k, v in sorted(ids.items())}))
if n:
    print("LINK OK: valid 0xAA 0x55 CRC16 frames are arriving."); sys.exit(0)
print("NO VALID FRAMES: " + ("bytes arrived but none decoded (wrong port, baud or firmware)." if raw else "no data (Brain program not running or wrong port)."))
sys.exit(2)
PY
