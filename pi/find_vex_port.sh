#!/usr/bin/env bash
# Plug the V5 Brain in by USB and run this: it lists every serial port with its USB interface number, so you can
# pick the user port for udev/99-vex.rules. Then test it: python3 -m serial.tools.miniterm /dev/ttyACM1 115200
for d in /dev/ttyACM* /dev/ttyUSB*; do
  [ -e "$d" ] || continue
  echo "== $d"; udevadm info -q property -n "$d" | grep -E "ID_VENDOR_ID|ID_MODEL_ID|ID_USB_INTERFACE_NUM|ID_MODEL=" 
done
echo; echo "VEX = vendor 2888. Use the interface number of the port that is NOT the system/programming port."
