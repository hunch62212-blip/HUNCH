"""bridge_core.py - ROS-free core of the Pi to V5 Brain link: heartbeat, velocity, status, wheel odometry.

The ROS node (vex_bridge.py) only moves messages in and out of this class, so everything here is unit-tested
with a fake serial port. Wire format: firmware/pi_link/vexlink.py and docs/VEX_PACKET_SPEC.md.
"""
from __future__ import annotations

import math
import os
import sys
import time
from dataclasses import dataclass
from typing import Callable, Optional

# vexlink.py lives in firmware/pi_link; found relative to the repo, or via PYTHONPATH on the Pi.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "firmware", "pi_link"))
import vexlink as vl  # noqa: E402

CMD_TIMEOUT_S = 0.30          # no /cmd_vel for this long: send zero velocity (the Brain watchdog is 0.25 s on top)
VX_MAX, WZ_MAX = 0.8, 1.5     # same limits as drive_core.h; the Brain clamps again


@dataclass
class Odom:
    x: float = 0.0
    y: float = 0.0
    th: float = 0.0
    v: float = 0.0           # m/s forward
    w: float = 0.0           # rad/s
    stamp: float = 0.0


class OdomIntegrator:
    """Linear speed from the wheels, heading from the IMU gyro (skid-steer wheel heading drifts badly from slip)."""
    def __init__(self):
        self.o = Odom()

    def update(self, v_left: float, v_right: float, yaw_rate_dps: float, now: float) -> Odom:
        o = self.o
        if o.stamp:
            dt = max(0.0, min(now - o.stamp, 0.2))
            o.v = 0.5 * (v_left + v_right)
            o.w = math.radians(yaw_rate_dps)
            o.th = math.atan2(math.sin(o.th + o.w * dt), math.cos(o.th + o.w * dt))
            o.x += o.v * math.cos(o.th) * dt
            o.y += o.v * math.sin(o.th) * dt
        o.stamp = now
        return o


class VexBridge:
    def __init__(self, port, now: Callable[[], float] = time.monotonic):
        self.port = port                      # needs write(bytes) and read(n) -> bytes (non-blocking)
        self.now = now
        self.parser = vl.FrameParser()
        self.odom = OdomIntegrator()
        self.status: Optional[vl.DriveStatus] = None
        self.status_time = 0.0
        self.counter = 0
        self.cmd = (0.0, 0.0)
        self.cmd_time = -1e9
        self.estop_latched = False

    def set_cmd(self, vx: float, wz: float):
        if not (math.isfinite(vx) and math.isfinite(wz)):
            return
        self.cmd = (max(-VX_MAX, min(VX_MAX, vx)), max(-WZ_MAX, min(WZ_MAX, wz)))
        self.cmd_time = self.now()

    def estop(self):
        self.estop_latched = True
        self.port.write(vl.estop())

    def clear_estop(self):
        """Pi side only: the Brain also needs its controller Y press (docs/VEX_PACKET_SPEC.md)."""
        self.estop_latched = False

    def tick(self):
        """Call at 50 Hz: heartbeat, then velocity (zero when /cmd_vel is stale or E-stop is latched), then read."""
        if self.estop_latched:
            self.port.write(vl.estop())
        else:
            self.counter += 1
            self.port.write(vl.heartbeat(self.counter))
            vx, wz = self.cmd if self.now() - self.cmd_time <= CMD_TIMEOUT_S else (0.0, 0.0)
            self.port.write(vl.velocity(vx, wz))
        self.poll()

    def poll(self):
        data = self.port.read(256)
        if not data:
            return
        for mid, payload in self.parser.feed(data):
            if mid == vl.MSG_DRIVE_STATUS:
                self.status = vl.decode_drive_status(payload); self.status_time = self.now()
            elif mid == vl.MSG_DRIVE_ODOM:
                od = vl.decode_drive_odom(payload)
                self.odom.update(od.v_left, od.v_right, od.yaw_rate_dps, self.now())

    @property
    def link_ok(self) -> bool:
        return self.status is not None and self.now() - self.status_time < 0.5

    @property
    def faults(self) -> int:
        return self.status.fault_bits if self.status else 0xFF
