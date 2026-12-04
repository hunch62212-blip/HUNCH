import math
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "aegis_bringup", "aegis_bringup"))
import bridge_core as bc  # noqa: E402
import vexlink as vl  # noqa: E402


class FakePort:
    def __init__(self):
        self.out = []
        self.inbox = b""

    def write(self, b):
        self.out.append(b)

    def read(self, n):
        d, self.inbox = self.inbox[:n], self.inbox[n:]
        return d


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def frames(port):
    p = vl.FrameParser()
    out = []
    for b in port.out:
        out += p.feed(b)
    port.out.clear()
    return out


def test_tick_sends_heartbeat_then_velocity():
    port, clk = FakePort(), Clock()
    b = bc.VexBridge(port, clk)
    b.set_cmd(0.4, 0.2)
    b.tick(); b.tick()
    f = frames(port)
    ids = [m for m, _ in f]
    assert ids == [vl.MSG_HEARTBEAT, vl.MSG_VELOCITY, vl.MSG_HEARTBEAT, vl.MSG_VELOCITY]
    vx, wz = struct.unpack(">ff", f[1][1])
    assert abs(vx - 0.4) < 1e-6 and abs(wz - 0.2) < 1e-6
    assert struct.unpack(">H", f[2][1])[0] == 2           # counter increments


def test_stale_cmd_vel_sends_zero_and_limits_are_clamped():
    port, clk = FakePort(), Clock()
    b = bc.VexBridge(port, clk)
    b.set_cmd(5.0, -9.0)
    b.tick()
    vx, wz = struct.unpack(">ff", frames(port)[1][1])
    assert abs(vx - bc.VX_MAX) < 1e-6 and abs(wz + bc.WZ_MAX) < 1e-6
    clk.t += 0.5                                           # no new command for 0.5 s
    b.tick()
    vx, wz = struct.unpack(">ff", frames(port)[1][1])
    assert vx == 0 and wz == 0
    b.set_cmd(float("nan"), 0.0)                           # garbage ignored: cmd and timestamp unchanged
    assert b.cmd == (bc.VX_MAX, -bc.WZ_MAX)


def test_estop_latches_and_stops_sending_motion():
    port, clk = FakePort(), Clock()
    b = bc.VexBridge(port, clk)
    b.set_cmd(0.5, 0)
    b.estop(); b.tick()
    ids = [m for m, _ in frames(port)]
    assert ids == [vl.MSG_ESTOP, vl.MSG_ESTOP]            # no heartbeat or velocity while latched
    b.clear_estop(); b.tick()
    assert [m for m, _ in frames(port)][0] == vl.MSG_HEARTBEAT


def test_status_and_odometry_decode_and_integrate():
    port, clk = FakePort(), Clock()
    b = bc.VexBridge(port, clk)
    assert not b.link_ok and b.faults == 0xFF
    st = vl.encode_frame(vl.MSG_DRIVE_STATUS, struct.pack(">ffBB", 1.5, -0.5, 8, 0))
    od = vl.encode_frame(vl.MSG_DRIVE_ODOM, struct.pack(">fff", 0.5, 0.5, 0.0))
    port.inbox = st + od
    b.poll()
    assert b.link_ok and b.faults == 8 and abs(b.status.pitch - 1.5) < 1e-6
    for _ in range(20):                                    # 1 s at 0.5 m/s, 20 Hz
        clk.t += 0.05
        port.inbox = od; b.poll()
    o = b.odom.o
    assert abs(o.x - 0.5) < 0.06 and abs(o.y) < 1e-6 and abs(o.th) < 1e-6


def test_heading_comes_from_gyro_not_wheel_difference():
    port, clk = FakePort(), Clock()
    b = bc.VexBridge(port, clk)
    od = vl.encode_frame(vl.MSG_DRIVE_ODOM, struct.pack(">fff", -0.2, 0.2, 90.0))   # wheels say spin, gyro says 90 deg/s
    port.inbox = od; b.poll()
    for _ in range(20):
        clk.t += 0.05
        port.inbox = od; b.poll()
    assert abs(b.odom.o.th - math.pi / 2) < 0.1
    assert abs(b.odom.o.v) < 1e-6


def test_link_goes_stale():
    port, clk = FakePort(), Clock()
    b = bc.VexBridge(port, clk)
    port.inbox = vl.encode_frame(vl.MSG_DRIVE_STATUS, struct.pack(">ffBB", 0, 0, 0, 0)); b.poll()
    assert b.link_ok
    clk.t += 0.6
    assert not b.link_ok
