import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import vexlink as v  # noqa: E402


def parse(data: bytes):
    p = v.FrameParser()
    return p.feed(data), p


def test_crc_known_answer():
    assert v.crc16(b"123456789") == 0x29B1  # CRC-16/CCITT-FALSE check value
    assert v.crc16(b"") == 0xFFFF


def test_estop_frame_bytes():
    f = v.estop()
    assert f[:4] == b"\xaa\x55\xff\x00"
    assert f[4:6] == struct.pack(">H", v.crc16(b"\xff\x00"))
    assert f[-1] == 0x0A


def test_velocity_roundtrip():
    frames, p = parse(v.velocity(0.5, -1.0))
    assert frames == [(v.MSG_VELOCITY, struct.pack(">ff", 0.5, -1.0))]
    assert p.errors == 0


def test_arm_roundtrip_and_range():
    frames, _ = parse(v.arm_angles(90, 45.5, 0))
    # wire = (deg + 180) * 10, same as arm_core.h degToWire
    assert struct.unpack(">HHH", frames[0][1]) == (2700, 2255, 1800)
    assert struct.unpack(">HHH", parse(v.arm_angles(-180, 180, 0))[0][0][1]) == (0, 3600, 1800)
    with pytest.raises(ValueError):
        v.arm_angles(181, 0, 0)
    with pytest.raises(ValueError):
        v.arm_angles(-181, 0, 0)


def test_arm_bytes_match_cpp_parity_vector():
    # Same vector as exp_arm/test/test_arm_core.cpp armWire(1800, 1800, 1800), i.e. 0 deg on all joints.
    assert v.arm_angles(0, 0, 0).hex() == "aa55020607080708070835c20a"


def test_bad_crc_is_dropped():
    f = bytearray(v.velocity(1.0, 0.0))
    f[5] ^= 0x01
    frames, p = parse(bytes(f))
    assert frames == [] and p.errors == 1


def test_missing_terminator_is_dropped():
    f = bytearray(v.heartbeat(7))
    f[-1] = 0x0B
    frames, p = parse(bytes(f))
    assert frames == [] and p.errors == 1


def test_oversize_len_is_dropped():
    frames, p = parse(b"\xaa\x55\x01\xff" + b"\x00" * 10)
    assert frames == [] and p.errors == 1


def test_resync_after_garbage_and_bad_frame():
    bad = bytearray(v.heartbeat(1))
    bad[4] ^= 0xFF
    data = b"\x00\x13\xaa" + bytes(bad) + v.heartbeat(2)
    frames, p = parse(data)
    assert frames == [(v.MSG_HEARTBEAT, struct.pack(">H", 2))]
    assert p.errors == 1


def test_byte_by_byte_feed():
    p = v.FrameParser()
    out = []
    for b in v.heartbeat(300) + v.estop():
        out += p.feed(bytes([b]))
    assert [m for m, _ in out] == [v.MSG_HEARTBEAT, v.MSG_ESTOP]


def test_heartbeat_counter_wraps():
    frames, _ = parse(v.heartbeat(0x10001))
    assert struct.unpack(">H", frames[0][1]) == (1,)


def test_payload_length_limit():
    with pytest.raises(ValueError):
        v.encode_frame(0x01, b"\x00" * (v.MAX_LEN + 1))


def test_status_decoders():
    d = v.decode_drive_status(struct.pack(">ffBB", 3.5, -2.0, 0b101, 0b10))
    assert (d.pitch, d.roll, d.fault_bits, d.stall_bits) == (3.5, -2.0, 5, 2)
    a = v.decode_arm_status(struct.pack(">HHHBB", 900, 450, 0, 3, 0))
    assert (a.j1, a.j2, a.switch_bits) == (900, 450, 3)
    with pytest.raises(ValueError):
        v.decode_drive_status(b"\x00")


def test_context_and_latch_frames():
    frames, _ = parse(v.context(True, 12.5) + v.latch(True, False))
    assert frames[0] == (v.MSG_CONTEXT, struct.pack(">Bf", 1, 12.5))
    assert frames[1] == (v.MSG_LATCH, bytes([1]))
    assert parse(v.latch(False, True))[0][0][1] == bytes([2])


def test_drive_odom_roundtrip_and_parity():
    payload = struct.pack(">fff", 0.25, -0.1, 12.5)
    frame = v.encode_frame(v.MSG_DRIVE_ODOM, payload)
    p = v.FrameParser()
    out = p.feed(frame)
    assert out == [(v.MSG_DRIVE_ODOM, payload)]
    od = v.decode_drive_odom(out[0][1])
    assert (od.v_left, od.yaw_rate_dps) == (0.25, 12.5) and abs(od.v_right + 0.1) < 1e-6
    with pytest.raises(ValueError):
        v.decode_drive_odom(b"\x00" * 11)
