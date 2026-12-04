"""Pi-side packet codec for the VEX Brain link. Spec: docs/VEX_PACKET_SPEC.md.

Frame: [0xAA][0x55][MSG_ID][LEN][PAYLOAD][CRC16_H][CRC16_L][0x0A]
CRC-16/CCITT-FALSE over MSG_ID, LEN, PAYLOAD. Big-endian fields. [ASSUMED] variant.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import List, Tuple

HEADER = b"\xaa\x55"
TERMINATOR = 0x0A
MAX_LEN = 32  # [ASSUMED]

MSG_VELOCITY = 0x01
MSG_ARM = 0x02
MSG_HEARTBEAT = 0x03  # [ASSUMED]
MSG_CONTEXT = 0x04  # [ASSUMED] Pi to EXP Brain: wheels_moving, tilt margin
MSG_LATCH = 0x05  # [ASSUMED] Pi to EXP Brain: hook gate / deck latch closed bits
MSG_DRIVE_STATUS = 0x10  # [ASSUMED]
MSG_ARM_STATUS = 0x11  # [ASSUMED]
MSG_DRIVE_ODOM = 0x14  # [ASSUMED] V5 Brain to Pi: left m/s, right m/s, gyro yaw rate deg/s
MSG_ESTOP = 0xFF

ARM_UNITS_PER_DEG = 10  # 0.1 degree units [ASSUMED]
ARM_OFFSET_DEG = 180  # wire = (deg + 180) * 10
ARM_MAX = 3600


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode_frame(msg_id: int, payload: bytes = b"") -> bytes:
    if not 0 <= msg_id <= 0xFF:
        raise ValueError("msg_id out of range")
    if len(payload) > MAX_LEN:
        raise ValueError("payload too long")
    body = bytes([msg_id, len(payload)]) + payload
    return HEADER + body + struct.pack(">H", crc16(body)) + bytes([TERMINATOR])


class FrameParser:
    """Stream parser. feed() returns complete valid (msg_id, payload) frames.

    Bad CRC, bad LEN or a missing terminator drops the frame, counts it in
    `errors`, and resyncs on the next 0xAA 0x55. Nothing invalid is returned.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.errors = 0

    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:
        self._buf += data
        out: List[Tuple[int, bytes]] = []
        while True:
            i = self._buf.find(HEADER)
            if i < 0:
                # keep a trailing 0xAA that may be half a header
                keep = 1 if self._buf[-1:] == b"\xaa" else 0
                del self._buf[: len(self._buf) - keep]
                return out
            del self._buf[:i]
            if len(self._buf) < 4:
                return out
            length = self._buf[3]
            if length > MAX_LEN:
                self.errors += 1
                del self._buf[:2]
                continue
            total = 4 + length + 3
            if len(self._buf) < total:
                return out
            frame = bytes(self._buf[:total])
            body = frame[2 : 4 + length]
            crc_ok = struct.unpack(">H", frame[4 + length : 6 + length])[0] == crc16(body)
            if crc_ok and frame[-1] == TERMINATOR:
                out.append((frame[2], frame[4 : 4 + length]))
                del self._buf[:total]
            else:
                self.errors += 1
                del self._buf[:2]


# ---- message helpers -------------------------------------------------------

def velocity(vx: float, wz: float) -> bytes:
    return encode_frame(MSG_VELOCITY, struct.pack(">ff", vx, wz))


def arm_angles(j1_deg: float, j2_deg: float, j3_deg: float) -> bytes:
    """Wire = (deg + 180) * 10, so 0..3600 covers -180..+180 deg (matches link.h / arm_core.h)."""
    vals = []
    for d in (j1_deg, j2_deg, j3_deg):
        v = round((d + ARM_OFFSET_DEG) * ARM_UNITS_PER_DEG)
        if not 0 <= v <= ARM_MAX:
            raise ValueError("joint angle out of range -180..+180 deg")
        vals.append(v)
    return encode_frame(MSG_ARM, struct.pack(">HHH", *vals))


def heartbeat(counter: int) -> bytes:
    return encode_frame(MSG_HEARTBEAT, struct.pack(">H", counter & 0xFFFF))


def context(wheels_moving: bool, tilt_margin_deg: float) -> bytes:
    """EXP Brain interlock inputs: u8 wheels_moving, float tilt margin (deg)."""
    return encode_frame(MSG_CONTEXT, struct.pack(">Bf", 1 if wheels_moving else 0, tilt_margin_deg))


def latch(hook_closed: bool, deck_closed: bool) -> bytes:
    """Latch command bits: bit0 hook gate closed, bit1 deck latch closed."""
    return encode_frame(MSG_LATCH, bytes([(1 if hook_closed else 0) | (2 if deck_closed else 0)]))


def estop() -> bytes:
    return encode_frame(MSG_ESTOP)


@dataclass
class DriveStatus:
    pitch: float
    roll: float
    fault_bits: int
    stall_bits: int


@dataclass
class ArmStatus:
    j1: int
    j2: int
    j3: int
    switch_bits: int
    fault_bits: int


@dataclass
class DriveOdom:
    v_left: float   # m/s measured, mean of the two left wheels
    v_right: float  # m/s measured, mean of the two right wheels
    yaw_rate_dps: float  # IMU gyro z, deg/s, counter-clockwise positive


def decode_drive_odom(payload: bytes) -> DriveOdom:
    if len(payload) != 12:
        raise ValueError("drive odom must be 12 bytes")
    return DriveOdom(*struct.unpack(">fff", payload))


def decode_drive_status(payload: bytes) -> DriveStatus:
    if len(payload) != 10:
        raise ValueError("drive status must be 10 bytes")
    return DriveStatus(*struct.unpack(">ffBB", payload))


def decode_arm_status(payload: bytes) -> ArmStatus:
    if len(payload) != 8:
        raise ValueError("arm status must be 8 bytes")
    return ArmStatus(*struct.unpack(">HHHBB", payload))
