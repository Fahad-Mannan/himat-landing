"""Minimal MAVLink2 encoders (PARAM_SET, LANDING_TARGET) (no pymavlink: ROS entry points run under the system Python).
Verified byte-for-byte against pymavlink in test/test_mavlink_lite.py.
"""
from __future__ import annotations

import struct

MSG_ID_PARAM_SET = 23
CRC_EXTRA_PARAM_SET = 168
MAV_PARAM_TYPE_REAL32 = 9
MSG_ID_LANDING_TARGET = 149
CRC_EXTRA_LANDING_TARGET = 200
MAV_FRAME_BODY_FRD = 12
LANDING_TARGET_TYPE_VISION_FIDUCIAL = 2


def x25_crc(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def _frame_v2(seq, sysid, compid, msg_id, crc_extra, payload):
    payload = payload.rstrip(b"\x00") or b"\x00"          # MAVLink2 payload truncation
    header = struct.pack("<BBBBBB", len(payload), 0, 0, seq & 0xFF, sysid, compid) + \
        struct.pack("<I", msg_id)[:3]
    crc = x25_crc(header + payload)
    crc = x25_crc(bytes([crc_extra]), crc)
    return b"\xfd" + header + payload + struct.pack("<H", crc)


def landing_target_v2(seq, sysid, compid, time_usec, x, y, z, distance, frame=MAV_FRAME_BODY_FRD,
                      target_num=0, angle_x=0.0, angle_y=0.0, size_x=0.0, size_y=0.0,
                      q=(1.0, 0.0, 0.0, 0.0), ttype=LANDING_TARGET_TYPE_VISION_FIDUCIAL, position_valid=1):
    payload = struct.pack("<QfffffBBfff4fBB", int(time_usec), angle_x, angle_y, distance, size_x, size_y,
                          target_num, frame, x, y, z, *q, ttype, position_valid)
    return _frame_v2(seq, sysid, compid, MSG_ID_LANDING_TARGET, CRC_EXTRA_LANDING_TARGET, payload)


def param_set_v2(seq: int, sysid: int, compid: int, target_system: int, target_component: int,
                 name: str, value: float, ptype: int = MAV_PARAM_TYPE_REAL32) -> bytes:
    payload = struct.pack("<fBB16sB", float(value), target_system, target_component,
                          name.encode()[:16], ptype)
    payload = payload.rstrip(b"\x00") or b"\x00"          # MAVLink2 payload truncation
    header = struct.pack("<BBBBBB", len(payload), 0, 0, seq & 0xFF, sysid, compid) + \
        struct.pack("<I", MSG_ID_PARAM_SET)[:3]
    crc = x25_crc(header + payload)
    crc = x25_crc(bytes([CRC_EXTRA_PARAM_SET]), crc)
    return b"\xfd" + header + payload + struct.pack("<H", crc)
