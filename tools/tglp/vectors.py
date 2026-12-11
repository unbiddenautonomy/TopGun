"""The golden vectors of blueprint 3.1.7, with the field values that produce them.

The same byte strings live in firmware/lib/tg_testkit/golden_vectors.cpp and in
ios/TopGunKit/Sources/TopGunKit/Protocol/GoldenVectors.swift. A change here is a protocol change.
"""

from __future__ import annotations

from .codec import (ARM_TOKEN, Command, CommandAck, CommandId, Event, Heartbeat, Hello, Setpoint, VideoChunk)


def _hex(text: str) -> bytes:
    return bytes.fromhex(text.replace("\n", " "))


CRC16_CHECK = (b"123456789", 0x29B1)
CRC8_CHECK = (b"123456789", 0xBC)

# (name, message, session_id, seq, ts_ms, expected bytes)
CONTROL_VECTORS = [
    ("HELLO",
     Hello(proto_min=1, proto_max=1, app_caps=0x000B, session_nonce=0xC0FFEE01, video_rx_port=50123,
           video_profile_req=1, app_build=100),
     0, 0, 1000,
     _hex("54 47 01 01 00 00 00 00 E8 03 00 00 10 00 01 01 0B 00 01 EE FF C0 CB C3 01 00 64 00 00 00 8C 4D")),
    ("HEARTBEAT",
     Heartbeat(rtt_ms=18, telem_loss_permille=0, video_fps_x10=198, video_drop_permille=12, app_flags=0x0081,
               phone_batt_pct=87),
     0x1A2B, 7, 123400,
     _hex("54 47 01 02 2B 1A 07 00 08 E2 01 00 0C 00 12 00 00 00 C6 00 0C 00 81 00 57 00 92 B6")),
    ("SETPOINT",
     Setpoint(roll_cmd=500, pitch_cmd=-250, yaw_rate_cmd=300, throttle_cmd=1500, source=1, flags=0x05,
              track_age_ms=0xFFFF, track_quality=0, assist_submode=0),
     0x1A2B, 258, 123456,
     _hex("54 47 01 03 2B 1A 02 01 40 E2 01 00 10 00 F4 01 06 FF 2C 01 DC 05 01 05 FF FF 00 00 00 00 F3 0A")),
    ("COMMAND",
     Command(cmd_id=CommandId.ARM, cmd_seq=42, arg0=ARM_TOKEN, arg1=0),
     0x1A2B, 3, 123000,
     _hex("54 47 01 04 2B 1A 03 00 78 E0 01 00 0C 00 01 00 2A 00 21 4D 52 41 00 00 00 00 50 9B")),
    ("COMMAND_ACK",
     CommandAck(cmd_id=CommandId.ARM, result=0, cmd_seq=42, value=0, state_after=3, prearm_fail_mask=0),
     0x1A2B, 5, 5000,
     _hex("54 47 01 84 2B 1A 05 00 88 13 00 00 0C 00 01 00 2A 00 00 00 00 00 03 00 00 00 AA 4D")),
    ("EVENT",
     Event(event_code=0x0001, severity=1, arg_count=3, arg0=2, arg1=3, arg2=4),
     0x1A2B, 9, 5001,
     _hex("54 47 01 85 2B 1A 09 00 89 13 00 00 10 00 01 00 01 03 02 00 00 00 03 00 00 00 04 00 00 00 42 2A")),
]

# VIDEO_CHUNK: the first 26 bytes, then 1400 data bytes, then CRC 0x767F. The data bytes do not enter the CRC.
VIDEO_CHUNK_VECTOR = (
    VideoChunk(frame_id=0x0042, chunk_idx=0, chunk_count=15, frame_len=20480, capture_ts_ms=987654,
               data=bytes(1400)),
    0x1A2B, 900, 987700,
    _hex("54 47 01 A0 2B 1A 84 03 34 12 0F 00 84 05 42 00 00 0F 00 50 00 00 06 12 0F 00"),
    0x767F,
)

CRSF_TICKS = [(988, 172), (1000, 191), (1050, 271), (1250, 591), (1297, 667), (1500, 992), (1800, 1472),
              (1810, 1488), (2000, 1792), (2012, 1811)]

_REST = [1500] * 8
CRSF_RC_VECTORS = [
    ("disarmed", [1500, 1500, 988, 1500, 1000, 1800, 1000, 1000] + _REST,
     _hex("C8 18 16 E0 03 1F 2B C0 F7 0B E0 FE E2 17 E0 03 1F F8 C0 07 3E F0 81 0F 7C C4")),
    ("armed idle", [1500, 1500, 988, 1500, 1800, 1800, 1000, 1000] + _REST,
     _hex("C8 18 16 E0 03 1F 2B C0 07 5C E0 FE E2 17 E0 03 1F F8 C0 07 3E F0 81 0F 7C 78")),
    ("flight", [1571, 1464, 1297, 1575, 1800, 1800, 1000, 1000] + _REST,
     _hex("C8 18 16 51 34 DD A6 B0 08 5C E0 FE E2 17 E0 03 1F F8 C0 07 3E F0 81 0F 7C 2F")),
    ("gyro cal", [1500, 988, 988, 988, 1000, 1800, 1000, 1000] + _REST,
     _hex("C8 18 16 E0 63 05 2B 58 F1 0B E0 FE E2 17 E0 03 1F F8 C0 07 3E F0 81 0F 7C EA")),
]

CRSF_TELEMETRY_VECTORS = {
    "battery": ((74, 51, 123, 60), _hex("C8 0A 08 00 4A 00 33 00 00 7B 3C 60")),
    "attitude": ((1000, -500, 10000), _hex("C8 08 1E 03 E8 FE 0C 27 10 4B")),
    "mode_disarmed": ("STAB*", _hex("C8 08 21 53 54 41 42 2A 00 B1")),
    "mode_armed": ("STAB", _hex("C8 07 21 53 54 41 42 00 4C")),
    "baro": (12, _hex("C8 04 09 27 1C 64")),
}

DSHOT_FRAMES = [(0, 0x0000), (48, 0x0606), (158, 0x13CE), (1046, 0x82C6), (2047, 0xFFEE)]
DSHOT_THROTTLE = [(0.055, 158), (0.5, 1048), (0.8, 1647), (1.0, 2047)]
