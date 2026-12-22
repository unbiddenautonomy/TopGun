"""I-22: Betaflight's MSP over CRSF, read-only, as firmware/src/core/msp_codec.h speaks it.

A request travels in a CRSF frame of type 0x7A and the reply in frames of type 0x7B, on the same UART as the RC
frames. After the destination and origin addresses comes a status byte (bits 0-3 sequence, bit 4 first chunk,
bits 5-6 MSP version, bit 7 error) and the MSP body without its '$M' header and checksum. Source: Betaflight
src/main/telemetry/msp_shared.c and src/main/msp/msp.c (MSP_STATUS_EX) of 4.5, 2025.12 and 2026.6.
"""

from __future__ import annotations

import struct

from .crc import crc8_dvb_s2

CMD_STATUS_EX = 150
TYPE_REQUEST, TYPE_RESPONSE = 0x7A, 0x7B
ADDR_FC, ADDR_RADIO = 0xC8, 0xEA
STATUS_START, STATUS_V1, STATUS_ERROR = 0x10, 1 << 5, 0x80
REPLY_CHUNK = 58             # CRSF_FRAME_TX_MSP_FRAME_SIZE: status byte included

# armingDisableFlags_e of src/main/fc/runtime_config.h. Bits 0 to 24 are the same in every version; the count
# (ARMING_DISABLE_FLAGS_COUNT, sent in MSP_STATUS_EX) tells which table applies. ARM_SWITCH is always the last.
_COMMON = ["NO_GYRO", "FAILSAFE", "RX_FAILSAFE", "NOT_DISARMED", "BOXFAILSAFE", "RUNAWAY_TAKEOFF", "CRASH_DETECTED",
           "THROTTLE", "ANGLE", "BOOT_GRACE_TIME", "NOPREARM", "LOAD", "CALIBRATING", "CLI", "CMS_MENU", "BST", "MSP",
           "PARALYZE", "GPS", "RESC", "DSHOT_TELEM", "REBOOT_REQUIRED", "DSHOT_BITBANG", "ACC_CALIBRATION",
           "MOTOR_PROTOCOL"]
ARMING_DISABLE_NAMES = {
    26: _COMMON + ["ARM_SWITCH"],                                                  # 4.5 (MSP API 1.46)
    29: _COMMON + ["CRASHFLIP", "ALTHOLD", "POSHOLD", "ARM_SWITCH"],                # 2025.12 (1.47)
    30: _COMMON + ["CRASHFLIP", "ALTHOLD", "POSHOLD", "AUTOPILOT", "ARM_SWITCH"],   # 2026.6 (1.48)
}


def crsf_frame(frame_type: int, payload: bytes, sync: int = ADDR_FC) -> bytes:
    body = bytes([frame_type]) + payload
    return bytes([sync, len(body) + 1]) + body + bytes([crc8_dvb_s2(body)])


def request_frame(cmd: int, seq: int = 0) -> bytes:
    """What the XIAO sends: C8 07 7A C8 EA <status> 00 <cmd> <crc>."""
    return crsf_frame(TYPE_REQUEST, bytes([ADDR_FC, ADDR_RADIO, STATUS_START | STATUS_V1 | (seq & 0x0F), 0, cmd]))


def parse_request(payload: bytes) -> tuple[int, int, int] | None:
    """(origin, seq, cmd) of a 0x7A payload as CrsfCodec returns it (after the type byte), or None."""
    if len(payload) < 5:
        return None
    status = payload[2]
    if not status & STATUS_START or (status >> 5) & 0x03 != 1:
        return None
    return payload[1], status & 0x0F, payload[4]


def response_frames(cmd: int, data: bytes, seq: int, dest: int = ADDR_RADIO, error: bool = False) -> list[bytes]:
    """Betaflight's sendMspReply: the first chunk carries status, size and command, later chunks status only."""
    out = []
    first = True
    rest = data
    while first or rest:
        status = (seq & 0x0F) | STATUS_V1
        if first:
            status |= STATUS_START | (STATUS_ERROR if error else 0)
            head = bytes([status, len(data), cmd])
        else:
            head = bytes([status])
        room = REPLY_CHUNK - len(head)
        chunk, rest = rest[:room], rest[room:]
        out.append(crsf_frame(TYPE_RESPONSE, bytes([dest, ADDR_FC]) + head + chunk))
        seq = (seq + 1) & 0x0F
        first = False
    return out


def status_ex(flags: int, count: int = 26, load_pct10: int = 120, extra_mode_bytes: bytes = b"\x00",
              reboot_required: bool = False) -> bytes:
    """An MSP_STATUS_EX reply. 2025.12 and 2026.6 append fields after the CPU temperature; they are not read."""
    head = struct.pack("<HHHIBHBB", 125, 0, 0x0023, 0x00000001, 0, load_pct10, 4, 0)
    tail = struct.pack("<BIBH", count, flags & 0xFFFFFFFF, 1 if reboot_required else 0, 41)
    if count >= 29:
        tail += struct.pack("<HB", 0, 4)            # 2025.12: spare u16, rate profile count
    if count >= 30:
        tail += b"\x03"                             # 2026.6: battery profile count
    return head + bytes([len(extra_mode_bytes)]) + extra_mode_bytes + tail


def decode_status_ex(data: bytes) -> tuple[int, int]:
    """(arming-disable flags, flag count), as decodeStatusEx reads them."""
    n = data[15]
    at = 16 + n
    count = data[at]
    flags = struct.unpack_from("<I", data, at + 1)[0]
    return flags, count


def flag_names(flags: int, count: int) -> list[str]:
    names = ARMING_DISABLE_NAMES.get(count)
    return [(names[i] if names and i < len(names) else f"FLAG_{i}") for i in range(32) if flags >> i & 1]
