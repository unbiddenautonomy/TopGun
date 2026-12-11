"""CRC functions of TGLP v1 (3.1.2) and CRSF (4.5)."""

from __future__ import annotations


def _crc16_table() -> list[int]:
    table = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
        table.append(c)
    return table


def _crc8_table(poly: int) -> list[int]:
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        table.append(c)
    return table


_CRC16 = _crc16_table()
_CRC8_D5 = _crc8_table(0xD5)


def crc16_ccitt_false(data: bytes | bytearray | memoryview, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE: polynomial 0x1021, initial 0xFFFF, no reflection, no final XOR."""
    for b in bytes(data):
        crc = ((crc << 8) & 0xFFFF) ^ _CRC16[((crc >> 8) ^ b) & 0xFF]
    return crc


def crc8_dvb_s2(data: bytes | bytearray | memoryview, crc: int = 0) -> int:
    """CRC-8 DVB-S2: polynomial 0xD5, initial 0x00. CRSF frames use it over type and payload."""
    for b in bytes(data):
        crc = _CRC8_D5[crc ^ b]
    return crc
