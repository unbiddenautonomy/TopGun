#!/usr/bin/env python3
"""Convert a .TGV microSD recording (blueprint 5.7) to a Motion-JPEG .avi without re-encoding.

The container is append-only and little-endian:
  file header  "TGV1", width u16, height u16, reserved u32, boot_id u32          16 bytes
  record       "TGFR", capture_ts_ms u32, len u32, then len bytes of JPEG          12 + len bytes

The tool scans for "TGFR" markers instead of trusting the file length, so a wrong FAT directory length,
a cut-off tail, or a damaged record still yields every complete frame. A record counts only when its JPEG
starts with FF D8 and ends with FF D9.

Usage: tgv_recover.py in.TGV out.avi
"""

from __future__ import annotations

import argparse
import statistics
import struct
import sys
from dataclasses import dataclass
from pathlib import Path

HEADER_MAGIC = b"TGV1"
RECORD_MAGIC = b"TGFR"
HEADER_LEN = 16
RECORD_HEADER_LEN = 12
MAX_FRAME = 357000


@dataclass
class TgvFrame:
    capture_ts_ms: int
    jpeg: bytes


@dataclass
class TgvScan:
    width: int
    height: int
    boot_id: int
    frames: list[TgvFrame]
    skipped: int          # markers whose record was cut off or was not a whole JPEG
    header_ok: bool


def scan(data: bytes) -> TgvScan:
    width = height = boot_id = 0
    header_ok = data[:4] == HEADER_MAGIC and len(data) >= HEADER_LEN
    pos = 0
    if header_ok:
        width, height, _, boot_id = struct.unpack_from("<HHII", data, 4)
        pos = HEADER_LEN
    frames: list[TgvFrame] = []
    skipped = 0
    while True:
        pos = data.find(RECORD_MAGIC, pos)
        if pos < 0:
            break
        if pos + RECORD_HEADER_LEN > len(data):
            skipped += 1
            break
        ts, length = struct.unpack_from("<II", data, pos + 4)
        start = pos + RECORD_HEADER_LEN
        end = start + length
        if 0 < length <= MAX_FRAME and end <= len(data) and data[start:start + 2] == b"\xFF\xD8" \
                and data[end - 2:end] == b"\xFF\xD9":
            frames.append(TgvFrame(ts, data[start:end]))
            pos = end
        else:
            skipped += 1
            pos += 4
    if not header_ok and frames:
        width, height = jpeg_size(frames[0].jpeg)
    return TgvScan(width, height, boot_id, frames, skipped, header_ok)


def jpeg_size(jpeg: bytes) -> tuple[int, int]:
    """Width and height from the first SOF marker, or (0, 0)."""
    i = 2
    while i + 9 < len(jpeg):
        if jpeg[i] != 0xFF:
            i += 1
            continue
        marker = jpeg[i + 1]
        if marker in (0xC0, 0xC1, 0xC2):
            h, w = struct.unpack_from(">HH", jpeg, i + 5)
            return w, h
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        (seg_len,) = struct.unpack_from(">H", jpeg, i + 2)
        i += 2 + seg_len
    return 0, 0


def frame_interval_us(frames: list[TgvFrame]) -> int:
    deltas = [(b.capture_ts_ms - a.capture_ts_ms) & 0xFFFFFFFF for a, b in zip(frames, frames[1:])]
    deltas = [d for d in deltas if 0 < d < 2000]
    return int(statistics.median(deltas) * 1000) if deltas else 50000


def _chunk(fourcc: bytes, payload: bytes) -> bytes:
    pad = b"\x00" if len(payload) % 2 else b""
    return fourcc + struct.pack("<I", len(payload)) + payload + pad


def _list(kind: bytes, payload: bytes) -> bytes:
    return b"LIST" + struct.pack("<I", len(payload) + 4) + kind + payload


def write_avi(frames: list[TgvFrame], width: int, height: int, out: Path) -> None:
    """AVI 1.0 with one MJPG video stream and an idx1 index. Frames are copied byte for byte."""
    us = frame_interval_us(frames)
    n = len(frames)
    max_size = max((len(f.jpeg) for f in frames), default=0)
    avih = struct.pack("<IIIIIIIIII4I", us, max_size * max(1, 1000000 // max(us, 1)), 0, 0x10, n, 0, 1,
                       max_size, width, height, 0, 0, 0, 0)
    rate, scale = 1000000, us
    strh = struct.pack("<4s4sIHHIIIIIIIIhhhh", b"vids", b"MJPG", 0, 0, 0, 0, scale, rate, 0, n, max_size,
                       0xFFFFFFFF, 0, 0, 0, width, height)
    strf = struct.pack("<IiiHH4sIiiII", 40, width, height, 1, 24, b"MJPG", width * height * 3, 0, 0, 0, 0)
    hdrl = _list(b"hdrl", _chunk(b"avih", avih) + _list(b"strl", _chunk(b"strh", strh) + _chunk(b"strf", strf)))
    movi_body = bytearray()
    index = bytearray()
    for f in frames:
        offset = 4 + len(movi_body)        # from the "movi" fourcc
        movi_body += _chunk(b"00dc", f.jpeg)
        index += b"00dc" + struct.pack("<III", 0x10, offset, len(f.jpeg))
    movi = _list(b"movi", bytes(movi_body))
    body = b"AVI " + hdrl + movi + _chunk(b"idx1", bytes(index))
    out.write_bytes(b"RIFF" + struct.pack("<I", len(body)) + body)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input")
    ap.add_argument("output")
    args = ap.parse_args(argv)
    data = Path(args.input).read_bytes()
    result = scan(data)
    if not result.frames:
        print(f"{args.input}: no complete frames found", file=sys.stderr)
        return 1
    write_avi(result.frames, result.width, result.height, Path(args.output))
    span = (result.frames[-1].capture_ts_ms - result.frames[0].capture_ts_ms) / 1000.0
    print(f"{len(result.frames)} frames, {result.width}x{result.height}, {span:.1f} s, "
          f"{result.skipped} damaged or cut-off records skipped, header {'ok' if result.header_ok else 'missing'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
