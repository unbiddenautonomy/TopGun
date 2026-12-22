"""Suite 3 and the Python part of suite 4 (blueprint 7.2): the TGLP codec against the golden vectors of 3.1.7,
and the C++ and Swift fixture files against the same bytes."""

import re
from pathlib import Path

import pytest

from tglp import codec as c
from tglp import crc8_dvb_s2, crc16_ccitt_false
from tglp import vectors as v

REPO = Path(__file__).resolve().parents[2]


def test_crc_check_values():
    assert crc16_ccitt_false(v.CRC16_CHECK[0]) == v.CRC16_CHECK[1]
    assert crc8_dvb_s2(v.CRC8_CHECK[0]) == v.CRC8_CHECK[1]


@pytest.mark.parametrize("name,msg,sid,seq,ts,expected", v.CONTROL_VECTORS, ids=[x[0] for x in v.CONTROL_VECTORS])
def test_control_vector_encode_decode(name, msg, sid, seq, ts, expected):
    assert c.encode(msg, sid, seq, ts) == expected
    header, decoded = c.decode(expected)
    assert decoded == msg
    assert (header.session_id, header.seq, header.timestamp_ms) == (sid, seq, ts)
    assert header.payload_len == len(expected) - c.MIN_DATAGRAM


def test_video_chunk_vector():
    chunk, sid, seq, ts, head, crc = v.VIDEO_CHUNK_VECTOR
    dgram = c.encode_video_chunk(sid, seq, ts, chunk)
    assert dgram[:26] == head
    assert dgram[-2:] == crc.to_bytes(2, "little")
    assert len(dgram) == 26 + 1400 + 2
    header, back = c.decode_video_chunk(dgram)
    assert (back.frame_id, back.chunk_idx, back.chunk_count, back.frame_len, back.capture_ts_ms) == (0x42, 0, 15, 20480, 987654)
    # The data bytes are outside the CRC.
    changed = bytearray(dgram)
    changed[100] ^= 0xFF
    c.decode_video_chunk(bytes(changed))


def test_crsf_vectors():
    for us, ticks in v.CRSF_TICKS:
        assert c.crsf_us_to_ticks(us) == ticks
    for name, channels, expected in v.CRSF_RC_VECTORS:
        assert c.crsf_rc_frame(channels) == expected, name
        assert [c.crsf_ticks_to_us(t) for t in c.crsf_rc_ticks(expected[3:25])] == channels
    t = v.CRSF_TELEMETRY_VECTORS
    assert c.crsf_battery(*t["battery"][0]) == t["battery"][1]
    assert c.crsf_attitude(*t["attitude"][0]) == t["attitude"][1]
    assert c.crsf_flight_mode(t["mode_disarmed"][0]) == t["mode_disarmed"][1]
    assert c.crsf_flight_mode(t["mode_armed"][0]) == t["mode_armed"][1]
    assert c.crsf_baro(t["baro"][0]) == t["baro"][1]


def test_crsf_parser_resyncs_after_garbage_and_bad_crc():
    good = v.CRSF_TELEMETRY_VECTORS["battery"][1]
    bad = bytearray(v.CRSF_TELEMETRY_VECTORS["attitude"][1])
    bad[-1] ^= 0x55
    p = c.CrsfParser()
    frames = p.feed(b"\x00\x13" + bytes(bad) + good[:5])
    frames += p.feed(good[5:] + v.CRSF_RC_VECTORS[0][2])
    assert [f[0] for f in frames] == [c.CRSF_TYPE_BATTERY, c.CRSF_TYPE_RC]
    assert p.crc_errors == 1


def test_dshot_vectors():
    for value, frame in v.DSHOT_FRAMES:
        assert c.dshot_frame(value) == frame
    for u, value in v.DSHOT_THROTTLE:
        assert c.dshot_value_from_throttle(u) == value


@pytest.mark.parametrize("mutate,reason", [
    (lambda b: b[:15], "drop_short"),
    (lambda b: b + bytes(300), "drop_short"),
    (lambda b: b"XG" + b[2:], "drop_magic"),
    (lambda b: b[:2] + b"\x02" + b[3:], "drop_version"),
    (lambda b: b[:3] + b"\x7F" + b[4:], "drop_type"),
    (lambda b: b[:12] + b"\x0D\x00" + b[14:], "drop_len"),
    (lambda b: b[:-1] + bytes([b[-1] ^ 1]), "drop_crc"),
])
def test_receiver_steps(mutate, reason):
    good = v.CONTROL_VECTORS[3][5]   # COMMAND
    with pytest.raises(c.CodecError) as e:
        c.decode(mutate(good), accept=c.APP_TO_DRONE)
    assert e.value.reason == reason


def test_reserved_fields_and_bits_are_rejected():
    sp = c.Setpoint(flags=0x10)
    with pytest.raises(c.CodecError) as e:
        c.decode(c.encode(sp, 1, 1, 1))
    assert e.value.reason == "drop_reserved"
    cmd = bytearray(v.CONTROL_VECTORS[3][5])
    cmd[15] = 1   # cmd_flags
    body = bytes(cmd[:-2])
    cmd[-2:] = crc16_ccitt_false(body).to_bytes(2, "little")
    with pytest.raises(c.CodecError) as e:
        c.decode(bytes(cmd))
    assert e.value.reason == "drop_reserved"


def test_drone_types_are_refused_on_the_drone_port():
    with pytest.raises(c.CodecError) as e:
        c.decode(v.CONTROL_VECTORS[4][5], accept=c.APP_TO_DRONE)
    assert e.value.reason == "drop_type"


def test_video_checks():
    jpeg = b"\xFF\xD8" + bytes(range(256)) * 20 + b"\xFF\xD9"
    chunks = c.split_frame(jpeg, 7, 1234)
    assert [len(x.data) for x in chunks] == [1400, 1400, 1400, 1400 + 0][:3] + [len(jpeg) - 4200]
    dgrams = [c.encode_video_chunk(1, i, 1, x) for i, x in enumerate(chunks)]
    asm = c.FrameAssembler()
    out = [asm.push(c.decode_video_chunk(d)[1]) for d in reversed(dgrams)]
    assert out[-1] == jpeg and out[:-1] == [None] * 3
    # A wrong chunk_count for the frame length is refused.
    bad = c.VideoChunk(7, 0, 5, len(jpeg), 1, chunks[0].data)
    with pytest.raises(c.CodecError):
        c.decode_video_chunk(c.encode_video_chunk(1, 9, 1, bad))
    # A last chunk of the wrong length is refused.
    short = c.VideoChunk(7, 3, 4, len(jpeg), 1, chunks[3].data[:-1])
    with pytest.raises(c.CodecError):
        c.decode_video_chunk(c.encode_video_chunk(1, 9, 1, short))


def test_assembler_rejects_non_jpeg_and_counts_incomplete():
    asm = c.FrameAssembler()
    for x in c.split_frame(b"\x00" * 3000, 1, 0):
        assert asm.push(x) is None
    assert asm.bad_jpeg == 1
    first = c.split_frame(b"\xFF\xD8" + bytes(3000) + b"\xFF\xD9", 2, 0)
    asm.push(first[0])
    second = c.split_frame(b"\xFF\xD8" + bytes(10) + b"\xFF\xD9", 3, 0)
    assert asm.push(second[0]) is not None
    assert asm.incomplete == 1


def test_seq_newer_wraps():
    assert c.seq_newer(1, 0) and c.seq_newer(0, 0xFFFF) and not c.seq_newer(5, 5) and not c.seq_newer(0x8005, 5)


def test_parameter_table_matches_firmware_defaults():
    p = c.PARAMS
    assert len(p) == 43 and sorted(p) == list(range(1, 44))
    assert p[8].default("split") == 2300 and p[8].default("single") == 2600
    assert p[17].valid(16000) and not p[17].valid(15000)
    assert p[38].applies_to("split") and not p[38].applies_to("single")
    # The firmware ParamStore table carries the same names, defaults, and ranges.
    src = (REPO / "firmware/src/core/param_store.cpp").read_text()
    rows = re.findall(r'\{(\d+), "(\w+)", (-?\d+), (-?\d+), (-?\d+), (-?\d+),', src)
    assert len(rows) == 43
    for pid, name, d_split, d_single, lo, hi in rows:
        d = p[int(pid)]
        assert (d.name, d.default_split, d.default_single, d.lo, d.hi) == (name, int(d_split), int(d_single), int(lo), int(hi))


def _cpp_arrays(text):
    out = {}
    for name, body in re.findall(r"const uint8_t (k\w+)\[\d+\] = \{([^}]*)\}", text):
        out[name] = bytes(int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", body))
    return out


def test_cpp_fixture_file_matches_python_vectors():
    arrays = _cpp_arrays((REPO / "firmware/lib/tg_testkit/golden_vectors.cpp").read_text())
    names = {"HELLO": "kHello", "HEARTBEAT": "kHeartbeat", "SETPOINT": "kSetpoint", "COMMAND": "kCommand",
             "COMMAND_ACK": "kCommandAck", "EVENT": "kEvent"}
    for name, _, _, _, _, expected in v.CONTROL_VECTORS:
        assert arrays[names[name]] == expected, name
    assert arrays["kVideoHeader"] == v.VIDEO_CHUNK_VECTOR[4]
    rc = {"disarmed": "kRcDisarmed", "armed idle": "kRcArmedIdle", "flight": "kRcFlight", "gyro cal": "kRcGyroCal"}
    for name, _, expected in v.CRSF_RC_VECTORS:
        assert arrays[rc[name]] == expected
    t = v.CRSF_TELEMETRY_VECTORS
    assert arrays["kTlmBattery"] == t["battery"][1]
    assert arrays["kTlmAttitude"] == t["attitude"][1]
    assert arrays["kTlmModeDisarmed"] == t["mode_disarmed"][1]
    assert arrays["kTlmModeArmed"] == t["mode_armed"][1]
    assert arrays["kTlmBaro"] == t["baro"][1]


def test_swift_fixture_file_matches_python_vectors():
    path = REPO / "ios/TopGunKit/Sources/TopGunKit/Protocol/GoldenVectors.swift"
    text = path.read_text()
    arrays = {}
    for name, body in re.findall(r"static let (\w+): \[UInt8\] = \[([^\]]*)\]", text):
        arrays[name] = bytes(int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", body))
    names = {"HELLO": "hello", "HEARTBEAT": "heartbeat", "SETPOINT": "setpoint", "COMMAND": "command",
             "COMMAND_ACK": "commandAck", "EVENT": "event"}
    for name, _, _, _, _, expected in v.CONTROL_VECTORS:
        assert arrays[names[name]] == expected, name
    assert arrays["videoHeader"] == v.VIDEO_CHUNK_VECTOR[4]


def test_crsf_baro_packing_matches_betaflight():
    assert c.crsf_alt_packed(12) == 10012
    assert c.crsf_alt_packed(-10000) == 0 and c.crsf_alt_packed(-10001) == 0     # -1000 m and below
    assert c.crsf_alt_packed(22767) == 0x7FFF                                     # last decimetre value
    assert c.crsf_alt_packed(22768) == 0x8000 | 2277                              # then whole metres
    assert c.crsf_alt_packed(10 ** 7) == 0x8000 | 0x7FFE
    for alt_dm in (-9999, -15, 0, 12, 3000, 22767, 22768, 50000):
        p = c.crsf_baro(alt_dm, vario_cm_s=0)[3:-1]
        assert len(p) == 3
        got = c.crsf_baro_alt_cm(p)
        assert abs(got - alt_dm * 10) <= (5 if alt_dm + 10000 < 0x8000 else 50) * 10
    assert [c.crsf_vario_packed(v) for v in (0, 100, -100, 500, 10 ** 6, -(10 ** 6))] == [0, 27, -27, 69, 127, -128]


def test_app_parameter_rows_match_the_table():
    """The app's ParamDef rows (SettingsView.swift) carry the same ids, names, ranges, and flags as the table."""
    src = (REPO / "ios/TopGun/TopGun/UI/SettingsView.swift").read_text()
    rows = re.findall(r'ParamDef\(id: (\d+), name: "(\w+)", min: (-?\d+), max: (-?\d+), live: (true|false), '
                      r'rebootNeeded: (true|false), onlyOn: (nil|\.splitFC|\.singleESP32)\)', src)
    assert len(rows) == len(c.PARAMS)
    for pid, name, lo, hi, live, reboot, only in rows:
        d = c.PARAMS[int(pid)]
        assert (d.name, d.lo, d.hi) == (name, int(lo), int(hi)), name
        assert (live == "true") == (d.live is True), name
        assert (reboot == "true") == (d.live == "boot"), name
        assert {"nil": "B", ".splitFC": "S", ".singleESP32": "1"}[only] == d.target, name


def test_event_codes_match_firmware_and_app():
    """Event codes agree in core/tg_types.h, tglp/codec.py, and TopGunKit's EventCode (consecutive from 1)."""
    fw = dict((n, int(v, 16)) for n, v in re.findall(
        r"(\w+) = (0x[0-9A-Fa-f]{4})", (REPO / "firmware/src/core/tg_types.h").read_text().split("namespace event_code")[1].split("}")[0]))
    assert fw == {e.name: int(e) for e in c.EventCode}
    swift = (REPO / "ios/TopGunKit/Sources/TopGunKit/Protocol/Enums.swift").read_text()
    body = re.search(r"enum EventCode: UInt16, Sendable, CaseIterable \{\s*case (.*?)\n\}", swift, re.S).group(1)
    names = [n.strip().split(" ")[0] for n in body.replace("\n", " ").split(",")]
    assert "case stateChange = 1," in swift and len(names) == len(c.EventCode)
    assert [n.lower() for n in names] == [e.name.replace("_", "").lower() for e in sorted(c.EventCode)]
