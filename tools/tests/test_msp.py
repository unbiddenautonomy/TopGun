"""tglp/msp.py (I-22): the MSP over CRSF frames, checked against the vectors of firmware/test/test_msp_codec."""

import re
from pathlib import Path

from tglp import codec as c
from tglp import msp

REPO = Path(__file__).resolve().parents[2]
STATUS_EX_45 = bytes.fromhex("7d000000230001000000007800040001001a0001000200 2900".replace(" ", ""))


def _cpp_array(name: str) -> bytes:
    src = (REPO / "firmware/test/test_msp_codec/test_main.cpp").read_text()
    body = re.search(name + r"\[\d+\] = \{([^}]*)\}", src).group(1)
    return bytes(int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", body))


def test_status_ex_of_betaflight_4_5_matches_the_firmware_vector():
    data = msp.status_ex(0x02000100, 26)
    assert data == STATUS_EX_45 == _cpp_array("kStatusEx45")
    assert msp.decode_status_ex(data) == (0x02000100, 26)
    assert msp.flag_names(0x02000100, 26) == ["ANGLE", "ARM_SWITCH"]


def test_reply_and_request_frames_match_the_firmware_vectors():
    frames = msp.response_frames(msp.CMD_STATUS_EX, STATUS_EX_45, seq=0)
    assert frames == [_cpp_array("kReplyFrame")]
    assert msp.request_frame(msp.CMD_STATUS_EX, 3) == bytes.fromhex("c8077ac8ea33009604")
    (frame_type, payload), = c.CrsfParser().feed(msp.request_frame(msp.CMD_STATUS_EX, 3))
    assert frame_type == msp.TYPE_REQUEST and msp.parse_request(payload) == (msp.ADDR_RADIO, 3, msp.CMD_STATUS_EX)


def test_a_long_reply_is_split_into_58_byte_chunks_with_rising_sequence():
    data = bytes(range(60))
    frames = msp.response_frames(msp.CMD_STATUS_EX, data, seq=15)
    # The largest CRSF frame, then sync, length, type, two addresses, status, the last 5 bytes, and the CRC.
    assert [len(f) for f in frames] == [64, 6 + 5 + 1]
    parsed = [p for _, p in c.CrsfParser().feed(b"".join(frames))]
    assert [p[2] & 0x0F for p in parsed] == [15, 0]
    assert parsed[0][2] & msp.STATUS_START and not parsed[1][2] & msp.STATUS_START
    assert parsed[0][5:] + parsed[1][3:] == data


def test_newer_betaflight_tables_put_arm_switch_last():
    for count, version_fields in ((29, 3), (30, 4)):
        data = msp.status_ex(1 << (count - 1) | 1 << 2, count)
        assert len(data) == len(STATUS_EX_45) + version_fields
        assert msp.decode_status_ex(data) == (1 << (count - 1) | 1 << 2, count)
        assert msp.flag_names(1 << (count - 1) | 1 << 2, count) == ["RX_FAILSAFE", "ARM_SWITCH"]
        assert len(msp.ARMING_DISABLE_NAMES[count]) == count
    assert msp.flag_names(1 << 26, 29) == ["ALTHOLD"]
    assert msp.flag_names(1 << 28, 30) == ["AUTOPILOT"]
    assert msp.flag_names(1 << 30, 26) == ["FLAG_30"]


def test_the_app_names_the_same_flags():
    """TopGunKit's FcArmingFlags carries the Betaflight names of this module, table by table."""
    src = (REPO / "ios/TopGunKit/Sources/TopGunKit/Policy/FcArmingFlags.swift").read_text()

    def names(swift_list):
        return [n.lower() for n in re.findall(r"\.(\w+)", swift_list)]

    common = names(re.search(r"static let common: \[FcArmingFlag\] = \[([^\]]*)\]", src).group(1))
    for count, bf in msp.ARMING_DISABLE_NAMES.items():
        later = re.search(r"case %d: return common \+ \[([^\]]*)\]" % count, src)
        assert later, count
        assert common + names(later.group(1)) == [n.replace("_", "").lower() for n in bf], count
