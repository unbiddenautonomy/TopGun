"""TGLP v1 codec (blueprint 3.1.2 to 3.1.6), CRSF frames (4.5), and DShot frames (4.4).

Every multi-byte TGLP field is little-endian. CRSF telemetry payloads are big-endian.
The C++ codec in firmware/src/core and the Swift codec in ios/TopGunKit encode the same bytes;
tests/test_codec_vectors.py checks this module against the golden vectors of 3.1.7.
"""

from __future__ import annotations

import enum
import math
import struct
from dataclasses import dataclass, field, fields
from typing import ClassVar

from .crc import crc16_ccitt_false, crc8_dvb_s2

MAGIC = b"TG"
PROTO_VERSION = 1
HEADER_LEN = 14
CRC_LEN = 2
MIN_DATAGRAM = HEADER_LEN + CRC_LEN
MAX_DATAGRAM = 256
VIDEO_SUBHEADER_LEN = 12
VIDEO_HEADER_TOTAL = HEADER_LEN + VIDEO_SUBHEADER_LEN
VIDEO_CHUNK_DATA_MAX = 1400
MAX_VIDEO_FRAME_LEN = 357000

CONTROL_PORT = 47800
VIDEO_PORT = 47801

ARM_TOKEN = 0x41524D21
REBOOT_TOKEN = 0x52424F54


class MsgType(enum.IntEnum):
    HELLO = 0x01
    HEARTBEAT = 0x02
    SETPOINT = 0x03
    COMMAND = 0x04
    HELLO_ACK = 0x81
    TELEMETRY = 0x82
    STATUS = 0x83
    COMMAND_ACK = 0x84
    EVENT = 0x85
    VIDEO_CHUNK = 0xA0


class FlightState(enum.IntEnum):
    BOOT = 0
    CALIBRATING = 1
    DISARMED_SAFE = 2
    ARMED_IDLE = 3
    MANUAL_FLIGHT = 4
    ASSISTED_TRACKING = 5
    FAILSAFE_HOLD_OR_DESCEND = 6
    EMERGENCY_DISARMED = 7


class Reason(enum.IntEnum):
    NONE = 0
    BOOT_OK = 1
    CAL_DONE = 2
    CMD_CALIBRATE = 3
    CMD_ARM = 4
    CMD_DISARM = 5
    IDLE_TIMEOUT = 6
    TAKEOFF_THROTTLE = 7
    LANDED_STICK = 8
    CMD_MODE_ASSIST = 9
    CMD_MODE_MANUAL = 10
    TRACK_LOST = 11
    PILOT_OVERRIDE = 12
    LINK_DEGRADED = 13
    LINK_LOSS = 14
    LINK_RECOVERED = 15
    LOW_BATT_LAND = 16
    CMD_LAND = 17
    CMD_RESUME = 18
    DESCEND_COMPLETE = 19
    TOUCHDOWN = 20
    RESOURCE_CRITICAL = 21
    CMD_ESTOP = 22
    VBAT_CRITICAL = 23
    IMU_FAULT = 24
    FC_LINK_FAULT = 25
    TILT_LIMIT = 26
    CTRL_WDT = 27
    INIT_FAULT = 28
    FC_ARM_REFUSED = 29
    CMD_CLEAR_EMERGENCY = 30
    CMD_REBOOT = 31
    MOTOR_OUT_FAULT = 32
    CAL_TIMEOUT = 33


class CommandId(enum.IntEnum):
    ARM = 0x01
    DISARM = 0x02
    ESTOP = 0x03
    SET_MODE = 0x04
    LAND = 0x05
    RESUME = 0x06
    CALIBRATE = 0x07
    SET_VIDEO_PROFILE = 0x08
    SD_RECORD = 0x09
    SET_PARAM = 0x0A
    GET_PARAM = 0x0B
    SAVE_PARAMS = 0x0C
    CLEAR_EMERGENCY = 0x0D
    REBOOT = 0x0E


class CommandResult(enum.IntEnum):
    OK = 0
    ERR_STATE = 1
    ERR_ARG = 2
    ERR_UNSUPPORTED = 3
    ERR_PREARM = 4
    ERR_BUSY = 5
    ERR_TOKEN = 6
    ERR_STORAGE = 7


class SetpointSource(enum.IntEnum):
    NONE = 0
    TOUCH = 1
    GESTURE = 2
    ASSIST_PLANNER = 3
    GAMEPAD = 4
    SCRIPT_TEST = 5


class SdState(enum.IntEnum):
    NO_SLOT = 0
    NO_CARD = 1
    IDLE = 2
    RECORDING = 3
    PAUSED_OVERLOAD = 4
    ERROR = 5


class EventCode(enum.IntEnum):
    STATE_CHANGE = 0x0001
    DEGRADE_CHANGE = 0x0002
    FAULT_RAISED = 0x0003
    FAULT_CLEARED = 0x0004
    SD_STATE = 0x0005
    VIDEO_PROFILE = 0x0006
    SESSION = 0x0007
    PREARM_FAIL = 0x0008
    FC_ARM_REFUSED = 0x0009
    CAL_RESULT = 0x000A
    PARAM_CHANGED = 0x000B
    BATTERY = 0x000C
    BOOT_INFO = 0x000D
    CTRL_OVERRUN = 0x000E
    THR_CEILING = 0x000F
    CAM_ZOOM = 0x0010        # I-25: arg0 zoom in effect, arg1 capture_ts_ms of its first frame, arg2 CamZoomResult
    STANDOFF = 0x0011        # I-9: arg0 StandoffLevel, arg1 forward range in mm (-1 without a reading)


class StandoffLevel(enum.IntEnum):
    """I-9: what the forward rangefinder lets assisted flight do (arg0 of EVENT STANDOFF)."""
    CLEAR = 0        # 1.5 m or more ahead: no limit
    HOLD = 1         # under 1.5 m: no forward pitch
    BACK_OFF = 2     # under 1.0 m: a small backward pitch
    FAULT = 3        # no fresh reading: treated as HOLD


class CamZoomResult(enum.IntEnum):
    OK = 0
    UNSUPPORTED = 1
    SENSOR_ERROR = 2


class Severity(enum.IntEnum):
    INFO = 1
    WARNING = 2
    ERROR = 3


class HelloResult(enum.IntEnum):
    OK = 0
    BUSY = 1
    VERSION = 2


class SpFlag(enum.IntFlag):
    THR_RELATIVE = 1 << 0
    TRACK_VALID = 1 << 1
    PILOT_PRESENT = 1 << 2
    HOLD_REQUEST = 1 << 3
    ESTOP = 1 << 7


SP_FLAG_RESERVED = 0x70


class AppFlag(enum.IntFlag):
    APP_FOREGROUND = 1 << 0
    RECORDING_LOCAL = 1 << 1
    TRACKER_LOCKED = 1 << 2
    GESTURES_ENABLED = 1 << 3
    THERMAL_SERIOUS = 1 << 4
    THERMAL_CRITICAL = 1 << 5
    LOW_PHONE_BATTERY = 1 << 6
    PILOT_TOUCH_PRESENT = 1 << 7


APP_FLAG_RESERVED = 0xFF00
APP_CAPS_RESERVED = 0xFFC0


class StatusFlag(enum.IntFlag):
    LINK_OK = 1 << 0
    VEHICLE_HEALTHY = 1 << 1
    CALIBRATED = 1 << 2
    MOTORS_LIVE = 1 << 3
    AIRBORNE = 1 << 4
    HOVER_VALID = 1 << 5
    BATT_WARN = 1 << 6
    BATT_LAND = 1 << 7
    FS_PHASE_HOLD = 1 << 8
    FS_PHASE_DESCEND = 1 << 9
    THR_CEILING_ACTIVE = 1 << 10
    ASSIST_LIMITS_ACTIVE = 1 << 11
    SETPOINT_STALE = 1 << 12
    PHYS_CTRL_ACTIVE = 1 << 13
    FAULT_LATCHED = 1 << 14
    BENCH_MODE = 1 << 15


class Prearm(enum.IntFlag):
    LINK_NOT_FRESH = 1 << 0
    THROTTLE_NOT_LOW = 1 << 1
    NOT_CALIBRATED = 1 << 2
    TILT_TOO_HIGH = 1 << 3
    VBAT_TOO_LOW = 1 << 4
    FAULT_ACTIVE = 1 << 5
    BENCH_MODE = 1 << 6
    FC_NOT_READY = 1 << 7
    GYRO_MOVING = 1 << 8
    APP_NOT_FOREGROUND = 1 << 9
    DEGRADED = 1 << 10
    EMERGENCY_LATCHED = 1 << 11
    FLASH_BUSY = 1 << 12


class Fault(enum.IntFlag):
    IMU_FAULT = 1 << 0
    FC_LINK_FAULT = 1 << 1
    CAM_FAULT = 1 << 2
    SD_FAULT = 1 << 3
    NVS_FAULT = 1 << 4
    WDT_RESET_LAST_BOOT = 1 << 5
    BROWNOUT_LAST_BOOT = 1 << 6
    STACK_LOW = 1 << 7
    HEAP_LOW = 1 << 8
    MOTOR_OUT_FAULT = 1 << 9
    PANIC_RESET_LAST_BOOT = 1 << 10


class Capability(enum.IntFlag):
    CAMERA = 1 << 0
    SD_SLOT = 1 << 1
    SD_CARD_MOUNTED = 1 << 2
    BARO = 1 << 3
    TOF_FORWARD = 1 << 4
    OPTICAL_FLOW = 1 << 5
    CURRENT_SENSOR = 1 << 6
    PHYS_CONTROLLER_PORT = 1 << 7
    ATTITUDE_25HZ = 1 << 8


class CodecError(Exception):
    """A datagram that fails one of the receiver checks of 3.1.6. `reason` names the drop counter."""

    def __init__(self, reason: str, detail: str = ""):
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason = reason


# --------------------------------------------------------------------------------------------------
# Messages. Each class lists its wire fields in order with a struct code. A field named `_reserved*`
# is written as 0 and must decode as 0.


@dataclass
class Message:
    TYPE: ClassVar[MsgType]
    FORMAT: ClassVar[str]

    def pack(self) -> bytes:
        values = [getattr(self, f.name) if not f.name.startswith("_reserved") else 0 for f in fields(self)]
        return struct.pack("<" + self.FORMAT, *values)

    @classmethod
    def unpack(cls, payload: bytes):
        size = struct.calcsize("<" + cls.FORMAT)
        if len(payload) != size:
            raise CodecError("drop_len", f"{cls.__name__} needs {size} bytes, got {len(payload)}")
        values = struct.unpack("<" + cls.FORMAT, payload)
        names = [f.name for f in fields(cls)]
        kwargs = {}
        for name, value in zip(names, values):
            if name.startswith("_reserved"):
                if value != 0:
                    raise CodecError("drop_reserved", f"{cls.__name__}.{name} = {value}")
                continue
            kwargs[name] = value
        msg = cls(**kwargs)
        msg.check_reserved_bits()
        return msg

    def check_reserved_bits(self) -> None:
        pass

    @classmethod
    def payload_len(cls) -> int:
        return struct.calcsize("<" + cls.FORMAT)


@dataclass
class Hello(Message):
    TYPE: ClassVar[MsgType] = MsgType.HELLO
    FORMAT: ClassVar[str] = "BBHIHBBI"
    proto_min: int = 1
    proto_max: int = 1
    app_caps: int = 0
    session_nonce: int = 0
    video_rx_port: int = VIDEO_PORT
    video_profile_req: int = 1
    _reserved: int = field(default=0, repr=False)
    app_build: int = 0

    def check_reserved_bits(self) -> None:
        if self.app_caps & APP_CAPS_RESERVED:
            raise CodecError("drop_reserved", "app_caps reserved bits")


@dataclass
class Heartbeat(Message):
    TYPE: ClassVar[MsgType] = MsgType.HEARTBEAT
    FORMAT: ClassVar[str] = "HHHHHBB"
    rtt_ms: int = 0
    telem_loss_permille: int = 0
    video_fps_x10: int = 0
    video_drop_permille: int = 0
    app_flags: int = 0
    phone_batt_pct: int = 100
    _reserved: int = field(default=0, repr=False)

    def check_reserved_bits(self) -> None:
        if self.app_flags & APP_FLAG_RESERVED:
            raise CodecError("drop_reserved", "app_flags reserved bits")


@dataclass
class Setpoint(Message):
    TYPE: ClassVar[MsgType] = MsgType.SETPOINT
    FORMAT: ClassVar[str] = "hhhhBBHBBH"
    roll_cmd: int = 0
    pitch_cmd: int = 0
    yaw_rate_cmd: int = 0
    throttle_cmd: int = 0
    source: int = SetpointSource.TOUCH
    flags: int = 0
    track_age_ms: int = 0xFFFF
    track_quality: int = 0
    assist_submode: int = 0
    _reserved: int = field(default=0, repr=False)

    def check_reserved_bits(self) -> None:
        if self.flags & SP_FLAG_RESERVED:
            raise CodecError("drop_reserved", "setpoint flags reserved bits")


@dataclass
class Command(Message):
    TYPE: ClassVar[MsgType] = MsgType.COMMAND
    FORMAT: ClassVar[str] = "BBHii"
    cmd_id: int = 0
    _reserved: int = field(default=0, repr=False)   # cmd_flags, 0 in protocol version 1
    cmd_seq: int = 0
    arg0: int = 0
    arg1: int = 0


@dataclass
class HelloAck(Message):
    TYPE: ClassVar[MsgType] = MsgType.HELLO_ACK
    FORMAT: ClassVar[str] = "BBBBHBBHHHHHHHHIII"
    result: int = HelloResult.OK
    proto_version: int = PROTO_VERSION
    target_type: int = 1
    video_profile: int = 1
    session_id: int = 0
    fw_major: int = 0
    fw_minor: int = 1
    fw_patch: int = 0
    tilt_max_manual: int = 2000
    tilt_max_assist: int = 800
    yaw_rate_max_manual: int = 1500
    yaw_rate_max_assist: int = 450
    thr_rel_up: int = 2000
    thr_rel_down: int = 1000
    _reserved: int = field(default=0, repr=False)
    session_nonce_echo: int = 0
    capabilities: int = 0
    boot_id: int = 0


@dataclass
class Telemetry(Message):
    TYPE: ClassVar[MsgType] = MsgType.TELEMETRY
    FORMAT: ClassVar[str] = "BBHhhhhHHHHHHHHHHHbBHh"
    state: int = 0
    last_reason: int = 0
    status_flags: int = 0
    roll: int = 0
    pitch: int = 0
    yaw: int = 0
    yaw_rate: int = 0
    vbat_mv: int = 0
    vbat_comp_mv: int = 0
    current_ca: int = 0
    mah_used: int = 0
    throttle_out: int = 0
    hover_thr: int = 0
    echo_hb_seq: int = 0
    echo_hb_hold_ms: int = 0
    last_sp_seq: int = 0
    sp_age_ms: int = 0xFFFF
    sp_loss_permille: int = 0
    rssi_dbm: int = 0
    thr_ceiling_pct: int = 100
    prearm_fail_mask: int = 0
    alt_cm: int = 0x7FFF


@dataclass
class Status(Message):
    TYPE: ClassVar[MsgType] = MsgType.STATUS
    FORMAT: ClassVar[str] = "IHHHHBBHHHHBBBBbBHBB"
    uptime_s: int = 0
    heap_free_kb: int = 0
    heap_min_kb: int = 0
    psram_free_kb: int = 0
    heap_largest_kb: int = 0
    cpu0_pct: int = 0
    cpu1_pct: int = 0
    loop_max_us: int = 0
    cam_fps_x10: int = 0
    tx_fps_x10: int = 0
    frames_dropped: int = 0
    video_profile: int = 1
    jpeg_quality: int = 12
    sd_state: int = SdState.NO_SLOT
    degrade_level: int = 0
    temp_c: int = 0
    reset_reason: int = 1
    fault_flags: int = 0
    fc_mode_code: int = 0
    wifi_channel: int = 1


@dataclass
class CommandAck(Message):
    TYPE: ClassVar[MsgType] = MsgType.COMMAND_ACK
    FORMAT: ClassVar[str] = "BBHiBBH"
    cmd_id: int = 0
    result: int = CommandResult.OK
    cmd_seq: int = 0
    value: int = 0
    state_after: int = 0
    _reserved: int = field(default=0, repr=False)
    prearm_fail_mask: int = 0


@dataclass
class Event(Message):
    TYPE: ClassVar[MsgType] = MsgType.EVENT
    FORMAT: ClassVar[str] = "HBBiii"
    event_code: int = 0
    severity: int = Severity.INFO
    arg_count: int = 0
    arg0: int = 0
    arg1: int = 0
    arg2: int = 0


MESSAGE_CLASSES: dict[int, type[Message]] = {
    cls.TYPE: cls for cls in (Hello, Heartbeat, Setpoint, Command, HelloAck, Telemetry, Status, CommandAck, Event)
}
APP_TO_DRONE = frozenset({MsgType.HELLO, MsgType.HEARTBEAT, MsgType.SETPOINT, MsgType.COMMAND})
DRONE_TO_APP = frozenset({MsgType.HELLO_ACK, MsgType.TELEMETRY, MsgType.STATUS, MsgType.COMMAND_ACK, MsgType.EVENT})


@dataclass
class Header:
    msg_type: int
    session_id: int
    seq: int
    timestamp_ms: int
    payload_len: int


@dataclass
class VideoChunk:
    frame_id: int
    chunk_idx: int
    chunk_count: int
    frame_len: int
    capture_ts_ms: int
    data: bytes


def _header(msg_type: int, session_id: int, seq: int, ts_ms: int, payload_len: int) -> bytes:
    return MAGIC + struct.pack("<BBHHIH", PROTO_VERSION, msg_type, session_id & 0xFFFF, seq & 0xFFFF,
                               ts_ms & 0xFFFFFFFF, payload_len)


def encode(msg: Message, session_id: int, seq: int, ts_ms: int) -> bytes:
    """One control datagram: header, payload, CRC-16 over both. HELLO always carries session 0."""
    payload = msg.pack()
    if msg.TYPE == MsgType.HELLO:
        session_id = 0
    body = _header(msg.TYPE, session_id, seq, ts_ms, len(payload)) + payload
    return body + struct.pack("<H", crc16_ccitt_false(body))


def decode(datagram: bytes, accept: frozenset[int] | None = None) -> tuple[Header, Message]:
    """Steps 1 to 6 and 9 of 3.1.6. Raises CodecError named after the drop counter."""
    n = len(datagram)
    if n < MIN_DATAGRAM or n > MAX_DATAGRAM:
        raise CodecError("drop_short", f"length {n}")
    if datagram[0:2] != MAGIC:
        raise CodecError("drop_magic")
    if datagram[2] != PROTO_VERSION:
        raise CodecError("drop_version", f"version {datagram[2]}")
    msg_type = datagram[3]
    cls = MESSAGE_CLASSES.get(msg_type)
    if cls is None or (accept is not None and msg_type not in accept):
        raise CodecError("drop_type", f"type 0x{msg_type:02X}")
    session_id, seq, ts_ms, payload_len = struct.unpack_from("<HHIH", datagram, 4)
    if payload_len != cls.payload_len() or n != MIN_DATAGRAM + payload_len:
        raise CodecError("drop_len", f"payload_len {payload_len}, datagram {n}")
    (crc,) = struct.unpack_from("<H", datagram, HEADER_LEN + payload_len)
    if crc16_ccitt_false(datagram[: HEADER_LEN + payload_len]) != crc:
        raise CodecError("drop_crc")
    msg = cls.unpack(bytes(datagram[HEADER_LEN: HEADER_LEN + payload_len]))
    return Header(msg_type, session_id, seq, ts_ms, payload_len), msg


def encode_video_chunk(session_id: int, seq: int, ts_ms: int, chunk: VideoChunk) -> bytes:
    """VIDEO_CHUNK: 26 header bytes, the data, then the CRC of the 26 header bytes only (3.1.4)."""
    head = _header(MsgType.VIDEO_CHUNK, session_id, seq, ts_ms, VIDEO_SUBHEADER_LEN + len(chunk.data))
    head += struct.pack("<HBBII", chunk.frame_id & 0xFFFF, chunk.chunk_idx, chunk.chunk_count, chunk.frame_len,
                        chunk.capture_ts_ms & 0xFFFFFFFF)
    return head + chunk.data + struct.pack("<H", crc16_ccitt_false(head))


def decode_video_chunk(datagram: bytes) -> tuple[Header, VideoChunk]:
    n = len(datagram)
    if n < VIDEO_HEADER_TOTAL + 1 + CRC_LEN or n > VIDEO_HEADER_TOTAL + VIDEO_CHUNK_DATA_MAX + CRC_LEN:
        raise CodecError("drop_short", f"length {n}")
    if datagram[0:2] != MAGIC:
        raise CodecError("drop_magic")
    if datagram[2] != PROTO_VERSION:
        raise CodecError("drop_version")
    if datagram[3] != MsgType.VIDEO_CHUNK:
        raise CodecError("drop_type")
    session_id, seq, ts_ms, payload_len = struct.unpack_from("<HHIH", datagram, 4)
    if payload_len + MIN_DATAGRAM != n:
        raise CodecError("drop_len")
    (crc,) = struct.unpack_from("<H", datagram, n - CRC_LEN)
    if crc16_ccitt_false(datagram[:VIDEO_HEADER_TOTAL]) != crc:
        raise CodecError("drop_crc")
    frame_id, idx, count, frame_len, cap_ts = struct.unpack_from("<HBBII", datagram, HEADER_LEN)
    data = bytes(datagram[VIDEO_HEADER_TOTAL: n - CRC_LEN])
    if frame_len == 0 or frame_len > MAX_VIDEO_FRAME_LEN:
        raise CodecError("drop_len", "frame_len")
    expected = (frame_len + VIDEO_CHUNK_DATA_MAX - 1) // VIDEO_CHUNK_DATA_MAX
    if count == 0 or count != expected or idx >= count:
        raise CodecError("drop_len", "chunk_count")
    expected_len = VIDEO_CHUNK_DATA_MAX if idx + 1 < count else frame_len - idx * VIDEO_CHUNK_DATA_MAX
    if len(data) != expected_len:
        raise CodecError("drop_len", "chunk data length")
    return Header(MsgType.VIDEO_CHUNK, session_id, seq, ts_ms, payload_len), VideoChunk(frame_id, idx, count,
                                                                                        frame_len, cap_ts, data)


def split_frame(jpeg: bytes, frame_id: int, capture_ts_ms: int) -> list[VideoChunk]:
    if not 0 < len(jpeg) <= MAX_VIDEO_FRAME_LEN:
        raise ValueError("frame length outside 1..357000")
    count = (len(jpeg) + VIDEO_CHUNK_DATA_MAX - 1) // VIDEO_CHUNK_DATA_MAX
    if count > 255:
        raise ValueError("more than 255 chunks")
    return [VideoChunk(frame_id & 0xFFFF, i, count, len(jpeg), capture_ts_ms,
                       jpeg[i * VIDEO_CHUNK_DATA_MAX:(i + 1) * VIDEO_CHUNK_DATA_MAX]) for i in range(count)]


class FrameAssembler:
    """App-side reassembly. A newer frame_id abandons the frame in progress. Completed frames must be FF D8 .. FF D9."""

    def __init__(self) -> None:
        self.frame_id: int | None = None      # frame in progress
        self.last_done: int | None = None     # last frame completed or rejected
        self.parts: dict[int, bytes] = {}
        self.count = 0
        self.frame_len = 0
        self.capture_ts_ms = 0
        self.completed = 0
        self.incomplete = 0
        self.bad_jpeg = 0

    def push(self, chunk: VideoChunk) -> bytes | None:
        if chunk.frame_id == self.last_done:
            return None                                   # duplicate of a finished frame
        if chunk.frame_id != self.frame_id:
            if self.frame_id is not None and self.parts:
                if not seq_newer(chunk.frame_id, self.frame_id):
                    return None                           # late chunk of an older frame
                self.incomplete += 1
            self.frame_id = chunk.frame_id
            self.parts = {}
            self.count = chunk.chunk_count
            self.frame_len = chunk.frame_len
            self.capture_ts_ms = chunk.capture_ts_ms
        if chunk.chunk_count != self.count or chunk.frame_len != self.frame_len:
            return None
        self.parts[chunk.chunk_idx] = chunk.data
        if len(self.parts) < self.count:
            return None
        jpeg = b"".join(self.parts[i] for i in range(self.count))
        self.parts = {}
        self.last_done = self.frame_id
        self.frame_id = None
        if jpeg[:2] != b"\xFF\xD8" or jpeg[-2:] != b"\xFF\xD9":
            self.bad_jpeg += 1
            return None
        self.completed += 1
        return jpeg


def seq_newer(seq: int, last: int) -> bool:
    d = (seq - last) & 0xFFFF
    return 0 < d < 0x8000


# --------------------------------------------------------------------------------------------------
# CRSF (4.5)

CRSF_SYNC = 0xC8
CRSF_TYPE_RC = 0x16
CRSF_TYPE_BATTERY = 0x08
CRSF_TYPE_ATTITUDE = 0x1E
CRSF_TYPE_FLIGHT_MODE = 0x21
CRSF_TYPE_BARO = 0x09
CRSF_BAUD = 420000


def crsf_us_to_ticks(us: int) -> int:
    """ticks = 172 + ((us - 988) * 1639 + 512) / 1024, clamped to 172..1811 (3.1.7). Below 988 the clamp applies."""
    if us <= 988:
        return 172
    return min(1811, 172 + ((us - 988) * 1639 + 512) // 1024)


def crsf_ticks_to_us(ticks: int) -> int:
    return 988 + round((ticks - 172) * 1024 / 1639)


def crsf_frame(frame_type: int, payload: bytes) -> bytes:
    body = bytes([frame_type]) + payload
    return bytes([CRSF_SYNC, len(body) + 1]) + body + bytes([crc8_dvb_s2(body)])


def crsf_rc_frame(channels_us: list[int]) -> bytes:
    if len(channels_us) != 16:
        raise ValueError("16 channels")
    acc = 0
    for i, us in enumerate(channels_us):
        acc |= crsf_us_to_ticks(us) << (11 * i)
    return crsf_frame(CRSF_TYPE_RC, acc.to_bytes(22, "little"))


def crsf_rc_ticks(payload: bytes) -> list[int]:
    acc = int.from_bytes(payload[:22], "little")
    return [(acc >> (11 * i)) & 0x7FF for i in range(16)]


def crsf_battery(decivolts: int, deciamps: int, mah: int, pct: int) -> bytes:
    return crsf_frame(CRSF_TYPE_BATTERY, struct.pack(">HH", decivolts, deciamps) + mah.to_bytes(3, "big") + bytes([pct]))


def crsf_attitude(pitch_e4: int, roll_e4: int, yaw_e4: int) -> bytes:
    return crsf_frame(CRSF_TYPE_ATTITUDE, struct.pack(">hhh", pitch_e4, roll_e4, yaw_e4))


def crsf_flight_mode(text: str) -> bytes:
    return crsf_frame(CRSF_TYPE_FLIGHT_MODE, text.encode("ascii")[:15] + b"\x00")


def crsf_alt_packed(alt_dm: int) -> int:
    """Altitude field of the 0x09 frame, as Betaflight 2025.12 packs it (calcAltitudePacked): decimetres plus
    10000 while that fits in 15 bits, otherwise whole metres with bit 15 set. Below -1000 m it sends 0."""
    v = alt_dm + 10000
    if v < 0:
        return 0
    if v < 0x8000:
        return v
    return min((alt_dm + 5) // 10, 0x7FFE) | 0x8000


def crsf_vario_packed(cm_s: int) -> int:
    """Vertical-speed byte Betaflight 2025.12 appends to the 0x09 frame (calcVerticalSpeedPacked): a signed log
    scale with Kl = 100 and Kr = 0.026, so 1 m/s is 27 and the byte saturates near 27 m/s. The firmware ignores
    it (4.5: later bytes are ignored); the stand-in sends it so the frame length matches a real flight controller."""
    sign = -1 if cm_s < 0 else 1
    r = round(math.log(cm_s * sign / 100.0 + 1) / 0.026) * sign
    return max(-128, min(127, r))


def crsf_baro(alt_dm: int, vario_cm_s: int | None = None) -> bytes:
    """0x09 barometric altitude. Without vario_cm_s the payload is the 2-byte form of the golden vector; with it,
    the 3-byte form Betaflight 2025.12 and newer send. Betaflight 4.5 never sends this frame."""
    payload = struct.pack(">H", crsf_alt_packed(alt_dm))
    if vario_cm_s is not None:
        payload += struct.pack(">b", crsf_vario_packed(vario_cm_s))
    return crsf_frame(CRSF_TYPE_BARO, payload)


def crsf_baro_alt_cm(payload: bytes) -> int:
    """Mirror of CrsfCodec::decodeBaroAltitude: metres when bit 15 is set, else (value - 10000) decimetres."""
    if len(payload) < 2:
        raise ValueError("baro payload shorter than 2 bytes")
    v = int.from_bytes(payload[:2], "big")
    return (v & 0x7FFF) * 100 if v & 0x8000 else (v - 10000) * 10


class CrsfParser:
    """Byte-stream parser. Yields (type, payload) for every frame with a good CRC and counts the rest."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.crc_errors = 0
        self.frames = 0

    def feed(self, data: bytes) -> list[tuple[int, bytes]]:
        self.buf += data
        out = []
        while True:
            start = self.buf.find(bytes([CRSF_SYNC]))
            if start < 0:
                self.buf.clear()
                return out
            del self.buf[:start]
            if len(self.buf) < 2:
                return out
            length = self.buf[1]
            if length < 2 or length > 62:
                del self.buf[:1]
                continue
            if len(self.buf) < length + 2:
                return out
            body = bytes(self.buf[2:2 + length - 1])
            crc = self.buf[length + 1]
            if crc8_dvb_s2(body) == crc:
                out.append((body[0], body[1:]))
                self.frames += 1
                del self.buf[:length + 2]
            else:
                self.crc_errors += 1
                del self.buf[:1]


# --------------------------------------------------------------------------------------------------
# DShot (4.4)

def dshot_frame(value: int, telemetry: bool = False) -> int:
    x = (value << 1) | int(telemetry)
    crc = (x ^ (x >> 4) ^ (x >> 8)) & 0xF
    return (value << 5) | (int(telemetry) << 4) | crc


def dshot_value_from_throttle(u: float) -> int:
    u = max(0.0, min(1.0, u))
    return 48 + int(u * 1999 + 0.5)


# --------------------------------------------------------------------------------------------------
# Parameters (3.1.5). Target: "B" both, "S" split only, "1" single only. live: True, False, or "boot".

@dataclass(frozen=True)
class ParamDef:
    pid: int
    name: str
    default_split: int
    default_single: int
    lo: int
    hi: int
    target: str
    live: object
    allowed: tuple[int, ...] = ()

    def default(self, target: str) -> int:
        return self.default_single if target == "single" else self.default_split

    def valid(self, value: int) -> bool:
        if self.allowed:
            return value in self.allowed
        return self.lo <= value <= self.hi

    def applies_to(self, target: str) -> bool:
        return self.target == "B" or (self.target == "S" and target == "split") or (self.target == "1" and target == "single")


def _p(pid, name, default, lo, hi, target, live, allowed=()):
    d_split, d_single = default if isinstance(default, tuple) else (default, default)
    return ParamDef(pid, name, d_split, d_single, lo, hi, target, live, allowed)


PARAMS: dict[int, ParamDef] = {p.pid: p for p in [
    _p(1, "TILT_MAX_MANUAL", 2000, 500, 3500, "B", True),
    _p(2, "TILT_MAX_ASSIST", 800, 200, 1200, "B", True),
    _p(3, "YAW_RATE_MAX_MANUAL", 1500, 300, 2000, "B", True),
    _p(4, "YAW_RATE_MAX_ASSIST", 450, 100, 600, "B", True),
    _p(5, "THR_CEIL", 8000, 4000, 10000, "B", True),
    _p(6, "THR_REL_UP", 2000, 500, 3000, "B", True),
    _p(7, "THR_REL_DOWN", 1000, 500, 2000, "B", True),
    _p(8, "HOVER_THR_DEFAULT", (2300, 2600), 1000, 6000, "B", False),
    _p(9, "VBAT_WARN_MV", 7000, 6600, 7600, "B", False),
    _p(10, "VBAT_LAND_MV", 6600, 6200, 7200, "B", False),
    _p(11, "VBAT_CRIT_MV", 6000, 5600, 6600, "B", False),
    _p(12, "VBAT_ARM_MIN_MV", 7400, 7000, 8000, "B", False),
    _p(13, "BATT_R_COMP_MOHM", 60, 0, 200, "B", False),
    _p(14, "WIFI_CHANNEL", 0, 0, 13, "B", "boot"),
    _p(15, "WIFI_TX_POWER_QDBM", 52, 8, 80, "B", False),
    _p(16, "VIDEO_PROFILE_DEFAULT", 1, 0, 2, "B", False),
    _p(17, "CAM_XCLK_KHZ", 20000, 10000, 20000, "B", "boot", (10000, 16000, 20000)),
    _p(18, "CAM_VFLIP", 0, 0, 1, "B", False),
    _p(19, "CAM_HMIRROR", 0, 0, 1, "B", False),
    _p(20, "FS_DESCEND_FACTOR", 9200, 8000, 9800, "B", True),
    _p(21, "VBAT_ADC_SCALE_PPM", 1000000, 900000, 1100000, "1", False),
    _p(22, "VBAT_ADC_OFFSET_MV", 0, -300, 300, "1", False),
    _p(23, "RATE_ROLL_KP", 30000, 0, 200000, "1", True),
    _p(24, "RATE_ROLL_KI", 150000, 0, 1000000, "1", True),
    _p(25, "RATE_ROLL_KD", 300, 0, 5000, "1", True),
    _p(26, "RATE_PITCH_KP", 30000, 0, 200000, "1", True),
    _p(27, "RATE_PITCH_KI", 150000, 0, 1000000, "1", True),
    _p(28, "RATE_PITCH_KD", 300, 0, 5000, "1", True),
    _p(29, "RATE_YAW_KP", 40000, 0, 200000, "1", True),
    _p(30, "RATE_YAW_KI", 200000, 0, 1000000, "1", True),
    _p(31, "RATE_YAW_KD", 0, 0, 5000, "1", True),
    _p(32, "ANGLE_KP", 6000, 1000, 12000, "1", True),
    _p(33, "GYRO_LPF_HZ", 100, 40, 250, "1", True),
    _p(34, "DTERM_LPF_HZ", 60, 20, 150, "1", True),
    _p(35, "BENCH_STA_MODE", 0, 0, 1, "B", "boot"),
    _p(36, "IMU_ALIGN", 0, 0, 7, "1", "boot"),
    _p(37, "FS_DESCEND_HOLD_MS", 3000, 1000, 15000, "B", False),
    _p(38, "FC_ATT_SIGNS", 2, 0, 7, "S", False),
    _p(39, "LEVEL_TRIM_ROLL", 0, -500, 500, "1", False),
    _p(40, "LEVEL_TRIM_PITCH", 0, -500, 500, "1", False),
    _p(41, "CAM_ZOOM", 1, 1, 2, "B", True),
    _p(42, "FC_MSP_STATUS", 1, 0, 1, "S", True),
    _p(43, "TOF_STANDOFF", 1, 0, 1, "S", True),
]}
