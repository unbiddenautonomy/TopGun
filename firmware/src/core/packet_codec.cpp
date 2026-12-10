#include "packet_codec.h"

#include "byte_io.h"
#include "crc16.h"

namespace tg {

size_t fixedPayloadLen(uint8_t msg_type) {
    switch (msg_type) {
        case 0x01: return kLenHello;
        case 0x02: return kLenHeartbeat;
        case 0x03: return kLenSetpoint;
        case 0x04: return kLenCommand;
        case 0x81: return kLenHelloAck;
        case 0x82: return kLenTelemetry;
        case 0x83: return kLenStatus;
        case 0x84: return kLenCommandAck;
        case 0x85: return kLenEvent;
        default:   return 0;
    }
}

namespace codec {
namespace {

// Writes header and CRC around a payload that the caller has already written at buf + 14.
size_t finish(uint8_t* buf, MsgType type, uint16_t session_id, uint16_t seq, uint32_t ts_ms, size_t payload_len) {
    buf[0] = kMagic0;
    buf[1] = kMagic1;
    buf[2] = kProtoVersion;
    buf[3] = static_cast<uint8_t>(type);
    putU16LE(buf + 4, session_id);
    putU16LE(buf + 6, seq);
    putU32LE(buf + 8, ts_ms);
    putU16LE(buf + 12, static_cast<uint16_t>(payload_len));
    const size_t crc_off = kHeaderLen + payload_len;
    putU16LE(buf + crc_off, crc16CcittFalse(buf, crc_off));
    return crc_off + kCrcLen;
}

bool fits(size_t cap, size_t payload_len) { return cap >= kHeaderLen + payload_len + kCrcLen; }

}  // namespace

Status decodeHeader(const uint8_t* buf, size_t len, Header& out, const uint8_t*& payload) {
    if (buf == nullptr || len < kMinDatagram || len > kMaxDatagram) return Status::ERR_SHORT;   // step 1
    if (buf[0] != kMagic0 || buf[1] != kMagic1) return Status::ERR_FORMAT;                       // step 2
    if (buf[2] != kProtoVersion) return Status::ERR_UNSUPPORTED;                                // step 3
    const size_t fixed = fixedPayloadLen(buf[3]);
    if (fixed == 0) return Status::ERR_UNSUPPORTED;                                             // step 4
    const uint16_t payload_len = getU16LE(buf + 12);
    if (payload_len != fixed || len != kMinDatagram + payload_len) return Status::ERR_ARG;     // step 5
    const uint16_t crc = getU16LE(buf + kHeaderLen + payload_len);
    if (crc16CcittFalse(buf, kHeaderLen + payload_len) != crc) return Status::ERR_CRC;        // step 6
    out.type = static_cast<MsgType>(buf[3]);
    out.session_id = getU16LE(buf + 4);
    out.seq = getU16LE(buf + 6);
    out.timestamp_ms = getU32LE(buf + 8);
    out.payload_len = payload_len;
    payload = buf + kHeaderLen;
    return Status::OK;
}

Status decodeHello(const uint8_t* p, size_t len, HelloMsg& out) {
    if (len < kLenHello) return Status::ERR_SHORT;
    out.proto_min = p[0];
    out.proto_max = p[1];
    out.app_caps = getU16LE(p + 2);
    out.session_nonce = getU32LE(p + 4);
    out.video_rx_port = getU16LE(p + 8);
    out.video_profile_req = p[10];
    out.app_build = getU32LE(p + 12);
    if (p[11] != 0 || (out.app_caps & app_caps::RESERVED_MASK) != 0) return Status::ERR_FORMAT;
    return Status::OK;
}

Status decodeHeartbeat(const uint8_t* p, size_t len, HeartbeatMsg& out) {
    if (len < kLenHeartbeat) return Status::ERR_SHORT;
    out.rtt_ms = getU16LE(p + 0);
    out.telem_loss_permille = getU16LE(p + 2);
    out.video_fps_x10 = getU16LE(p + 4);
    out.video_drop_permille = getU16LE(p + 6);
    out.app_flags = getU16LE(p + 8);
    out.phone_batt_pct = p[10];
    if (p[11] != 0 || (out.app_flags & app_flag::RESERVED_MASK) != 0) return Status::ERR_FORMAT;
    return Status::OK;
}

Status decodeSetpoint(const uint8_t* p, size_t len, SetpointMsg& out) {
    if (len < kLenSetpoint) return Status::ERR_SHORT;
    out.roll_cmd = getI16LE(p + 0);
    out.pitch_cmd = getI16LE(p + 2);
    out.yaw_rate_cmd = getI16LE(p + 4);
    out.throttle_cmd = getI16LE(p + 6);
    out.source = p[8];
    out.flags = p[9];
    out.track_age_ms = getU16LE(p + 10);
    out.track_quality = p[12];
    out.assist_submode = p[13];
    if (getU16LE(p + 14) != 0 || (out.flags & sp_flag::RESERVED_MASK) != 0) return Status::ERR_FORMAT;
    return Status::OK;
}

Status decodeCommand(const uint8_t* p, size_t len, CommandMsg& out) {
    if (len < kLenCommand) return Status::ERR_SHORT;
    out.cmd_id = p[0];
    out.cmd_seq = getU16LE(p + 2);
    out.arg0 = getI32LE(p + 4);
    out.arg1 = getI32LE(p + 8);
    if (p[1] != 0) return Status::ERR_FORMAT;   // cmd_flags is 0 in protocol version 1
    return Status::OK;
}

size_t encodeHelloAck(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const HelloAckMsg& m) {
    if (!fits(cap, kLenHelloAck)) return 0;
    uint8_t* p = buf + kHeaderLen;
    p[0] = m.result;
    p[1] = m.proto_version;
    p[2] = m.target_type;
    p[3] = m.video_profile;
    putU16LE(p + 4, m.session_id);
    p[6] = m.fw_major;
    p[7] = m.fw_minor;
    putU16LE(p + 8, m.fw_patch);
    putU16LE(p + 10, m.tilt_max_manual);
    putU16LE(p + 12, m.tilt_max_assist);
    putU16LE(p + 14, m.yaw_rate_max_manual);
    putU16LE(p + 16, m.yaw_rate_max_assist);
    putU16LE(p + 18, m.thr_rel_up);
    putU16LE(p + 20, m.thr_rel_down);
    putU16LE(p + 22, 0);
    putU32LE(p + 24, m.session_nonce_echo);
    putU32LE(p + 28, m.capabilities);
    putU32LE(p + 32, m.boot_id);
    return finish(buf, MsgType::HELLO_ACK, session_id, seq, ts_ms, kLenHelloAck);
}

size_t encodeTelemetry(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const TelemetryMsg& m) {
    if (!fits(cap, kLenTelemetry)) return 0;
    uint8_t* p = buf + kHeaderLen;
    p[0] = m.state;
    p[1] = m.last_reason;
    putU16LE(p + 2, m.status_flags);
    putI16LE(p + 4, m.roll);
    putI16LE(p + 6, m.pitch);
    putI16LE(p + 8, m.yaw);
    putI16LE(p + 10, m.yaw_rate);
    putU16LE(p + 12, m.vbat_mv);
    putU16LE(p + 14, m.vbat_comp_mv);
    putU16LE(p + 16, m.current_ca);
    putU16LE(p + 18, m.mah_used);
    putU16LE(p + 20, m.throttle_out);
    putU16LE(p + 22, m.hover_thr);
    putU16LE(p + 24, m.echo_hb_seq);
    putU16LE(p + 26, m.echo_hb_hold_ms);
    putU16LE(p + 28, m.last_sp_seq);
    putU16LE(p + 30, m.sp_age_ms);
    putU16LE(p + 32, m.sp_loss_permille);
    p[34] = static_cast<uint8_t>(m.rssi_dbm);
    p[35] = m.thr_ceiling_pct;
    putU16LE(p + 36, m.prearm_fail_mask);
    putI16LE(p + 38, m.alt_cm);
    return finish(buf, MsgType::TELEMETRY, session_id, seq, ts_ms, kLenTelemetry);
}

size_t encodeStatus(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const StatusMsg& m) {
    if (!fits(cap, kLenStatus)) return 0;
    uint8_t* p = buf + kHeaderLen;
    putU32LE(p + 0, m.uptime_s);
    putU16LE(p + 4, m.heap_free_kb);
    putU16LE(p + 6, m.heap_min_kb);
    putU16LE(p + 8, m.psram_free_kb);
    putU16LE(p + 10, m.heap_largest_kb);
    p[12] = m.cpu0_pct;
    p[13] = m.cpu1_pct;
    putU16LE(p + 14, m.loop_max_us);
    putU16LE(p + 16, m.cam_fps_x10);
    putU16LE(p + 18, m.tx_fps_x10);
    putU16LE(p + 20, m.frames_dropped);
    p[22] = m.video_profile;
    p[23] = m.jpeg_quality;
    p[24] = m.sd_state;
    p[25] = m.degrade_level;
    p[26] = static_cast<uint8_t>(m.temp_c);
    p[27] = m.reset_reason;
    putU16LE(p + 28, m.fault_flags);
    p[30] = m.fc_mode_code;
    p[31] = m.wifi_channel;
    return finish(buf, MsgType::STATUS, session_id, seq, ts_ms, kLenStatus);
}

size_t encodeCommandAck(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const CommandAckMsg& m) {
    if (!fits(cap, kLenCommandAck)) return 0;
    uint8_t* p = buf + kHeaderLen;
    p[0] = m.cmd_id;
    p[1] = m.result;
    putU16LE(p + 2, m.cmd_seq);
    putI32LE(p + 4, m.value);
    p[8] = m.state_after;
    p[9] = 0;
    putU16LE(p + 10, m.prearm_fail_mask);
    return finish(buf, MsgType::COMMAND_ACK, session_id, seq, ts_ms, kLenCommandAck);
}

size_t encodeEvent(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const EventMsg& m) {
    if (!fits(cap, kLenEvent)) return 0;
    uint8_t* p = buf + kHeaderLen;
    putU16LE(p + 0, m.event_code);
    p[2] = m.severity;
    p[3] = m.arg_count;
    putI32LE(p + 4, m.arg0);
    putI32LE(p + 8, m.arg1);
    putI32LE(p + 12, m.arg2);
    return finish(buf, MsgType::EVENT, session_id, seq, ts_ms, kLenEvent);
}

uint16_t encodeVideoHeader(uint8_t out26[26], uint16_t session_id, uint16_t seq, uint32_t ts_ms,
                           uint16_t data_len, const VideoChunkHeader& h) {
    out26[0] = kMagic0;
    out26[1] = kMagic1;
    out26[2] = kProtoVersion;
    out26[3] = static_cast<uint8_t>(MsgType::VIDEO_CHUNK);
    putU16LE(out26 + 4, session_id);
    putU16LE(out26 + 6, seq);
    putU32LE(out26 + 8, ts_ms);
    putU16LE(out26 + 12, static_cast<uint16_t>(kVideoSubHeaderLen + data_len));
    putU16LE(out26 + 14, h.frame_id);
    out26[16] = h.chunk_idx;
    out26[17] = h.chunk_count;
    putU32LE(out26 + 18, h.frame_len);
    putU32LE(out26 + 22, h.capture_ts_ms);
    return crc16CcittFalse(out26, kVideoHeaderTotal);
}

size_t encodeHello(uint8_t* buf, size_t cap, uint16_t seq, uint32_t ts_ms, const HelloMsg& m) {
    if (!fits(cap, kLenHello)) return 0;
    uint8_t* p = buf + kHeaderLen;
    p[0] = m.proto_min;
    p[1] = m.proto_max;
    putU16LE(p + 2, m.app_caps);
    putU32LE(p + 4, m.session_nonce);
    putU16LE(p + 8, m.video_rx_port);
    p[10] = m.video_profile_req;
    p[11] = 0;
    putU32LE(p + 12, m.app_build);
    return finish(buf, MsgType::HELLO, 0, seq, ts_ms, kLenHello);
}

size_t encodeHeartbeat(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const HeartbeatMsg& m) {
    if (!fits(cap, kLenHeartbeat)) return 0;
    uint8_t* p = buf + kHeaderLen;
    putU16LE(p + 0, m.rtt_ms);
    putU16LE(p + 2, m.telem_loss_permille);
    putU16LE(p + 4, m.video_fps_x10);
    putU16LE(p + 6, m.video_drop_permille);
    putU16LE(p + 8, m.app_flags);
    p[10] = m.phone_batt_pct;
    p[11] = 0;
    return finish(buf, MsgType::HEARTBEAT, session_id, seq, ts_ms, kLenHeartbeat);
}

size_t encodeSetpoint(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const SetpointMsg& m) {
    if (!fits(cap, kLenSetpoint)) return 0;
    uint8_t* p = buf + kHeaderLen;
    putI16LE(p + 0, m.roll_cmd);
    putI16LE(p + 2, m.pitch_cmd);
    putI16LE(p + 4, m.yaw_rate_cmd);
    putI16LE(p + 6, m.throttle_cmd);
    p[8] = m.source;
    p[9] = m.flags;
    putU16LE(p + 10, m.track_age_ms);
    p[12] = m.track_quality;
    p[13] = m.assist_submode;
    putU16LE(p + 14, 0);
    return finish(buf, MsgType::SETPOINT, session_id, seq, ts_ms, kLenSetpoint);
}

size_t encodeCommand(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const CommandMsg& m) {
    if (!fits(cap, kLenCommand)) return 0;
    uint8_t* p = buf + kHeaderLen;
    p[0] = m.cmd_id;
    p[1] = 0;
    putU16LE(p + 2, m.cmd_seq);
    putI32LE(p + 4, m.arg0);
    putI32LE(p + 8, m.arg1);
    return finish(buf, MsgType::COMMAND, session_id, seq, ts_ms, kLenCommand);
}

Status decodeHelloAck(const uint8_t* p, size_t len, HelloAckMsg& out) {
    if (len < kLenHelloAck) return Status::ERR_SHORT;
    out.result = p[0];
    out.proto_version = p[1];
    out.target_type = p[2];
    out.video_profile = p[3];
    out.session_id = getU16LE(p + 4);
    out.fw_major = p[6];
    out.fw_minor = p[7];
    out.fw_patch = getU16LE(p + 8);
    out.tilt_max_manual = getU16LE(p + 10);
    out.tilt_max_assist = getU16LE(p + 12);
    out.yaw_rate_max_manual = getU16LE(p + 14);
    out.yaw_rate_max_assist = getU16LE(p + 16);
    out.thr_rel_up = getU16LE(p + 18);
    out.thr_rel_down = getU16LE(p + 20);
    out.session_nonce_echo = getU32LE(p + 24);
    out.capabilities = getU32LE(p + 28);
    out.boot_id = getU32LE(p + 32);
    if (getU16LE(p + 22) != 0) return Status::ERR_FORMAT;
    return Status::OK;
}

Status decodeTelemetry(const uint8_t* p, size_t len, TelemetryMsg& out) {
    if (len < kLenTelemetry) return Status::ERR_SHORT;
    out.state = p[0];
    out.last_reason = p[1];
    out.status_flags = getU16LE(p + 2);
    out.roll = getI16LE(p + 4);
    out.pitch = getI16LE(p + 6);
    out.yaw = getI16LE(p + 8);
    out.yaw_rate = getI16LE(p + 10);
    out.vbat_mv = getU16LE(p + 12);
    out.vbat_comp_mv = getU16LE(p + 14);
    out.current_ca = getU16LE(p + 16);
    out.mah_used = getU16LE(p + 18);
    out.throttle_out = getU16LE(p + 20);
    out.hover_thr = getU16LE(p + 22);
    out.echo_hb_seq = getU16LE(p + 24);
    out.echo_hb_hold_ms = getU16LE(p + 26);
    out.last_sp_seq = getU16LE(p + 28);
    out.sp_age_ms = getU16LE(p + 30);
    out.sp_loss_permille = getU16LE(p + 32);
    out.rssi_dbm = static_cast<int8_t>(p[34]);
    out.thr_ceiling_pct = p[35];
    out.prearm_fail_mask = getU16LE(p + 36);
    out.alt_cm = getI16LE(p + 38);
    return Status::OK;
}

Status decodeStatus(const uint8_t* p, size_t len, StatusMsg& out) {
    if (len < kLenStatus) return Status::ERR_SHORT;
    out.uptime_s = getU32LE(p + 0);
    out.heap_free_kb = getU16LE(p + 4);
    out.heap_min_kb = getU16LE(p + 6);
    out.psram_free_kb = getU16LE(p + 8);
    out.heap_largest_kb = getU16LE(p + 10);
    out.cpu0_pct = p[12];
    out.cpu1_pct = p[13];
    out.loop_max_us = getU16LE(p + 14);
    out.cam_fps_x10 = getU16LE(p + 16);
    out.tx_fps_x10 = getU16LE(p + 18);
    out.frames_dropped = getU16LE(p + 20);
    out.video_profile = p[22];
    out.jpeg_quality = p[23];
    out.sd_state = p[24];
    out.degrade_level = p[25];
    out.temp_c = static_cast<int8_t>(p[26]);
    out.reset_reason = p[27];
    out.fault_flags = getU16LE(p + 28);
    out.fc_mode_code = p[30];
    out.wifi_channel = p[31];
    return Status::OK;
}

Status decodeCommandAck(const uint8_t* p, size_t len, CommandAckMsg& out) {
    if (len < kLenCommandAck) return Status::ERR_SHORT;
    out.cmd_id = p[0];
    out.result = p[1];
    out.cmd_seq = getU16LE(p + 2);
    out.value = getI32LE(p + 4);
    out.state_after = p[8];
    out.prearm_fail_mask = getU16LE(p + 10);
    if (p[9] != 0) return Status::ERR_FORMAT;
    return Status::OK;
}

Status decodeEvent(const uint8_t* p, size_t len, EventMsg& out) {
    if (len < kLenEvent) return Status::ERR_SHORT;
    out.event_code = getU16LE(p + 0);
    out.severity = p[2];
    out.arg_count = p[3];
    out.arg0 = getI32LE(p + 4);
    out.arg1 = getI32LE(p + 8);
    out.arg2 = getI32LE(p + 12);
    return Status::OK;
}

Status decodeVideoHeader(const uint8_t* buf, size_t len, Header& header, VideoChunkHeader& out) {
    if (buf == nullptr || len < kVideoHeaderTotal + 1 + kCrcLen || len > kVideoHeaderTotal + kVideoChunkDataMax + kCrcLen)
        return Status::ERR_SHORT;
    if (buf[0] != kMagic0 || buf[1] != kMagic1) return Status::ERR_FORMAT;
    if (buf[2] != kProtoVersion) return Status::ERR_UNSUPPORTED;
    if (buf[3] != static_cast<uint8_t>(MsgType::VIDEO_CHUNK)) return Status::ERR_UNSUPPORTED;
    const uint16_t payload_len = getU16LE(buf + 12);
    if (static_cast<size_t>(payload_len) + kMinDatagram != len) return Status::ERR_ARG;
    const uint16_t crc = getU16LE(buf + len - kCrcLen);
    if (crc16CcittFalse(buf, kVideoHeaderTotal) != crc) return Status::ERR_CRC;
    header.type = MsgType::VIDEO_CHUNK;
    header.session_id = getU16LE(buf + 4);
    header.seq = getU16LE(buf + 6);
    header.timestamp_ms = getU32LE(buf + 8);
    header.payload_len = payload_len;
    out.frame_id = getU16LE(buf + 14);
    out.chunk_idx = buf[16];
    out.chunk_count = buf[17];
    out.frame_len = getU32LE(buf + 18);
    out.capture_ts_ms = getU32LE(buf + 22);
    const size_t data_len = payload_len - kVideoSubHeaderLen;
    if (out.frame_len == 0 || out.frame_len > kMaxVideoFrameLen) return Status::ERR_FORMAT;
    const uint32_t expected_count = (out.frame_len + kVideoChunkDataMax - 1) / kVideoChunkDataMax;
    if (out.chunk_count == 0 || out.chunk_count != expected_count || out.chunk_idx >= out.chunk_count) return Status::ERR_FORMAT;
    const size_t expected_len = (out.chunk_idx + 1u < out.chunk_count)
                                    ? kVideoChunkDataMax
                                    : out.frame_len - static_cast<size_t>(out.chunk_idx) * kVideoChunkDataMax;
    if (data_len != expected_len) return Status::ERR_FORMAT;
    return Status::OK;
}

}  // namespace codec
}  // namespace tg
