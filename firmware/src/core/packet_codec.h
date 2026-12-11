#pragma once
// TGLP v1 encoders and decoders (blueprint 3.1.2 to 3.1.4 and 5.4).
// Decoders return ERR_SHORT, ERR_FORMAT (magic, or a non-zero reserved field), ERR_UNSUPPORTED (version or type),
// ERR_ARG (length), or ERR_CRC. Encoders return the datagram length, or 0 when cap is too small.
#include <cstddef>
#include <cstdint>
#include "messages.h"
#include "tg_status.h"

namespace tg::codec {
// Steps 1 to 6 of 3.1.6 for every control message type (0x01 to 0x04 and 0x81 to 0x85). On OK, payload points into buf.
// The receiver decides which of those types it accepts.
Status decodeHeader(const uint8_t* buf, size_t len, Header& out, const uint8_t*& payload);

Status decodeHello(const uint8_t* payload, size_t len, HelloMsg& out);
Status decodeHeartbeat(const uint8_t* payload, size_t len, HeartbeatMsg& out);
Status decodeSetpoint(const uint8_t* payload, size_t len, SetpointMsg& out);
Status decodeCommand(const uint8_t* payload, size_t len, CommandMsg& out);

size_t encodeHelloAck(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const HelloAckMsg& m);
size_t encodeTelemetry(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const TelemetryMsg& m);
size_t encodeStatus(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const StatusMsg& m);
size_t encodeCommandAck(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const CommandAckMsg& m);
size_t encodeEvent(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const EventMsg& m);

// Writes the 26 header bytes of a VIDEO_CHUNK and returns their CRC, which is sent after the data.
uint16_t encodeVideoHeader(uint8_t out26[26], uint16_t session_id, uint16_t seq, uint32_t ts_ms,
                           uint16_t data_len, const VideoChunkHeader& h);

// App-direction encoders and drone-direction decoders. Used by host tests and by the simulators' reference vectors.
size_t encodeHello(uint8_t* buf, size_t cap, uint16_t seq, uint32_t ts_ms, const HelloMsg& m);
size_t encodeHeartbeat(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const HeartbeatMsg& m);
size_t encodeSetpoint(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const SetpointMsg& m);
size_t encodeCommand(uint8_t* buf, size_t cap, uint16_t session_id, uint16_t seq, uint32_t ts_ms, const CommandMsg& m);
Status decodeHelloAck(const uint8_t* payload, size_t len, HelloAckMsg& out);
Status decodeTelemetry(const uint8_t* payload, size_t len, TelemetryMsg& out);
Status decodeStatus(const uint8_t* payload, size_t len, StatusMsg& out);
Status decodeCommandAck(const uint8_t* payload, size_t len, CommandAckMsg& out);
Status decodeEvent(const uint8_t* payload, size_t len, EventMsg& out);
// Whole VIDEO_CHUNK datagram: header, sub-header, the CRC of bytes 0 to 25, and the extra checks of 3.1.6.
Status decodeVideoHeader(const uint8_t* buf, size_t len, Header& header, VideoChunkHeader& out);
}  // namespace tg::codec
