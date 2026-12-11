#pragma once
// One plain struct per TGLP v1 message, holding wire-scaled integers exactly as in blueprint 3.1.4.
#include <cstddef>
#include <cstdint>
#include "tg_types.h"

namespace tg {
constexpr uint8_t kMagic0 = 0x54, kMagic1 = 0x47, kProtoVersion = 1;
constexpr size_t  kHeaderLen = 14, kCrcLen = 2, kVideoSubHeaderLen = 12, kVideoHeaderTotal = 26;
constexpr size_t  kLenHello = 16, kLenHeartbeat = 12, kLenSetpoint = 16, kLenCommand = 12, kLenHelloAck = 36,
                  kLenTelemetry = 40, kLenStatus = 32, kLenCommandAck = 12, kLenEvent = 16;
constexpr size_t  kMinDatagram = kHeaderLen + kCrcLen;   // 16
constexpr size_t  kMaxDatagram = 256;
constexpr uint32_t kMaxVideoFrameLen = 357000;
constexpr size_t  kVideoChunkDataMax = 1400;

struct Header { MsgType type; uint16_t session_id; uint16_t seq; uint32_t timestamp_ms; uint16_t payload_len; };

struct HelloMsg { uint8_t proto_min, proto_max; uint16_t app_caps; uint32_t session_nonce; uint16_t video_rx_port;
                  uint8_t video_profile_req; uint32_t app_build; };
struct HelloAckMsg { uint8_t result, proto_version, target_type, video_profile; uint16_t session_id;
                  uint8_t fw_major, fw_minor; uint16_t fw_patch;
                  uint16_t tilt_max_manual, tilt_max_assist, yaw_rate_max_manual, yaw_rate_max_assist, thr_rel_up, thr_rel_down;
                  uint32_t session_nonce_echo, capabilities, boot_id; };
struct HeartbeatMsg { uint16_t rtt_ms, telem_loss_permille, video_fps_x10, video_drop_permille, app_flags; uint8_t phone_batt_pct; };
struct SetpointMsg { int16_t roll_cmd, pitch_cmd, yaw_rate_cmd, throttle_cmd; uint8_t source, flags; uint16_t track_age_ms;
                  uint8_t track_quality, assist_submode; };
struct CommandMsg { uint8_t cmd_id; uint16_t cmd_seq; int32_t arg0, arg1; };
struct CommandAckMsg { uint8_t cmd_id, result; uint16_t cmd_seq; int32_t value; uint8_t state_after; uint16_t prearm_fail_mask; };
struct TelemetryMsg { uint8_t state, last_reason; uint16_t status_flags; int16_t roll, pitch, yaw, yaw_rate;
                  uint16_t vbat_mv, vbat_comp_mv, current_ca, mah_used, throttle_out, hover_thr, echo_hb_seq, echo_hb_hold_ms,
                  last_sp_seq, sp_age_ms, sp_loss_permille; int8_t rssi_dbm; uint8_t thr_ceiling_pct;
                  uint16_t prearm_fail_mask; int16_t alt_cm; };
struct StatusMsg { uint32_t uptime_s; uint16_t heap_free_kb, heap_min_kb, psram_free_kb, heap_largest_kb;
                  uint8_t cpu0_pct, cpu1_pct; uint16_t loop_max_us, cam_fps_x10, tx_fps_x10, frames_dropped;
                  uint8_t video_profile, jpeg_quality, sd_state, degrade_level; int8_t temp_c; uint8_t reset_reason;
                  uint16_t fault_flags; uint8_t fc_mode_code, wifi_channel; };
struct EventMsg { uint16_t event_code; uint8_t severity, arg_count; int32_t arg0, arg1, arg2; };
struct VideoChunkHeader { uint16_t frame_id; uint8_t chunk_idx, chunk_count; uint32_t frame_len, capture_ts_ms; };

namespace app_caps {
constexpr uint16_t TOUCH = 1u << 0, GESTURE_FRONT_CAMERA = 1u << 1, GESTURE_DRONE_FEED = 1u << 2, TRACKER = 1u << 3,
    GAMEPAD = 1u << 4, RECORDER = 1u << 5;
constexpr uint16_t RESERVED_MASK = 0xFFC0;
}
namespace hello_result {
constexpr uint8_t OK = 0, BUSY = 1, VERSION = 2;
}

// Fixed payload length of a control message type, or 0 when the type has none (VIDEO_CHUNK) or is unknown.
size_t fixedPayloadLen(uint8_t msg_type);
}  // namespace tg
