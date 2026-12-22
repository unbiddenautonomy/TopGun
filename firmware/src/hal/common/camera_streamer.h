#pragma once
#include "tg_build.h"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include "esp_camera.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "app/shared_state.h"
#include "hal_policy.h"
#include "tg_types.h"
#include "udp_endpoint.h"
#include "video_chunker.h"

namespace tg {

class CameraStreamer {
public:
    struct Config { uint32_t xclk_hz; bool vflip; bool hmirror; uint8_t default_profile; };   // parameters 17, 18, 19, 16
    struct Stats {                       // refreshed by tg_video once per 1000 ms window
        uint16_t cam_fps_x10;            // frames captured
        uint16_t tx_fps_x10;             // frames sent whole
        uint16_t frames_dropped;         // since boot, saturating: skipped for the cap, abandoned, or too large
        uint16_t chunk_fail_permille;    // chunks that failed after 3 retries per chunks attempted
        uint16_t frame_send_ms_mean;
        uint8_t  profile, jpeg_quality, fps_cap;
        uint16_t sensor_pid;             // 0 when no sensor answered
        uint8_t  zoom;                   // zoom in effect, 1 or 2 (I-25)
    };
    using FrameTap = void (*)(void* ctx, const uint8_t* jpeg, size_t len, uint32_t capture_ts_ms, uint16_t width, uint16_t height);

    CameraStreamer(UdpEndpoint& video_socket, const IClock& clock, SemaphoreHandle_t& video_ctrl_mutex,
                   const VideoControl& control, QueueHandle_t& session_mailbox, EventLog& events);
    Status begin(const Config& cfg);                 // esp_camera_init(). ERR_IO sets CAM_FAULT, and tg_video is not started.
    void   setFrameTap(FrameTap tap, void* ctx);     // before the task starts. SdRecorder::frameTap.
    // Every good frame while video is on, with or without an app session: BenchWebServer::frameTap (I-26).
    void   setBenchTap(FrameTap tap, void* ctx);     // before the task starts
    void   taskLoop();                               // body of tg_video. Never returns.
    Stats  stats() const;                            // any task
    bool   faulted() const;                          // 3 capture timeouts in a row
private:
    void applySettings(const VideoSettings& s, uint32_t now_ms);
    void applyZoom(sensor_t* s, const VideoSettings& v);
    void postZoomEvent(uint32_t now_ms);
    void closeWindow(uint32_t now_ms);
    UdpEndpoint& socket_; const IClock& clock_; SemaphoreHandle_t& ctrl_mutex_; const VideoControl& control_;
    QueueHandle_t& session_mailbox_; EventLog& events_; FrameTap tap_ = nullptr; void* tap_ctx_ = nullptr;
    FrameTap bench_tap_ = nullptr; void* bench_ctx_ = nullptr;
    VideoChunker chunker_; uint8_t staging_[1428] = {}; uint32_t control_generation_ = 0, last_sent_ms_ = 0;
    uint8_t discard_frames_ = 0, timeout_streak_ = 0;
    VideoControl local_control_{}; VideoSettings active_{1, 20, 12, 1}; bool have_control_ = false;
    std::atomic<bool> faulted_{false};
    // I-25 zoom, tg_video only. The event goes out with the first frame captured at the new zoom, then every
    // kZoomRepeatMs for kZoomRepeatForMs, and once for every newly bound session.
    uint8_t zoom_in_effect_ = 1; CamZoomResult zoom_result_ = CamZoomResult::OK; bool zoom_event_pending_ = false;
    uint16_t sensor_pid_ = 0;
    uint32_t zoom_switch_ts_ = 0, zoom_repeat_until_ms_ = 0, zoom_next_repeat_ms_ = 0, session_generation_seen_ = 0;
    // 1000 ms statistics window, tg_video only
    uint32_t win_start_ms_ = 0, win_captured_ = 0, win_sent_ = 0, win_chunks_ = 0, win_chunk_fail_ = 0, win_send_ms_sum_ = 0;
    uint32_t dropped_total_ = 0;
    mutable portMUX_TYPE stats_lock_ = portMUX_INITIALIZER_UNLOCKED; Stats stats_{};
};

}  // namespace tg
