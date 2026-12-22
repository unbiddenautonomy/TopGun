#include "tg_build.h"
#include "camera_streamer.h"
#include <cstring>
#include "camera_zoom.h"
#include "esp_camera.h"
#include "tg_config.h"

namespace tg {

namespace {
constexpr uint8_t  kTimeoutsForFault = 3;
constexpr uint32_t kFaultRetryMs = 1000;
constexpr uint8_t  kSendRetries = 3;
constexpr uint32_t kNoMemWaitMs = 2;
constexpr uint32_t kWindowMs = 1000;
constexpr uint32_t kZoomRepeatMs = 2000, kZoomRepeatForMs = 10000;

framesize_t frameSizeFor(uint8_t profile) {
    switch (profile) {
        case 0:  return FRAMESIZE_QVGA;
        case 2:  return FRAMESIZE_SVGA;
        default: return FRAMESIZE_VGA;
    }
}

uint16_t sat16(uint32_t v) { return static_cast<uint16_t>(v > 65535u ? 65535u : v); }
}  // namespace

CameraStreamer::CameraStreamer(UdpEndpoint& video_socket, const IClock& clock, SemaphoreHandle_t& video_ctrl_mutex,
                               const VideoControl& control, QueueHandle_t& session_mailbox, EventLog& events)
    : socket_(video_socket), clock_(clock), ctrl_mutex_(video_ctrl_mutex), control_(control),
      session_mailbox_(session_mailbox), events_(events) {}

Status CameraStreamer::begin(const Config& cfg) {
    camera_config_t c{};
    c.pin_pwdn = -1;
    c.pin_reset = -1;
    c.pin_xclk = cfg::kCamXclk;
    c.pin_sccb_sda = cfg::kCamSda;
    c.pin_sccb_scl = cfg::kCamScl;
    c.pin_d7 = cfg::kCamD7; c.pin_d6 = cfg::kCamD6; c.pin_d5 = cfg::kCamD5; c.pin_d4 = cfg::kCamD4;
    c.pin_d3 = cfg::kCamD3; c.pin_d2 = cfg::kCamD2; c.pin_d1 = cfg::kCamD1; c.pin_d0 = cfg::kCamD0;
    c.pin_vsync = cfg::kCamVsync;
    c.pin_href = cfg::kCamHref;
    c.pin_pclk = cfg::kCamPclk;
    c.xclk_freq_hz = static_cast<int>(cfg.xclk_hz);
    c.ledc_timer = LEDC_TIMER_0;
    c.ledc_channel = LEDC_CHANNEL_0;
    c.pixel_format = PIXFORMAT_JPEG;
    c.frame_size = FRAMESIZE_SVGA;          // buffers sized for the largest profile
    c.jpeg_quality = 10;
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;
    if (esp_camera_init(&c) != ESP_OK) {
        faulted_.store(true);
        return Status::ERR_IO;
    }
    sensor_t* s = esp_camera_sensor_get();
    if (s == nullptr) {
        faulted_.store(true);
        return Status::ERR_IO;
    }
    s->set_vflip(s, cfg.vflip ? 1 : 0);
    s->set_hmirror(s, cfg.hmirror ? 1 : 0);
    VideoControl initial{};
    initial.requested_profile = cfg.default_profile > 2 ? 1 : cfg.default_profile;
    initial.forced_profile = 0xFF;
    initial.enabled = true;
    active_ = resolveVideo(initial);
    s->set_framesize(s, frameSizeFor(active_.profile));
    s->set_quality(s, active_.jpeg_quality);
    portENTER_CRITICAL(&stats_lock_);
    stats_.sensor_pid = s->id.PID;
    sensor_pid_ = s->id.PID;
    stats_.profile = active_.profile;
    stats_.jpeg_quality = active_.jpeg_quality;
    stats_.fps_cap = active_.fps_cap;
    stats_.zoom = 1;
    portEXIT_CRITICAL(&stats_lock_);
    return Status::OK;
}

void CameraStreamer::setFrameTap(FrameTap tap, void* ctx) {
    tap_ = tap;
    tap_ctx_ = ctx;
}

void CameraStreamer::setBenchTap(FrameTap tap, void* ctx) {
    bench_tap_ = tap;
    bench_ctx_ = ctx;
}

CameraStreamer::Stats CameraStreamer::stats() const {
    portENTER_CRITICAL(&stats_lock_);
    const Stats s = stats_;
    portEXIT_CRITICAL(&stats_lock_);
    return s;
}

bool CameraStreamer::faulted() const { return faulted_.load(); }

void CameraStreamer::applySettings(const VideoSettings& v, uint32_t now_ms) {
    sensor_t* s = esp_camera_sensor_get();
    if (s != nullptr) {
        const bool geometry = v.profile != active_.profile || v.zoom != active_.zoom;
        if (geometry) applyZoom(s, v);
        // A sensor mode change can reload the sensor's own JPEG settings, so the quality follows every geometry change.
        if (geometry || v.jpeg_quality != active_.jpeg_quality) s->set_quality(s, v.jpeg_quality);
    }
    active_ = v;
    discard_frames_ = 2;
    EventRecord e{};
    e.code = event_code::VIDEO_PROFILE;
    e.severity = 1;
    e.arg_count = 3;
    e.arg[0] = v.profile;
    e.arg[1] = v.fps_cap;
    e.arg[2] = v.jpeg_quality;
    e.t_ms = now_ms;
    events_.post(e);
}

// The profile's full field first, which also undoes a 2x window, then the 2x window when asked for (I-25). A failed
// window goes back to the full field. The event waits for the first frame captured after the discards.
void CameraStreamer::applyZoom(sensor_t* s, const VideoSettings& v) {
    s->set_framesize(s, frameSizeFor(v.profile));
    uint8_t zoom = 1;
    CamZoomResult result = CamZoomResult::OK;
    if (v.zoom == 2) {
        const SensorWindow w = cameraZoomWindow(s->id.PID, v.profile);
        if (!w.ok || s->set_res_raw == nullptr) {
            result = CamZoomResult::UNSUPPORTED;
        } else if (s->set_res_raw(s, w.start_x, w.start_y, w.end_x, w.end_y, w.offset_x, w.offset_y, w.total_x,
                                  w.total_y, w.output_x, w.output_y, w.scale, w.binning) != 0) {
            result = CamZoomResult::SENSOR_ERROR;
            s->set_framesize(s, frameSizeFor(v.profile));
        } else {
            zoom = 2;
        }
    }
    if (zoom != zoom_in_effect_ || result != CamZoomResult::OK) {
        zoom_in_effect_ = zoom;
        zoom_result_ = result;
        zoom_event_pending_ = true;
    }
}

void CameraStreamer::postZoomEvent(uint32_t now_ms) {
    EventRecord e{};
    e.code = event_code::CAM_ZOOM;
    e.severity = zoom_result_ == CamZoomResult::OK ? 1 : 2;
    e.arg_count = 3;
    e.arg[0] = zoom_in_effect_;
    e.arg[1] = static_cast<int32_t>(zoom_switch_ts_);
    // A camera without a 2x window says so at 1x too, so the app can hide its zoom control.
    const CamZoomResult r = zoom_result_ == CamZoomResult::OK && !cameraZoomSupported(sensor_pid_)
                                ? CamZoomResult::UNSUPPORTED : zoom_result_;
    e.arg[2] = static_cast<int32_t>(r);
    e.t_ms = now_ms;
    events_.post(e);
}

void CameraStreamer::closeWindow(uint32_t now_ms) {
    const uint32_t span = now_ms - win_start_ms_;
    if (span < kWindowMs) return;
    Stats s = stats();
    s.cam_fps_x10 = sat16(win_captured_ * 10000u / span);
    s.tx_fps_x10 = sat16(win_sent_ * 10000u / span);
    s.frames_dropped = sat16(dropped_total_);
    s.chunk_fail_permille = win_chunks_ == 0 ? 0 : sat16(win_chunk_fail_ * 1000u / win_chunks_);
    s.frame_send_ms_mean = win_sent_ == 0 ? 0 : sat16(win_send_ms_sum_ / win_sent_);
    s.profile = active_.profile;
    s.jpeg_quality = active_.jpeg_quality;
    s.fps_cap = active_.fps_cap;
    s.zoom = zoom_in_effect_;
    portENTER_CRITICAL(&stats_lock_);
    stats_ = s;
    portEXIT_CRITICAL(&stats_lock_);
    win_start_ms_ = now_ms;
    win_captured_ = win_sent_ = win_chunks_ = win_chunk_fail_ = win_send_ms_sum_ = 0;
}

void CameraStreamer::taskLoop() {
    win_start_ms_ = clock_.nowMs();
    for (;;) {
        // 1. Capture. A null frame is a capture timeout.
        camera_fb_t* fb = esp_camera_fb_get();
        if (fb == nullptr) {
            if (timeout_streak_ < 255) ++timeout_streak_;
            if (timeout_streak_ >= kTimeoutsForFault) {
                faulted_.store(true);
                vTaskDelay(pdMS_TO_TICKS(kFaultRetryMs));
            }
            closeWindow(clock_.nowMs());
            continue;
        }
        timeout_streak_ = 0;
        faulted_.store(false);
        ++win_captured_;

        // 2. Capture time stamp: the frame's own esp_timer time, the base of IClock.
        const uint32_t capture_ts_ms =
            static_cast<uint32_t>(static_cast<uint64_t>(fb->timestamp.tv_sec) * 1000u + fb->timestamp.tv_usec / 1000);

        // 3. Video control under the mutex (2 ms at most), and the session.
        if (xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(2)) == pdTRUE) {
            local_control_ = control_;
            have_control_ = true;
            xSemaphoreGive(ctrl_mutex_);
        }
        SessionInfo session{};
        if (xQueuePeek(session_mailbox_, &session, 0) != pdTRUE) session.bound = false;
        const uint32_t now = clock_.nowMs();

        // 4. A new generation applies the resolved profile, cap, and quality, then discards 2 frames.
        if (have_control_ && local_control_.generation != control_generation_) {
            control_generation_ = local_control_.generation;
            const VideoSettings v = resolveVideo(local_control_);
            applySettings(v, now);
        }

        // 4b. Zoom event (I-25): the first frame after the discards is the first at the new zoom. Then the repeats,
        // and one for each newly bound session, so the app always knows which frames are zoomed.
        if (zoom_event_pending_ && discard_frames_ == 0) {
            zoom_event_pending_ = false;
            zoom_switch_ts_ = capture_ts_ms;
            postZoomEvent(now);
            zoom_repeat_until_ms_ = now + kZoomRepeatForMs;
            zoom_next_repeat_ms_ = now + kZoomRepeatMs;
        } else if (zoom_repeat_until_ms_ != 0 && static_cast<int32_t>(now - zoom_next_repeat_ms_) >= 0) {
            postZoomEvent(now);
            zoom_next_repeat_ms_ = now + kZoomRepeatMs;
            if (static_cast<int32_t>(now - zoom_repeat_until_ms_) >= 0) zoom_repeat_until_ms_ = 0;
        }
        if (session.bound && session.generation != session_generation_seen_) {
            // A new session hears the zoom now and twice more, 2 s apart: the app may reset its timeline after
            // handling the first report.
            session_generation_seen_ = session.generation;
            if (!zoom_event_pending_) {
                postZoomEvent(now);
                if (zoom_repeat_until_ms_ == 0) {
                    zoom_repeat_until_ms_ = now + 2 * kZoomRepeatMs;
                    zoom_next_repeat_ms_ = now + kZoomRepeatMs;
                }
            }
        }

        // 4c. Bench-check page (I-27). Returns at once unless a browser is waiting for a frame.
        if (bench_tap_ != nullptr && discard_frames_ == 0 && have_control_ && local_control_.enabled)
            bench_tap_(bench_ctx_, fb->buf, fb->len, capture_ts_ms, static_cast<uint16_t>(fb->width), static_cast<uint16_t>(fb->height));

        // 5. Return the frame unsent when video is off, unbound, inside the frame cap, too large, or being discarded.
        bool send = true;
        if (discard_frames_ > 0) { --discard_frames_; send = false; }
        else if (!have_control_ || !local_control_.enabled || !session.bound) send = false;
        else if (fb->len > kMaxVideoFrameLen) { send = false; ++dropped_total_; }
        else {
            const uint32_t interval = frameIntervalMs(active_.fps_cap);
            if (last_sent_ms_ != 0 && interval > 0 && static_cast<uint32_t>(capture_ts_ms - last_sent_ms_) < interval) {
                send = false;
                ++dropped_total_;
            }
        }

        if (send) {
            // 6. Frame tap (microSD), if one is set.
            if (tap_ != nullptr)
                tap_(tap_ctx_, fb->buf, fb->len, capture_ts_ms, static_cast<uint16_t>(fb->width), static_cast<uint16_t>(fb->height));

            // 7. Chunks: 26 header bytes, data, 2 CRC bytes. ERR_NO_MEM waits 2 ms, at most 3 retries.
            const uint32_t t0 = clock_.nowMs();
            PeerAddr to{session.control_peer.ipv4_be, session.video_port};
            chunker_.setSession(session.session_id);
            chunker_.startFrame(static_cast<uint32_t>(fb->len), capture_ts_ms);
            uint8_t header[26];
            uint16_t crc = 0;
            size_t off = 0, dlen = 0;
            bool whole = true;
            while (chunker_.next(clock_.nowMs(), header, crc, off, dlen)) {
                std::memcpy(staging_, header, 26);
                std::memcpy(staging_ + 26, fb->buf + off, dlen);
                staging_[26 + dlen] = static_cast<uint8_t>(crc & 0xFF);
                staging_[27 + dlen] = static_cast<uint8_t>(crc >> 8);
                ++win_chunks_;
                Status st = socket_.sendTo(to, staging_, 28 + dlen);
                for (uint8_t r = 0; st == Status::ERR_NO_MEM && r < kSendRetries; ++r) {
                    vTaskDelay(pdMS_TO_TICKS(kNoMemWaitMs));
                    st = socket_.sendTo(to, staging_, 28 + dlen);
                }
                if (!ok(st)) {           // the remaining chunks of this frame are not sent
                    ++win_chunk_fail_;
                    whole = false;
                    break;
                }
            }
            if (whole) {
                ++win_sent_;
                win_send_ms_sum_ += clock_.nowMs() - t0;
                last_sent_ms_ = capture_ts_ms;
            } else {
                ++dropped_total_;
            }
        }

        // 8. Return the buffer, then the statistics.
        esp_camera_fb_return(fb);
        closeWindow(clock_.nowMs());
    }
}

}  // namespace tg
