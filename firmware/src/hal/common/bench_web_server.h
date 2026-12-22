#pragma once
// HTTP server of the bench-check page (I-26). It runs only while web::BenchGate allows it, on the ground with the motors
// stopped and no app in contact, and is torn down with its sockets and memory otherwise.
#include "tg_build.h"
#if TG_FEATURE_WEB
#include <atomic>
#include "esp_http_server.h"
#include "bench_web.h"

namespace tg {

class BenchWebServer {
public:
    // Everything the server can reach. There is deliberately no hook for commands, setpoints, or motors.
    struct Hooks {
        void* ctx;
        bool (*status)(void* ctx, web::StatusView& out);                              // false: no snapshot yet
        int32_t (*paramValue)(void* ctx, uint8_t id);
        CommandResult (*paramSet)(void* ctx, uint8_t id, int32_t value, int32_t& current_out);
        CommandResult (*paramSave)(void* ctx);                                        // OK: started
    };
    BenchWebServer(const Hooks& hooks, const IClock& clock, TargetType target);
    Status begin();                 // allocates the frame buffer in PSRAM. ERR_NO_MEM: the page runs without video.
    void   setAllowed(bool allowed);   // tg_web only. Starts or stops the server, and returns when that is done.
    bool   running() const { return server_ != nullptr; }
    // CameraStreamer::FrameTap, called by tg_video. One atomic load unless a browser is watching.
    static void frameTap(void* ctx, const uint8_t* jpeg, size_t len, uint32_t capture_ts_ms, uint16_t width, uint16_t height);
private:
    static esp_err_t onRequest(httpd_req_t* req);   // every route: host check, open check, then the handler
    esp_err_t page(httpd_req_t* req);
    esp_err_t status(httpd_req_t* req);
    esp_err_t params(httpd_req_t* req);
    esp_err_t frame(httpd_req_t* req);
    esp_err_t param(httpd_req_t* req);
    esp_err_t save(httpd_req_t* req);
    esp_err_t sendChunks(httpd_req_t* req, const uint8_t* data, size_t len);   // gives up as soon as the server must close
    Status start();
    Hooks hooks_; const IClock& clock_; TargetType target_;
    httpd_handle_t server_ = nullptr; std::atomic<bool> open_{false}; uint32_t retry_ms_ = 0; bool retry_wait_ = false;
    web::FrameSlot slot_; char text_[web::kStatusJsonMax] = {};   // server task only
};

}  // namespace tg
#endif
