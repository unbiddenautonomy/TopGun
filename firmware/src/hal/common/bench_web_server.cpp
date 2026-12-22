#include "tg_build.h"
#include "bench_web_server.h"
#if TG_FEATURE_WEB
#include <cstdio>
#include <cstring>
#include "bench_page.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tg_config.h"

namespace tg {

namespace {
constexpr const char* kTag = "tg_web";
constexpr size_t   kChunk = 2048;            // the open flag is checked between chunks
constexpr uint32_t kFrameWaitMs = 200;       // how long /api/frame.jpg waits for the camera
constexpr uint32_t kStartRetryMs = 5000;
constexpr const char* kCsp = "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src blob: data:; "
                             "connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'";

esp_err_t refuse(httpd_req_t* req, const char* status) {
    httpd_resp_set_status(req, status);
    httpd_resp_set_hdr(req, "Connection", "close");
    httpd_resp_send(req, nullptr, 0);
    return ESP_FAIL;                         // closes the connection
}

esp_err_t sendJson(httpd_req_t* req, const char* text, size_t len) {
    if (len == 0) return refuse(req, "500 Internal Server Error");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, text, static_cast<ssize_t>(len));
}
}  // namespace

BenchWebServer::BenchWebServer(const Hooks& hooks, const IClock& clock, TargetType target)
    : hooks_(hooks), clock_(clock), target_(target) {}

Status BenchWebServer::begin() {
    auto* buf = static_cast<uint8_t*>(heap_caps_malloc(web::kFrameBytes, MALLOC_CAP_SPIRAM));
    if (buf == nullptr) return Status::ERR_NO_MEM;
    slot_.attach(buf, web::kFrameBytes);
    return Status::OK;
}

void BenchWebServer::frameTap(void* ctx, const uint8_t* jpeg, size_t len, uint32_t capture_ts_ms, uint16_t width, uint16_t height) {
    auto* self = static_cast<BenchWebServer*>(ctx);
    if (!self->open_.load(std::memory_order_acquire)) return;
    self->slot_.offer(jpeg, len, capture_ts_ms, width, height, self->clock_.nowMs());
}

Status BenchWebServer::start() {
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.core_id = cfg::kWeb.core;
    c.task_priority = cfg::kWeb.priority;
    c.stack_size = cfg::kWebServerStack;
    c.max_open_sockets = 4;                  // with the server's own 3 and the 2 UDP sockets: 9 of lwIP's 10
    c.backlog_conn = 2;
    c.lru_purge_enable = true;
    c.recv_wait_timeout = 1;                 // seconds. Bounds how long a silent browser can hold up closing.
    c.send_wait_timeout = 1;
    c.max_req_hdr_len = 2048;                // desktop browsers send more than the 1024 default
    c.max_uri_handlers = web::kRouteCount;
    c.global_user_ctx = this;
    c.global_user_ctx_free_fn = [](void*) {};
    if (httpd_start(&server_, &c) != ESP_OK) {
        server_ = nullptr;
        return Status::ERR_NO_MEM;
    }
    for (const web::Route& r : web::kRoutes) {
        httpd_uri_t u{};
        u.uri = r.path;
        u.method = std::strcmp(r.method, "POST") == 0 ? HTTP_POST : HTTP_GET;
        u.handler = &onRequest;
        if (httpd_register_uri_handler(server_, &u) != ESP_OK) ESP_LOGE(kTag, "route %s failed", r.path);
    }
    return Status::OK;
}

void BenchWebServer::setAllowed(bool allowed) {
    open_.store(allowed, std::memory_order_release);   // first: a running handler stops at its next chunk
    if (!allowed) {
        retry_wait_ = false;
        if (server_ == nullptr) return;
        httpd_stop(server_);
        server_ = nullptr;
        ESP_LOGI(kTag, "bench page closed");
        return;
    }
    if (server_ != nullptr) return;
    const uint32_t now = clock_.nowMs();
    if (retry_wait_ && static_cast<uint32_t>(now - retry_ms_) < kStartRetryMs) return;
    retry_wait_ = start() != Status::OK;
    retry_ms_ = now;
    if (retry_wait_) ESP_LOGE(kTag, "bench page could not start");
    else ESP_LOGI(kTag, "bench page open on port 80");
}

esp_err_t BenchWebServer::onRequest(httpd_req_t* req) {
    auto* self = static_cast<BenchWebServer*>(httpd_get_global_user_ctx(req->handle));
    if (!self->open_.load(std::memory_order_acquire)) return refuse(req, "503 Service Unavailable");
    char host[32];
    if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof host) != ESP_OK || !web::hostAllowed(host))
        return refuse(req, "403 Forbidden");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    if (req->method == HTTP_POST) {
        char mark[4];
        if (httpd_req_get_hdr_value_str(req, web::kWriteHeader, mark, sizeof mark) != ESP_OK || std::strcmp(mark, "1") != 0)
            return refuse(req, "403 Forbidden");
    }
    const char* query = std::strchr(req->uri, '?');
    const size_t n = query != nullptr ? static_cast<size_t>(query - req->uri) : std::strlen(req->uri);
    const auto is = [&](const char* path) { return std::strlen(path) == n && std::strncmp(req->uri, path, n) == 0; };
    if (is("/")) return self->page(req);
    if (is("/api/status")) return self->status(req);
    if (is("/api/params")) return self->params(req);
    if (is("/api/frame.jpg")) return self->frame(req);
    if (is("/api/param")) return self->param(req);
    if (is("/api/save")) return self->save(req);
    return refuse(req, "404 Not Found");
}

esp_err_t BenchWebServer::sendChunks(httpd_req_t* req, const uint8_t* data, size_t len) {
    for (size_t off = 0; off < len; off += kChunk) {
        if (!open_.load(std::memory_order_acquire)) return ESP_FAIL;
        const size_t n = len - off < kChunk ? len - off : kChunk;
        const esp_err_t e = httpd_resp_send_chunk(req, reinterpret_cast<const char*>(data + off), static_cast<ssize_t>(n));
        if (e != ESP_OK) return e;
    }
    return httpd_resp_send_chunk(req, nullptr, 0);
}

esp_err_t BenchWebServer::page(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Content-Security-Policy", kCsp);
    return sendChunks(req, kBenchPageGz, kBenchPageGzLen);
}

esp_err_t BenchWebServer::status(httpd_req_t* req) {
    web::StatusView v{};
    if (!hooks_.status(hooks_.ctx, v)) return refuse(req, "503 Service Unavailable");
    return sendJson(req, text_, web::writeStatusJson(text_, sizeof text_, v));
}

esp_err_t BenchWebServer::params(httpd_req_t* req) {
    httpd_resp_set_type(req, "application/json");
    bool first = true;
    for (const ParamDef& d : kParamTable) {
        if (!paramForTarget(d, target_)) continue;
        text_[0] = first ? '[' : ',';
        first = false;
        const size_t n = web::writeParamJson(text_ + 1, sizeof text_ - 1, d, hooks_.paramValue(hooks_.ctx, d.id), target_);
        if (n == 0 || !open_.load(std::memory_order_acquire)) return ESP_FAIL;
        const esp_err_t e = httpd_resp_send_chunk(req, text_, static_cast<ssize_t>(n + 1));
        if (e != ESP_OK) return e;
    }
    const esp_err_t e = httpd_resp_send_chunk(req, "]", 1);
    return e != ESP_OK ? e : httpd_resp_send_chunk(req, nullptr, 0);
}

esp_err_t BenchWebServer::frame(httpd_req_t* req) {
    web::FrameSlot::Frame f{};
    const uint32_t t0 = clock_.nowMs();
    slot_.want(t0);
    while (!slot_.take(clock_.nowMs(), f)) {
        if (!open_.load(std::memory_order_acquire)) return ESP_FAIL;
        if (static_cast<uint32_t>(clock_.nowMs() - t0) >= kFrameWaitMs) {
            httpd_resp_set_status(req, "204 No Content");
            return httpd_resp_send(req, nullptr, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    char size[16];
    std::snprintf(size, sizeof size, "%ux%u", f.width, f.height);
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "X-Frame-Size", size);
    const esp_err_t e = sendChunks(req, f.data, f.len);
    slot_.release();
    return e;
}

esp_err_t BenchWebServer::param(httpd_req_t* req) {
    char body[40];
    if (req->content_len == 0 || req->content_len > sizeof body) return refuse(req, "400 Bad Request");
    size_t got = 0;
    while (got < req->content_len) {
        const int n = httpd_req_recv(req, body + got, req->content_len - got);
        if (n <= 0) return ESP_FAIL;
        got += static_cast<size_t>(n);
    }
    uint8_t id = 0;
    int32_t value = 0, current = 0;
    if (!web::parseParamForm(body, got, id, value)) return refuse(req, "400 Bad Request");
    // Checked again here: the app may have connected while the body arrived.
    const CommandResult r = open_.load(std::memory_order_acquire) ? hooks_.paramSet(hooks_.ctx, id, value, current)
                                                                  : CommandResult::ERR_STATE;
    return sendJson(req, text_, web::writeResultJson(text_, sizeof text_, r, current));
}

esp_err_t BenchWebServer::save(httpd_req_t* req) {
    if (req->content_len != 0) return refuse(req, "400 Bad Request");
    const CommandResult r = open_.load(std::memory_order_acquire) ? hooks_.paramSave(hooks_.ctx) : CommandResult::ERR_STATE;
    return sendJson(req, text_, web::writeResultJson(text_, sizeof text_, r, 0));
}

}  // namespace tg
#endif
