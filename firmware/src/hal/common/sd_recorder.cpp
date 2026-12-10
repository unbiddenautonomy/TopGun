#include "tg_build.h"
#if TG_FEATURE_SD
#include "sd_recorder.h"
#include <cerrno>
#include <cstring>
#include <sys/stat.h>
#include <unistd.h>
#include "driver/sdspi_host.h"
#include "esp_heap_caps.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "tg_config.h"
#include "tgv_format.h"

namespace tg {

namespace {
constexpr const char* kMount = "/sdcard";
constexpr const char* kDir = "/sdcard/TG";
constexpr uint32_t kSyncMs = 1000;
constexpr uint32_t kSlowWriteMs = 50;
constexpr uint32_t kPauseMs = 10000;
constexpr uint8_t  kMaxPauses = 3;
// Ring record: u32 jpeg_len, u32 capture_ts_ms, u16 width, u16 height, then the JPEG, padded to 4 bytes.
constexpr size_t kRingRecordHeader = 12;
size_t padded(size_t n) { return (n + 3u) & ~static_cast<size_t>(3u); }
}  // namespace

SdRecorder::SdRecorder(const IClock& clock, EventLog& events) : clock_(clock), events_(events) {}

Status SdRecorder::begin(const Config& cfg) {
    ring_ = static_cast<uint8_t*>(heap_caps_malloc(cfg::kSdRingBytes, MALLOC_CAP_SPIRAM));
    ring_sem_ = xSemaphoreCreateBinary();
    if (ring_ == nullptr || ring_sem_ == nullptr) {
        state_.store(static_cast<uint8_t>(SdState::ERROR));
        return Status::ERR_IO;
    }
    spi_bus_config_t bus{};
    bus.mosi_io_num = cfg.mosi_gpio;
    bus.miso_io_num = cfg.miso_gpio;
    bus.sclk_io_num = cfg.sck_gpio;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 4096;
    if (spi_bus_initialize(static_cast<spi_host_device_t>(cfg.spi_host), &bus, SDSPI_DEFAULT_DMA) != ESP_OK) {
        state_.store(static_cast<uint8_t>(SdState::ERROR));
        return Status::ERR_IO;
    }
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = cfg.spi_host;
    host.max_freq_khz = static_cast<int>(cfg.max_freq_khz);
    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = static_cast<gpio_num_t>(cfg.cs_gpio);
    slot.host_id = static_cast<spi_host_device_t>(cfg.spi_host);
    esp_vfs_fat_sdmmc_mount_config_t mount{};
    mount.format_if_mount_failed = false;
    mount.max_files = 2;
    mount.allocation_unit_size = 16 * 1024;
    sdmmc_card_t* card = nullptr;
    const esp_err_t err = esp_vfs_fat_sdspi_mount(kMount, &host, &slot, &mount, &card);
    if (err == ESP_ERR_TIMEOUT || err == ESP_ERR_NOT_FOUND || err == ESP_ERR_INVALID_RESPONSE) {
        state_.store(static_cast<uint8_t>(SdState::NO_CARD));
        return Status::ERR_NOT_FOUND;
    }
    if (err != ESP_OK) {
        state_.store(static_cast<uint8_t>(SdState::ERROR));
        return Status::ERR_IO;
    }
    mkdir(kDir, 0775);
    refreshFree();
    state_.store(static_cast<uint8_t>(SdState::IDLE));
    return Status::OK;
}

void SdRecorder::refreshFree() {
    uint64_t total = 0, free_bytes = 0;
    if (esp_vfs_fat_info(kMount, &total, &free_bytes) == ESP_OK)
        free_mb_.store(static_cast<uint32_t>(free_bytes / (1024u * 1024u)));
}

CommandResult SdRecorder::start(uint32_t boot_id) {
    const SdState s = state();
    if (s == SdState::NO_CARD || s == SdState::ERROR || s == SdState::NO_SLOT) return CommandResult::ERR_STORAGE;
    if (!allowed_.load()) return CommandResult::ERR_BUSY;
    if (s == SdState::RECORDING || s == SdState::PAUSED_OVERLOAD) return CommandResult::OK;
    if (free_mb_.load() < kTgvMinFreeStartMb) return CommandResult::ERR_STORAGE;
    boot_id_ = boot_id;
    stop_request_.store(false);
    start_request_.store(true);       // tg_sd opens the file before the first record
    pause_count_ = 0;
    state_.store(static_cast<uint8_t>(SdState::RECORDING));
    xSemaphoreGive(ring_sem_);
    return CommandResult::OK;
}

CommandResult SdRecorder::stop() {
    const SdState s = state();
    if (s != SdState::RECORDING && s != SdState::PAUSED_OVERLOAD) return CommandResult::OK;
    stop_request_.store(true);
    xSemaphoreGive(ring_sem_);
    return CommandResult::OK;
}

void SdRecorder::setAllowed(bool allowed) { allowed_.store(allowed); }
SdState SdRecorder::state() const { return static_cast<SdState>(state_.load()); }
uint32_t SdRecorder::freeMb() const { return free_mb_.load(); }
uint8_t SdRecorder::pauseCount() const { return pause_count_; }

size_t SdRecorder::ringUsed() const { return ring_head_.load() - ring_tail_.load(); }

void SdRecorder::ringRead(uint32_t pos, uint8_t* dst, size_t n) const {
    const size_t at = pos % cfg::kSdRingBytes;
    const size_t first = n < cfg::kSdRingBytes - at ? n : cfg::kSdRingBytes - at;
    std::memcpy(dst, ring_ + at, first);
    if (first < n) std::memcpy(dst + first, ring_, n - first);
}

void SdRecorder::frameTap(void* ctx, const uint8_t* jpeg, size_t len, uint32_t ts, uint16_t width, uint16_t height) {
    auto* self = static_cast<SdRecorder*>(ctx);
    if (self->state() != SdState::RECORDING || !self->allowed_.load() || self->ring_ == nullptr) return;
    const size_t need = padded(kRingRecordHeader + len);
    const size_t used = self->ringUsed();
    if (need > cfg::kSdRingBytes - used) return;                 // ring full: the frame is dropped
    uint8_t hdr[kRingRecordHeader];
    std::memcpy(hdr, &len, 4);                                   // native little-endian, read back by tg_sd only
    std::memcpy(hdr + 4, &ts, 4);
    std::memcpy(hdr + 8, &width, 2);
    std::memcpy(hdr + 10, &height, 2);
    uint32_t head = self->ring_head_.load();
    auto put = [self, &head](const uint8_t* src, size_t n) {
        const size_t at = head % cfg::kSdRingBytes;
        const size_t first = n < cfg::kSdRingBytes - at ? n : cfg::kSdRingBytes - at;
        std::memcpy(self->ring_ + at, src, first);
        if (first < n) std::memcpy(self->ring_, src + first, n - first);
        head += static_cast<uint32_t>(n);
    };
    put(hdr, kRingRecordHeader);
    put(jpeg, len);
    head = self->ring_head_.load() + static_cast<uint32_t>(need);
    self->ring_head_.store(head);
    xSemaphoreGive(self->ring_sem_);
}

void SdRecorder::postState(int32_t detail) {
    EventRecord e{};
    e.code = event_code::SD_STATE;
    e.severity = state() == SdState::ERROR ? 3 : 1;
    e.arg_count = 3;
    e.arg[0] = state_.load();
    e.arg[1] = detail;
    e.arg[2] = static_cast<int32_t>(free_mb_.load());
    e.t_ms = clock_.nowMs();
    events_.post(e);
}

bool SdRecorder::openPart(uint16_t width, uint16_t height) {
    closeFile();
    char name[24];
    if (part_ == 0) {
        // A name that exists bumps the id by 1, at most 16 times.
        name_id_ = static_cast<uint16_t>(boot_id_ & 0xFFFF);
        uint8_t bumps = 0;
        for (;;) {
            tgvFileName(name, name_id_, 0);
            struct stat st{};
            if (stat(name, &st) != 0) break;
            if (++bumps > kTgvMaxNameBumps) return false;
            ++name_id_;
        }
    }
    tgvFileName(name, name_id_, part_);
    file_ = std::fopen(name, "wb");
    if (file_ == nullptr) return false;
    uint8_t hdr[kTgvHeaderLen];
    tgvEncodeHeader(hdr, width, height, boot_id_);
    if (std::fwrite(hdr, 1, sizeof hdr, file_) != sizeof hdr) return false;
    width_ = width;
    height_ = height;
    file_bytes_ = kTgvHeaderLen;
    ++part_;
    return true;
}

void SdRecorder::closeFile() {
    if (file_ == nullptr) return;
    std::fflush(file_);
    fsync(fileno(file_));
    std::fclose(file_);
    file_ = nullptr;
}

void SdRecorder::fail(int err) {
    closeFile();
    state_.store(static_cast<uint8_t>(SdState::ERROR));
    ring_tail_.store(ring_head_.load());
    postState(err);
}

void SdRecorder::pause(uint32_t now_ms) {
    ++pause_count_;
    ring_tail_.store(ring_head_.load());           // frames are dropped while paused
    if (pause_count_ >= kMaxPauses) {               // the third pause of a recording closes the file
        closeFile();
        state_.store(static_cast<uint8_t>(SdState::IDLE));
        postState(pause_count_);
        return;
    }
    state_.store(static_cast<uint8_t>(SdState::PAUSED_OVERLOAD));
    pause_until_ms_ = now_ms + kPauseMs;
    postState(pause_count_);
}

void SdRecorder::taskLoop() {
    for (;;) {
        xSemaphoreTake(ring_sem_, pdMS_TO_TICKS(100));
        const uint32_t now = clock_.nowMs();
        SdState s = state();

        if (stop_request_.exchange(false) && (s == SdState::RECORDING || s == SdState::PAUSED_OVERLOAD)) {
            closeFile();
            ring_tail_.store(ring_head_.load());
            state_.store(static_cast<uint8_t>(SdState::IDLE));
            refreshFree();
            postState(0);
            continue;
        }
        if (start_request_.exchange(false)) {
            part_ = 0;
            width_ = height_ = 0;
            last_sync_ms_ = now;
            postState(0);
        }
        if (s == SdState::PAUSED_OVERLOAD) {
            if (!allowed_.load()) continue;
            if (static_cast<int32_t>(now - pause_until_ms_) >= 0) {
                state_.store(static_cast<uint8_t>(SdState::RECORDING));
                postState(pause_count_);
            }
            continue;
        }
        if (s != SdState::RECORDING) continue;
        if (!allowed_.load()) { pause(now); continue; }    // degrade level 2 pauses
        if (ringUsed() * 4 > cfg::kSdRingBytes * 3) { pause(now); continue; }   // ring above 75 %

        // Drain whole records.
        while (ringUsed() >= kRingRecordHeader && state() == SdState::RECORDING) {
            const uint32_t tail = ring_tail_.load();
            uint8_t hdr[kRingRecordHeader];
            ringRead(tail, hdr, kRingRecordHeader);
            uint32_t len = 0, ts = 0;
            uint16_t w = 0, h = 0;
            std::memcpy(&len, hdr, 4);
            std::memcpy(&ts, hdr + 4, 4);
            std::memcpy(&w, hdr + 8, 2);
            std::memcpy(&h, hdr + 10, 2);
            if (file_ == nullptr || w != width_ || h != height_ || file_bytes_ + kTgvRecordHeaderLen + len > kTgvPartBytes) {
                if (!openPart(w, h)) { fail(errno); break; }
            }
            const uint32_t t0 = clock_.nowMs();
            uint8_t rec[kTgvRecordHeaderLen];
            tgvEncodeRecordHeader(rec, ts, len);
            bool ok_write = std::fwrite(rec, 1, sizeof rec, file_) == sizeof rec;
            uint32_t done = 0;
            while (ok_write && done < len) {
                const uint32_t n = (len - done) < sizeof record_buf_ ? (len - done) : sizeof record_buf_;
                ringRead(tail + kRingRecordHeader + done, record_buf_, n);
                ok_write = std::fwrite(record_buf_, 1, n, file_) == n;
                done += n;
            }
            ring_tail_.store(tail + static_cast<uint32_t>(padded(kRingRecordHeader + len)));
            if (!ok_write) { fail(errno); break; }
            file_bytes_ += kTgvRecordHeaderLen + len;
            if (clock_.nowMs() - t0 > kSlowWriteMs) { pause(clock_.nowMs()); break; }   // one write longer than 50 ms
        }

        if (file_ != nullptr && clock_.nowMs() - last_sync_ms_ >= kSyncMs) {
            last_sync_ms_ = clock_.nowMs();
            if (std::fflush(file_) != 0 || fsync(fileno(file_)) != 0) { fail(errno); continue; }
            refreshFree();
            if (free_mb_.load() < kTgvMinFreeRunMb) {       // recording stops below 16 MB
                closeFile();
                state_.store(static_cast<uint8_t>(SdState::IDLE));
                postState(0);
            }
        }
    }
}

}  // namespace tg
#endif
