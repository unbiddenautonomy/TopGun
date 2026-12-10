#pragma once
#include "tg_build.h"
#if TG_FEATURE_SD
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "app/shared_state.h"
#include "tg_types.h"

namespace tg {

class SdRecorder {
public:
    struct Config { int spi_host; int sck_gpio, miso_gpio, mosi_gpio, cs_gpio; uint32_t max_freq_khz; };
    // SPI2_HOST, TG_PIN_SD_SCK, TG_PIN_SD_MISO, TG_PIN_SD_MOSI, TG_PIN_SD_CS, 20000
    SdRecorder(const IClock& clock, EventLog& events);
    Status        begin(const Config& cfg);          // mounts FAT at /sdcard. ERR_NOT_FOUND: no card. ERR_IO: mount failed, SD_FAULT.
    CommandResult start(uint32_t boot_id);           // OK, ERR_STORAGE, or ERR_BUSY, as SD_RECORD in 3.1.5
    CommandResult stop();                            // flushes and closes. OK when already idle.
    void          setAllowed(bool allowed);          // DegradeOutputs::sd_allowed. False pauses. Level 3 calls stop().
    SdState       state() const;
    uint32_t      freeMb() const;
    uint8_t       pauseCount() const;
    // Called by tg_video. Copies one record into sd_ring, or drops it when recording is off, paused, or the ring is full. Never blocks.
    static void   frameTap(void* ctx, const uint8_t* jpeg, size_t len, uint32_t capture_ts_ms, uint16_t width, uint16_t height);
    void          taskLoop();                        // body of tg_sd. Never returns.
private:
    bool    openPart(uint16_t width, uint16_t height);   // tg_sd only
    void    closeFile();
    void    fail(int err);
    void    pause(uint32_t now_ms);
    void    postState(int32_t detail);
    void    refreshFree();
    size_t  ringUsed() const;
    void    ringRead(uint32_t pos, uint8_t* dst, size_t n) const;
    const IClock& clock_; EventLog& events_; FILE* file_ = nullptr;
    uint8_t* ring_ = nullptr; std::atomic<uint32_t> ring_head_{0}, ring_tail_{0}; SemaphoreHandle_t ring_sem_ = nullptr;
    std::atomic<uint8_t> state_{static_cast<uint8_t>(SdState::NO_CARD)}; std::atomic<bool> allowed_{true}, stop_request_{false};
    std::atomic<bool> start_request_{false}; std::atomic<uint32_t> free_mb_{0};
    uint32_t boot_id_ = 0, file_bytes_ = 0, last_sync_ms_ = 0, pause_until_ms_ = 0; uint16_t width_ = 0, height_ = 0;
    uint8_t part_ = 0, pause_count_ = 0; uint16_t name_id_ = 0;
    uint8_t record_buf_[4096];   // tg_sd copy buffer from PSRAM to the card
};

}  // namespace tg
#endif
