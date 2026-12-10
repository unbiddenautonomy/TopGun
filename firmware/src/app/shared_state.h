#pragma once
// Inter-task primitives of 1.2.1, owned by Orchestrator (blueprint 5.8).
#include "tg_build.h"
#include <atomic>
#include <cstdint>
#include "event_ring.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "tg_config.h"
#include "tg_types.h"

namespace tg {

static_assert(sizeof(EventRecord) == 20, "EventRecord must stay 20 bytes");

class EventLog {                                   // event_log of 1.2.1
public:
    static constexpr size_t kCapacity = cfg::kEventRingBytes / sizeof(EventRecord);   // 204
    void     post(const EventRecord& e);           // any task. A critical section of a few microseconds. Overwrites the oldest record when full.
    bool     take(EventRecord& out);               // tg_telem only
    uint32_t dropped() const;
private:
    EventRing<EventRecord, kCapacity> ring_;
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
};
static_assert(EventLog::kCapacity == 204, "event_log holds 204 records");

class EventHistory {                               // 64 KB of PSRAM: the last 2730 records of 24 bytes, for the console
public:
    struct Entry { EventRecord event; uint32_t serial; };
    static constexpr uint32_t kCapacity = cfg::kLogRingBytes / sizeof(Entry);   // 2730
    Status begin();                                // heap_caps_malloc(cfg::kLogRingBytes, MALLOC_CAP_SPIRAM), creates the mutex
    void   append(const EventRecord& e);           // tg_telem only
    void   dump(void (*print)(const Entry&));      // tg_monitor only
private:
    Entry* ring_ = nullptr; uint32_t head_ = 0, count_ = 0, serial_ = 0; SemaphoreHandle_t mutex_ = nullptr;
};

enum class SaveState : uint8_t { IDLE = 0, REQUESTED = 1, DONE_OK = 2, DONE_FAILED = 3 };

struct SharedState {
    // Depths and element types are those of 1.2.1. out_mailbox is null on TARGET_SPLIT_FC.
    QueueHandle_t sp_mailbox = nullptr, hb_mailbox = nullptr, cmd_queue = nullptr, ack_queue = nullptr,
                  snapshot_mailbox = nullptr, session_mailbox = nullptr, stats_mailbox = nullptr,
                  out_mailbox = nullptr, feedback_mailbox = nullptr;
    SemaphoreHandle_t video_ctrl_mutex = nullptr; VideoControl video_control{};
    EventLog event_log; EventHistory event_history;

    std::atomic<bool>     estop_latch{false};        // set by tg_net_rx. Cleared by tg_state at T20.
    std::atomic<bool>     init_ok{false};            // Orchestrator::begin()
    std::atomic<bool>     init_failed{false};        // Orchestrator::begin()
    std::atomic<bool>     flash_busy{false};         // tg_monitor. True during a parameter save and for 100 ms after it.
    std::atomic<uint8_t>  flight_state{0};           // tg_state
    std::atomic<uint8_t>  degrade_level{0};          // tg_monitor
    std::atomic<uint8_t>  save_state{0};             // SaveState. REQUESTED and IDLE: tg_state. DONE_OK and DONE_FAILED: tg_monitor.
    std::atomic<uint16_t> system_fault_bits{0};      // begin(), then tg_monitor: fault bits 2 to 8 and 10
    std::atomic<uint32_t> capabilities{0};           // begin(), then fetch_or from tg_state for BARO and CURRENT_SENSOR
    std::atomic<uint32_t> ctrl_alive{0};             // tg_ctrl
};

}  // namespace tg
