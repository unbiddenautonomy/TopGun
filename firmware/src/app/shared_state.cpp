#include "tg_build.h"
#include "shared_state.h"
#include "esp_heap_caps.h"

namespace tg {

void EventLog::post(const EventRecord& e) {
    portENTER_CRITICAL_SAFE(&lock_);
    ring_.push(e);
    portEXIT_CRITICAL_SAFE(&lock_);
}

bool EventLog::take(EventRecord& out) {
    portENTER_CRITICAL_SAFE(&lock_);
    const bool got = ring_.pop(out);
    portEXIT_CRITICAL_SAFE(&lock_);
    return got;
}

uint32_t EventLog::dropped() const {
    portENTER_CRITICAL_SAFE(&lock_);
    const uint32_t d = ring_.dropped();
    portEXIT_CRITICAL_SAFE(&lock_);
    return d;
}

Status EventHistory::begin() {
    ring_ = static_cast<Entry*>(heap_caps_malloc(cfg::kLogRingBytes, MALLOC_CAP_SPIRAM));
    mutex_ = xSemaphoreCreateMutex();
    return (ring_ != nullptr && mutex_ != nullptr) ? Status::OK : Status::ERR_NO_MEM;
}

void EventHistory::append(const EventRecord& e) {
    if (ring_ == nullptr) return;
    if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(5)) != pdTRUE) return;
    ring_[(head_ + count_) % kCapacity] = Entry{e, serial_++};
    if (count_ < kCapacity) ++count_;
    else head_ = (head_ + 1) % kCapacity;
    xSemaphoreGive(mutex_);
}

void EventHistory::dump(void (*print)(const Entry&)) {
    if (ring_ == nullptr || print == nullptr) return;
    if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) != pdTRUE) return;
    for (uint32_t i = 0; i < count_; ++i) print(ring_[(head_ + i) % kCapacity]);
    xSemaphoreGive(mutex_);
}

}  // namespace tg
