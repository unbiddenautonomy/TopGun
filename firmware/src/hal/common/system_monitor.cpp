#include "tg_build.h"
#include "system_monitor.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_timer.h"

namespace tg {

namespace {
uint32_t g_heap_at_entry_kb = 0;
constexpr uint32_t kStackLowBytes = 512;            // fault bit 7: less than 512 bytes of stack headroom
constexpr uint32_t kHeapLowBytes = 40u * 1024u;     // fault bit 8: free internal heap below 40 KB since boot
constexpr UBaseType_t kMaxTasks = 40;
TaskStatus_t g_task_status[kMaxTasks];              // tg_monitor only

uint16_t kb(uint32_t bytes) { return static_cast<uint16_t>(bytes / 1024u > 65535u ? 65535u : bytes / 1024u); }
}  // namespace

void SystemMonitor::captureHeapAtEntry() { g_heap_at_entry_kb = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024u; }
uint32_t SystemMonitor::heapAtEntryKb() { return g_heap_at_entry_kb; }

uint16_t SystemMonitor::resetFaultBits() {
    switch (esp_reset_reason()) {
        case ESP_RST_TASK_WDT:
        case ESP_RST_INT_WDT:
        case ESP_RST_WDT:      return fault::WDT_RESET_LAST_BOOT;
        case ESP_RST_BROWNOUT: return fault::BROWNOUT_LAST_BOOT;
        case ESP_RST_PANIC:    return fault::PANIC_RESET_LAST_BOOT;
        default:               return 0;
    }
}

Status SystemMonitor::begin() {
    reset_reason_ = static_cast<uint8_t>(esp_reset_reason());
    fault_bits_ = resetFaultBits();
    // Range 20 to 100 C covers the 85 C and 95 C degrade thresholds of 1.3.1.
    temperature_sensor_config_t tc = TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100);
    if (temperature_sensor_install(&tc, &temp_) != ESP_OK || temperature_sensor_enable(temp_) != ESP_OK) temp_ = nullptr;
    readRuntime(idle_runtime_, total_runtime_);
    return Status::OK;
}

void SystemMonitor::registerTask(TaskHandle_t task) {
    if (task != nullptr && task_count_ < 12) tasks_[task_count_++] = task;
}

void SystemMonitor::readRuntime(uint32_t idle_out[2], uint32_t& total_out) {
    const UBaseType_t n = uxTaskGetSystemState(g_task_status, kMaxTasks, &total_out);
    idle_out[0] = idle_out[1] = 0;
    const TaskHandle_t idle0 = xTaskGetIdleTaskHandleForCore(0);
    const TaskHandle_t idle1 = xTaskGetIdleTaskHandleForCore(1);
    for (UBaseType_t i = 0; i < n; ++i) {
        if (g_task_status[i].xHandle == idle0) idle_out[0] = g_task_status[i].ulRunTimeCounter;
        else if (g_task_status[i].xHandle == idle1) idle_out[1] = g_task_status[i].ulRunTimeCounter;
    }
}

void SystemMonitor::sample(SystemStats& s) {
    s.uptime_s = static_cast<uint32_t>(esp_timer_get_time() / 1000000);
    heap_free_ = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    heap_largest_ = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    const uint32_t heap_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    s.heap_free_kb = kb(heap_free_);
    s.heap_min_kb = kb(heap_min);
    s.heap_largest_kb = kb(heap_largest_);
    s.psram_free_kb = kb(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    // CPU load per core: 100 minus the idle share of the run-time counter since the previous sample.
    uint32_t idle[2] = {0, 0}, total = 0;
    readRuntime(idle, total);
    const uint32_t dt = total - total_runtime_;
    if (dt > 0) {
        for (int c = 0; c < 2; ++c) {
            const uint32_t di = idle[c] - idle_runtime_[c];
            const uint32_t idle_pct = static_cast<uint32_t>((static_cast<uint64_t>(di) * 100u) / dt);
            cpu_pct_[c] = static_cast<uint8_t>(idle_pct >= 100u ? 0u : 100u - idle_pct);
        }
    }
    idle_runtime_[0] = idle[0];
    idle_runtime_[1] = idle[1];
    total_runtime_ = total;
    s.cpu0_pct = cpu_pct_[0];
    s.cpu1_pct = cpu_pct_[1];

    if (temp_ != nullptr) {
        float c = 0.0f;
        if (temperature_sensor_get_celsius(temp_, &c) == ESP_OK)
            temp_c_ = static_cast<int8_t>(c < -128.0f ? -128 : (c > 127.0f ? 127 : static_cast<int>(c)));
    }
    s.temp_c = temp_c_;
    s.reset_reason = reset_reason_;

    uint16_t bits = resetFaultBits();
    for (uint8_t i = 0; i < task_count_; ++i) {
        if (uxTaskGetStackHighWaterMark(tasks_[i]) < kStackLowBytes) bits |= fault::STACK_LOW;   // bytes on ESP-IDF
    }
    if (heap_min < kHeapLowBytes) bits |= fault::HEAP_LOW;
    fault_bits_ = bits;
}

uint16_t SystemMonitor::faultBits() const { return fault_bits_; }
uint32_t SystemMonitor::heapFreeBytes() const { return heap_free_; }
uint32_t SystemMonitor::heapLargestBlockBytes() const { return heap_largest_; }
int8_t SystemMonitor::tempC() const { return temp_c_; }

}  // namespace tg
