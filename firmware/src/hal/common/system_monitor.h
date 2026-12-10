#pragma once
#include "tg_build.h"
#include <cstdint>
#include "driver/temperature_sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "telemetry_builder.h"

namespace tg {

class SystemMonitor {
public:
    static void     captureHeapAtEntry();             // first statement of app_main()
    static uint32_t heapAtEntryKb();
    Status   begin();                                 // temperature sensor, run-time statistics baseline, reset reason
    void     registerTask(TaskHandle_t task);         // at most 12 tasks, for stack watermarks
    void     sample(SystemStats& stats_io);           // tg_monitor, every 200 ms. Fills uptime, heap, PSRAM, CPU, temperature, reset reason.
    uint16_t faultBits() const;                       // STACK_LOW, HEAP_LOW, WDT_RESET_LAST_BOOT, BROWNOUT_LAST_BOOT, PANIC_RESET_LAST_BOOT
    uint32_t heapFreeBytes() const;
    uint32_t heapLargestBlockBytes() const;
    int8_t   tempC() const;
    static uint16_t resetFaultBits();                 // fault bits implied by esp_reset_reason(), for Orchestrator::begin() step 1
private:
    void readRuntime(uint32_t idle_out[2], uint32_t& total_out);
    TaskHandle_t tasks_[12] = {}; uint8_t task_count_ = 0; uint32_t idle_runtime_[2] = {0, 0}, total_runtime_ = 0;
    uint16_t fault_bits_ = 0;
    temperature_sensor_handle_t temp_ = nullptr; uint32_t heap_free_ = 0, heap_largest_ = 0; int8_t temp_c_ = 0;
    uint8_t reset_reason_ = 0; uint8_t cpu_pct_[2] = {0, 0};
};

}  // namespace tg
