#include "tg_build.h"
#include "clock_esp.h"
#include "esp_timer.h"

namespace tg {

uint32_t ClockEsp::nowMs() const { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }
uint64_t ClockEsp::nowUs() const { return static_cast<uint64_t>(esp_timer_get_time()); }

}  // namespace tg
