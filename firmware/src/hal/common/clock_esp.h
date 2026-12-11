#pragma once
#include "tg_build.h"
#include "tg_types.h"

namespace tg {

class ClockEsp final : public IClock {
public:
    uint32_t nowMs() const override;      // esp_timer_get_time() / 1000, truncated to 32 bits
    uint64_t nowUs() const override;      // esp_timer_get_time()
};

}  // namespace tg
