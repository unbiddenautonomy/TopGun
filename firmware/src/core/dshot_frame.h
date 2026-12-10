#pragma once
#include <cstdint>

namespace tg {
namespace dshot_cmd {
constexpr uint16_t MOTOR_STOP = 0, SAVE_SETTINGS = 12, SPIN_DIRECTION_NORMAL = 20, SPIN_DIRECTION_REVERSED = 21;
}
constexpr uint16_t kDshotIdle = 158;                       // 5.5 %
uint16_t dshotFrame(uint16_t value, bool telemetry);       // vectors in 3.1.7
uint16_t throttleToDshot(float u);                         // 48 + round(u * 1999), u clamped to 0..1
}  // namespace tg
