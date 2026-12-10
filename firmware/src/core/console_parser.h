#pragma once
// Line parser of the USB console commands of 5.7. UsbConsole applies the state rules through its hooks.
#include <cstdint>

namespace tg {

enum class ConsoleCmd : uint8_t {
    EMPTY = 0, STATS, STATS_ON, STATS_OFF, PARAM_GET, PARAM_SET, PARAM_SAVE, MOTOR_TEST, MOTOR_DIR, EVENTS, REBOOT,
    UNKNOWN, BAD_ARGS
};

struct ConsoleLine {
    ConsoleCmd cmd;
    int32_t    a0;          // parameter id, or motor 1..4
    int32_t    a1;          // parameter value
    bool       reversed;    // motor_dir
};

// Splits on spaces and tabs. Numbers are decimal, with an optional sign. Trailing words are an error.
ConsoleLine parseConsoleLine(const char* line);

}  // namespace tg
