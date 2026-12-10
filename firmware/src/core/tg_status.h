#pragma once
#include <cstdint>

namespace tg {
enum class Status : uint8_t {
    OK = 0, ERR_ARG = 1, ERR_STATE = 2, ERR_TIMEOUT = 3, ERR_IO = 4, ERR_CRC = 5, ERR_NO_MEM = 6,
    ERR_UNSUPPORTED = 7, ERR_BUSY = 8, ERR_NOT_FOUND = 9, ERR_SHORT = 10, ERR_FORMAT = 11
};
inline bool ok(Status s) { return s == Status::OK; }
}  // namespace tg
