#pragma once
#include "tg_build.h"
#if defined(TARGET_SINGLE_ESP32)
#include <cstdint>
#include "tg_types.h"

namespace tg {

struct ImuSample { Vec3 gyro_s_rad_s; Vec3 accel_s_g; float temp_c; int64_t t_us; };   // sensor axes, before alignment

class IImu {
public:
    virtual ~IImu() = default;
    virtual Status begin() = 0;                 // steps 1 to 10 of 4.2. ERR_NOT_FOUND: wrong WHO_AM_I. ERR_FORMAT: read-back mismatch. ERR_IO: bus error.
    virtual Status read(ImuSample& out) = 0;    // one 15-byte transfer. ERR_IO on a bus error.
};

}  // namespace tg
#endif
