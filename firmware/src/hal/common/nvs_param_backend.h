#pragma once
#include "tg_build.h"
#include "nvs.h"
#include "param_store.h"

namespace tg {

class NvsParamBackend final : public IParamBackend {
public:
    Status open() override;      // nvs_flash_init(), erased and retried once when the partition is full or from another version. Namespace "tg". Key "ver" absent or 1.
    Status load(uint8_t id, int32_t& value_out) override;   // key "p<id>", type i32
    Status store(uint8_t id, int32_t value) override;
    Status commit() override;    // writes "ver" = 1, then nvs_commit()
private:
    nvs_handle_t handle_ = 0; bool open_ = false;
};

}  // namespace tg
