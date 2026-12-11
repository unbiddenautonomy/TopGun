#include "tg_build.h"
#include "nvs_param_backend.h"
#include <cstdio>
#include "nvs_flash.h"

namespace tg {

namespace {
constexpr const char* kNamespace = "tg";
constexpr const char* kVerKey = "ver";
constexpr uint16_t kSchemaVersion = 1;

void keyFor(uint8_t id, char out[8]) { std::snprintf(out, 8, "p%u", static_cast<unsigned>(id)); }
}  // namespace

Status NvsParamBackend::open() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        if (nvs_flash_erase() != ESP_OK) return Status::ERR_IO;
        err = nvs_flash_init();
    }
    if (err != ESP_OK) return Status::ERR_IO;
    if (nvs_open(kNamespace, NVS_READWRITE, &handle_) != ESP_OK) return Status::ERR_IO;
    open_ = true;
    uint16_t ver = 0;
    err = nvs_get_u16(handle_, kVerKey, &ver);
    if (err == ESP_OK && ver != kSchemaVersion) {
        // Written by another schema version: start from the defaults.
        if (nvs_erase_all(handle_) != ESP_OK || nvs_commit(handle_) != ESP_OK) return Status::ERR_IO;
    } else if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        return Status::ERR_IO;
    }
    return Status::OK;
}

Status NvsParamBackend::load(uint8_t id, int32_t& value_out) {
    if (!open_) return Status::ERR_IO;
    char key[8];
    keyFor(id, key);
    const esp_err_t err = nvs_get_i32(handle_, key, &value_out);
    if (err == ESP_ERR_NVS_NOT_FOUND) return Status::ERR_NOT_FOUND;
    return err == ESP_OK ? Status::OK : Status::ERR_IO;
}

Status NvsParamBackend::store(uint8_t id, int32_t value) {
    if (!open_) return Status::ERR_IO;
    char key[8];
    keyFor(id, key);
    return nvs_set_i32(handle_, key, value) == ESP_OK ? Status::OK : Status::ERR_IO;
}

Status NvsParamBackend::commit() {
    if (!open_) return Status::ERR_IO;
    if (nvs_set_u16(handle_, kVerKey, kSchemaVersion) != ESP_OK) return Status::ERR_IO;
    return nvs_commit(handle_) == ESP_OK ? Status::OK : Status::ERR_IO;
}

}  // namespace tg
