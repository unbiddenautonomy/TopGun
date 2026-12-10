#include "tg_testkit.h"

namespace tg::test {

void FakeParamBackend::preset(uint8_t id, int32_t value) {
    if (id == 0 || id > kParamCount) return;
    has_[id] = true;
    val_[id] = value;
}

bool FakeParamBackend::stored(uint8_t id, int32_t& value_out) const {
    if (id == 0 || id > kParamCount || !has_[id]) return false;
    value_out = val_[id];
    return true;
}

Status FakeParamBackend::open() { return fail_open ? Status::ERR_IO : Status::OK; }

Status FakeParamBackend::load(uint8_t id, int32_t& value_out) {
    if (id == 0 || id > kParamCount) return Status::ERR_ARG;
    if (id == corrupt_id) return Status::ERR_IO;
    if (!has_[id]) return Status::ERR_NOT_FOUND;
    value_out = val_[id];
    return Status::OK;
}

Status FakeParamBackend::store(uint8_t id, int32_t value) {
    if (fail_store) return Status::ERR_IO;
    if (id == 0 || id > kParamCount) return Status::ERR_ARG;
    pending_has_[id] = true;
    pending_[id] = value;
    return Status::OK;
}

Status FakeParamBackend::commit() {
    if (fail_commit) return Status::ERR_IO;
    for (uint8_t i = 1; i <= kParamCount; ++i) {
        if (pending_has_[i]) {
            has_[i] = true;
            val_[i] = pending_[i];
            pending_has_[i] = false;
        }
    }
    ++commits;
    return Status::OK;
}

Status FakeVehicle::begin() { return begin_status; }
void FakeVehicle::write(const OutputCommand& cmd) { last = cmd; ++writes; }
void FakeVehicle::forceStop() { ++force_stops; }
bool FakeVehicle::readFeedback(VehicleFeedback& out) { out = fb; return true; }
Status FakeVehicle::startCalibration(CalKind kind) {
    if (kind == CalKind::ACCEL_LEVEL && target_type == TargetType::SPLIT_FC) return Status::ERR_UNSUPPORTED;
    cal_started = kind;
    return Status::OK;
}
bool FakeVehicle::takeLevelTrim(int32_t& r, int32_t& p) {
    if (!has_trim) return false;
    has_trim = false;
    r = trim_roll;
    p = trim_pitch;
    return true;
}
TargetType FakeVehicle::target() const { return target_type; }

Status FakeController::begin() { return Status::OK; }
bool FakeController::read(ControllerSample& out) {
    out = sample;
    if (!has) out.present = false;
    return has;
}

VehicleFeedback healthyFeedback(TargetType t, uint32_t now_ms) {
    VehicleFeedback fb{};
    fb.t_ms = now_ms;
    fb.healthy = true;
    fb.attitude_valid = true;
    fb.attitude_sample_count = 1;
    fb.yaw_rate_valid = t == TargetType::SINGLE_ESP32;
    fb.inertial_valid = t == TargetType::SINGLE_ESP32;
    fb.accel_peak_g = 1.0f;
    fb.a_up_g = 1.0f;
    fb.vbat_valid = true;
    fb.vbat_mv = 8000;
    fb.vbat_fast_mv = 8000;
    fb.vbat_sample_count = 1;
    fb.u_mean = 0.0f;
    fb.fc_armed = false;
    fb.fc_mode_code = t == TargetType::SPLIT_FC ? 2 : 0;
    fb.cal_kind = CalKind::NONE;
    fb.cal_status = CalStatus::IDLE;
    return fb;
}

}  // namespace tg::test
