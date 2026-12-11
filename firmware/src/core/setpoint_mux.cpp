#include "setpoint_mux.h"

namespace tg {

Status NullControllerInput::begin() { return Status::OK; }

bool NullControllerInput::read(ControllerSample& out) {
    out = ControllerSample{};
    out.present = false;
    return false;
}

SetpointMux::SetpointMux(IControllerInput& phys) : phys_(phys), limits_{0.3491f, 2.618f} {}

void SetpointMux::setLimits(const MuxLimits& limits) { limits_ = limits; }

bool SetpointMux::select(const RxSetpoint& app_sp, uint32_t now_ms, RxSetpoint& out) {
    ControllerSample c{};
    const bool has = phys_.read(c);
    if (!has || !c.present || !c.override_active || (now_ms - c.rx_ms) > 100) {
        out = app_sp;
        return false;
    }
    out = RxSetpoint{};
    out.valid = true;
    out.roll_rad = c.roll * limits_.tilt_max_rad;
    out.pitch_rad = c.pitch * limits_.tilt_max_rad;
    out.yaw_rate_rad_s = c.yaw * limits_.yaw_rate_max_rad_s;
    out.throttle = c.throttle;
    out.source = SetpointSource::PHYS_RECEIVER;
    out.flags = static_cast<uint8_t>(sp_flag::PILOT_PRESENT | (c.estop ? sp_flag::ESTOP : 0));
    out.track_age_ms = 0xFFFF;
    out.track_quality = 0;
    out.assist_submode = 0;
    out.seq = app_sp.seq;
    out.rx_ms = c.rx_ms;
    out.loss_permille = 0;
    out.fresh_pilot_200ms = c.frames_200ms;
    return true;
}

}  // namespace tg
