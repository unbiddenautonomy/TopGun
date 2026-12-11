#pragma once
// Conversions from ParamStore values (wire units of 3.1.5) to the SI configs of the core modules.
// tg_state rebuilds these on every ParamStore generation change (5.8, tg_state step 4). Pure functions, host-tested.
#include "battery_monitor.h"
#include "command_shaper.h"
#include "control_law.h"
#include "flight_state_machine.h"
#include "param_store.h"
#include "session_manager.h"
#include "setpoint_mux.h"

namespace tg {

constexpr float kCdegToRad = 3.14159265358979323846f / 18000.0f;   // 0.01 deg to rad
constexpr float kDdpsToRadS = 3.14159265358979323846f / 1800.0f;   // 0.1 deg/s to rad/s

ShaperLimits     shaperLimitsFrom(const ParamStore& p);
MuxLimits        muxLimitsFrom(const ParamStore& p);
BatteryConfig    batteryConfigFrom(const ParamStore& p);
FsmConfig        fsmConfigFrom(const ParamStore& p);
float            hoverDefaultFrom(const ParamStore& p);              // HOVER_THR_DEFAULT / 10000
HelloAckLimits   helloAckLimitsFrom(const ParamStore& p, uint8_t active_profile, uint32_t capabilities);
ControlLawConfig controlLawConfigFrom(const ParamStore& p);          // parameters 5 and 23 to 34

}  // namespace tg
