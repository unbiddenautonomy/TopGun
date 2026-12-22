#pragma once
#include <cstddef>
#include <cstdint>
#include "tg_status.h"

namespace tg {

enum class TargetType : uint8_t { SPLIT_FC = 1, SINGLE_ESP32 = 2 };

enum class FlightState : uint8_t {
    BOOT = 0, CALIBRATING = 1, DISARMED_SAFE = 2, ARMED_IDLE = 3, MANUAL_FLIGHT = 4,
    ASSISTED_TRACKING = 5, FAILSAFE_HOLD_OR_DESCEND = 6, EMERGENCY_DISARMED = 7
};

enum class Reason : uint8_t {
    NONE = 0, BOOT_OK = 1, CAL_DONE = 2, CMD_CALIBRATE = 3, CMD_ARM = 4, CMD_DISARM = 5, IDLE_TIMEOUT = 6,
    TAKEOFF_THROTTLE = 7, LANDED_STICK = 8, CMD_MODE_ASSIST = 9, CMD_MODE_MANUAL = 10, TRACK_LOST = 11,
    PILOT_OVERRIDE = 12, LINK_DEGRADED = 13, LINK_LOSS = 14, LINK_RECOVERED = 15, LOW_BATT_LAND = 16,
    CMD_LAND = 17, CMD_RESUME = 18, DESCEND_COMPLETE = 19, TOUCHDOWN = 20, RESOURCE_CRITICAL = 21,
    CMD_ESTOP = 22, VBAT_CRITICAL = 23, IMU_FAULT = 24, FC_LINK_FAULT = 25, TILT_LIMIT = 26, CTRL_WDT = 27,
    INIT_FAULT = 28, FC_ARM_REFUSED = 29, CMD_CLEAR_EMERGENCY = 30, CMD_REBOOT = 31, MOTOR_OUT_FAULT = 32,
    CAL_TIMEOUT = 33
};

enum class FsPhase   : uint8_t { NONE = 0, HOLD = 1, DESCEND = 2 };
enum class MotorGate : uint8_t { STOP = 0, IDLE = 1, RUN = 2 };
enum class CalKind   : uint8_t { BOOT = 0, GYRO = 1, ACCEL_LEVEL = 2, NONE = 0xFF };
enum class CalStatus : uint8_t { IDLE = 0, RUNNING = 1, PASS = 2, FAIL = 3 };
enum class SdState   : uint8_t { NO_SLOT = 0, NO_CARD = 1, IDLE = 2, RECORDING = 3, PAUSED_OVERLOAD = 4, ERROR = 5 };

enum class MsgType : uint8_t {
    HELLO = 0x01, HEARTBEAT = 0x02, SETPOINT = 0x03, COMMAND = 0x04,
    HELLO_ACK = 0x81, TELEMETRY = 0x82, STATUS = 0x83, COMMAND_ACK = 0x84, EVENT = 0x85, VIDEO_CHUNK = 0xA0
};

enum class SetpointSource : uint8_t {
    NONE = 0, TOUCH = 1, GESTURE = 2, ASSIST_PLANNER = 3, GAMEPAD = 4, SCRIPT_TEST = 5,
    PHYS_RECEIVER = 6    // internal only, never sent by the app
};

enum class CommandId : uint8_t {
    ARM = 0x01, DISARM = 0x02, ESTOP = 0x03, SET_MODE = 0x04, LAND = 0x05, RESUME = 0x06, CALIBRATE = 0x07,
    SET_VIDEO_PROFILE = 0x08, SD_RECORD = 0x09, SET_PARAM = 0x0A, GET_PARAM = 0x0B, SAVE_PARAMS = 0x0C,
    CLEAR_EMERGENCY = 0x0D, REBOOT = 0x0E
};

enum class CommandResult : uint8_t {
    OK = 0, ERR_STATE = 1, ERR_ARG = 2, ERR_UNSUPPORTED = 3, ERR_PREARM = 4, ERR_BUSY = 5, ERR_TOKEN = 6, ERR_STORAGE = 7
};

namespace status_flag {
constexpr uint16_t LINK_OK = 1u << 0, VEHICLE_HEALTHY = 1u << 1, CALIBRATED = 1u << 2, MOTORS_LIVE = 1u << 3,
    AIRBORNE = 1u << 4, HOVER_VALID = 1u << 5, BATT_WARN = 1u << 6, BATT_LAND = 1u << 7, FS_PHASE_HOLD = 1u << 8,
    FS_PHASE_DESCEND = 1u << 9, THR_CEILING_ACTIVE = 1u << 10, ASSIST_LIMITS_ACTIVE = 1u << 11,
    SETPOINT_STALE = 1u << 12, PHYS_CTRL_ACTIVE = 1u << 13, FAULT_LATCHED = 1u << 14, BENCH_MODE = 1u << 15;
}
namespace prearm {
constexpr uint16_t LINK_NOT_FRESH = 1u << 0, THROTTLE_NOT_LOW = 1u << 1, NOT_CALIBRATED = 1u << 2, TILT_TOO_HIGH = 1u << 3,
    VBAT_TOO_LOW = 1u << 4, FAULT_ACTIVE = 1u << 5, BENCH_MODE = 1u << 6, FC_NOT_READY = 1u << 7, GYRO_MOVING = 1u << 8,
    APP_NOT_FOREGROUND = 1u << 9, DEGRADED = 1u << 10, EMERGENCY_LATCHED = 1u << 11, FLASH_BUSY = 1u << 12;
}
namespace fault {
constexpr uint16_t IMU_FAULT = 1u << 0, FC_LINK_FAULT = 1u << 1, CAM_FAULT = 1u << 2, SD_FAULT = 1u << 3, NVS_FAULT = 1u << 4,
    WDT_RESET_LAST_BOOT = 1u << 5, BROWNOUT_LAST_BOOT = 1u << 6, STACK_LOW = 1u << 7, HEAP_LOW = 1u << 8,
    MOTOR_OUT_FAULT = 1u << 9, PANIC_RESET_LAST_BOOT = 1u << 10;
constexpr uint16_t HARD_MASK = IMU_FAULT | MOTOR_OUT_FAULT;
constexpr uint16_t PREARM_MASK = IMU_FAULT | FC_LINK_FAULT | MOTOR_OUT_FAULT;
}
namespace sp_flag {
constexpr uint8_t THR_RELATIVE = 1u << 0, TRACK_VALID = 1u << 1, PILOT_PRESENT = 1u << 2, HOLD_REQUEST = 1u << 3, ESTOP = 1u << 7;
constexpr uint8_t RESERVED_MASK = 0x70;
}
namespace app_flag {
constexpr uint16_t APP_FOREGROUND = 1u << 0, RECORDING_LOCAL = 1u << 1, TRACKER_LOCKED = 1u << 2, GESTURES_ENABLED = 1u << 3,
    THERMAL_SERIOUS = 1u << 4, THERMAL_CRITICAL = 1u << 5, LOW_PHONE_BATTERY = 1u << 6, PILOT_TOUCH_PRESENT = 1u << 7;
constexpr uint16_t RESERVED_MASK = 0xFF00;
}
namespace capability {
constexpr uint32_t CAMERA = 1u << 0, SD_SLOT = 1u << 1, SD_CARD_MOUNTED = 1u << 2, BARO = 1u << 3, TOF_FORWARD = 1u << 4,
    OPTICAL_FLOW = 1u << 5, CURRENT_SENSOR = 1u << 6, PHYS_CONTROLLER_PORT = 1u << 7, ATTITUDE_25HZ = 1u << 8;
}
namespace event_code {
constexpr uint16_t STATE_CHANGE = 0x0001, DEGRADE_CHANGE = 0x0002, FAULT_RAISED = 0x0003, FAULT_CLEARED = 0x0004,
    SD_STATE = 0x0005, VIDEO_PROFILE = 0x0006, SESSION = 0x0007, PREARM_FAIL = 0x0008, FC_ARM_REFUSED = 0x0009,
    CAL_RESULT = 0x000A, PARAM_CHANGED = 0x000B, BATTERY = 0x000C, BOOT_INFO = 0x000D, CTRL_OVERRUN = 0x000E,
    THR_CEILING = 0x000F,
    // I-25: arg0 zoom in effect (1 or 2), arg1 capture_ts_ms of the first frame at that zoom, arg2 a CamZoomResult.
    // Sent when the zoom changes or a request fails, then every 2000 ms for 10 s. Sent for every new session, then
    // every 2000 ms for 4 s.
    CAM_ZOOM = 0x0010,
    // I-9, split with TG_FEATURE_TOF: arg0 the StandoffLevel of forward_standoff.h (0 clear, 1 no forward pitch,
    // 2 backing off, 3 sensor fault), arg1 the forward range in mm (-1 without one). Sent on every change of level
    // and once for every new session. With param 43 TOF_STANDOFF at 0 the level is always 0.
    STANDOFF = 0x0011;
}

constexpr uint32_t kArmToken    = 0x41524D21u;
constexpr uint32_t kRebootToken = 0x52424F54u;

// Timer constants of 3.2, in ms.
constexpr uint32_t T_SETPOINT_PERIOD_MS = 20, T_HEARTBEAT_PERIOD_MS = 100, T_TELEMETRY_PERIOD_MS = 40, T_STATUS_PERIOD_MS = 500,
    T_HELLO_RETRY_MS = 200, T_CMD_RETRY_MS = 50, T_SP_DELAY_MAX_MS = 150, T_CMD_DELAY_MAX_MS = 300, T_SP_HOLD_MS = 150,
    T_HB_FRESH_MS = 300, T_LINK_OK_MS = 500, T_LINK_LOSS_MS = 500, T_SESSION_IDLE_MS = 2000, T_BOOT_MAX_MS = 5000,
    T_CAL_WINDOW_MS = 2000, T_CAL_CMD_TIMEOUT_MS = 10000, T_ARMED_IDLE_TIMEOUT_MS = 5000, T_FC_ARM_CONFIRM_MS = 1500,
    T_TAKEOFF_GATE_MS = 200, T_LANDED_STICK_MS = 2000, T_ASSIST_MIN_AIRBORNE_MS = 3000, T_TRACK_AGE_MAX_MS = 250,
    T_TRACK_STALE_MS = 400, T_FS_HOLD_MS = 1000, T_FS_RAMP_IN_MS = 1000, T_FS_RAMP_OUT_MS = 4000,
    T_TOUCHDOWN_QUIET_MS = 300, T_TILT_LIMIT_MS = 150, T_FC_TELEM_STALE_MS = 300, T_FC_LINK_LOSS_MS = 1000,
    T_CTRL_WDT_MS = 25, T_EMERGENCY_MIN_MS = 2000, T_BOOT_QUARANTINE_MS = 5500, T_ESTOP_HOLD_MS = 250;

inline bool seqNewer(uint16_t seq, uint16_t last) {
    return static_cast<int16_t>(static_cast<uint16_t>(seq - last)) > 0;
}

struct Vec3 { float x, y, z; };
struct Quat { float w, x, y, z; };
struct PeerAddr { uint32_t ipv4_be; uint16_t port; };   // address in network byte order, port in host order

class IClock {
public:
    virtual ~IClock() = default;
    virtual uint32_t nowMs() const = 0;    // monotonic, wraps at 2^32
    virtual uint64_t nowUs() const = 0;    // monotonic
};

struct RxSetpoint {
    bool     valid;               // false until the first fresh setpoint after a bind
    float    roll_rad;            // clamped to +-0.6109 rad (35 deg), + right side down
    float    pitch_rad;           // clamped to +-0.6109 rad, + nose up
    float    yaw_rate_rad_s;      // clamped to +-3.4907 rad/s (200 deg/s), + clockwise from above
    float    throttle;            // THR_RELATIVE set: -1..+1.  Clear: 0..1
    SetpointSource source;
    uint8_t  flags;               // sp_flag bits
    uint16_t track_age_ms;        // 0xFFFF: not applicable
    uint8_t  track_quality;       // 0..255
    uint8_t  assist_submode;      // 0..4
    uint16_t seq;
    uint32_t rx_ms;               // drone clock at reception
    uint16_t loss_permille;       // setpoint loss over the last 1000 ms
    uint8_t  fresh_pilot_200ms;   // fresh pilot-source setpoints in the last 200 ms, saturates at 255
};

struct RxHeartbeat {
    bool valid; uint16_t rtt_ms; uint16_t telem_loss_permille; uint16_t video_fps_x10; uint16_t video_drop_permille;
    uint16_t app_flags; uint8_t phone_batt_pct; uint16_t seq; uint32_t rx_ms;
};

struct RxCommand  { CommandId id; uint16_t cmd_seq; int32_t arg0; int32_t arg1; uint16_t delay_est_ms; uint32_t rx_ms; };
struct CommandAck { CommandId id; CommandResult result; uint16_t cmd_seq; int32_t value; FlightState state_after; uint16_t prearm_fail_mask; };
struct EventRecord { uint16_t code; uint8_t severity; uint8_t arg_count; int32_t arg[3]; uint32_t t_ms; };

struct TxItem {                   // element of ack_queue. Only the member named by kind is meaningful.
    enum class Kind : uint8_t { ACK = 0, EVENT = 1 };
    Kind kind; CommandAck ack; EventRecord event;
};

struct AttitudeSetpoint { float roll_rad; float pitch_rad; float yaw_rate_rad_s; float thr; };   // thr 0..1, after tilt compensation
struct OutputCommand    { MotorGate gate; AttitudeSetpoint sp; uint32_t t_ms; };

struct VehicleFeedback {
    uint32_t t_ms;                    // drone clock of this snapshot
    bool     healthy;                 // single: IMU and control loop good.  Split: telemetry 300 ms old or less
    bool     attitude_valid;
    float    roll_rad, pitch_rad, yaw_rad;     // yaw relative to the heading at calibration
    uint32_t attitude_sample_count;   // +1 per attitude update
    bool     yaw_rate_valid;          // false on split
    float    yaw_rate_rad_s;
    bool     inertial_valid;          // false on split
    float    accel_peak_g;            // largest accelerometer norm since the previous feedback
    float    gyro_peak_rad_s;         // largest gyro norm since the previous feedback
    float    a_up_g;                  // vertical specific force, low-passed at 2 Hz
    bool     vbat_valid;
    uint16_t vbat_mv;                 // V_meas of 3.3.6
    uint16_t vbat_fast_mv;            // V_fast of 3.3.6
    uint32_t vbat_sample_count;       // +1 per new V_meas
    bool     current_valid;           // split with a current sensor
    uint16_t current_ca;              // 0.01 A
    uint16_t mah_used;
    bool     alt_valid;               // split with baro frames
    int16_t  alt_cm;
    uint32_t alt_sample_count;
    float    u_mean;                  // single: mean motor command over 100 ms.  Split: 0.055 + 0.945 * last thr
    bool     fc_armed;                // split: armed report.  Single: gate is not STOP
    uint8_t  fc_mode_code;            // 0 on single
    uint32_t fc_arming_flags;         // split, I-22: Betaflight's arming-disable flags from MSP_STATUS_EX
    uint8_t  fc_arming_flag_count;    // their count, which names the Betaflight version. 0: no reply in the last 2000 ms
    uint16_t fault_bits;              // fault:: bits owned by the vehicle layer: IMU_FAULT, FC_LINK_FAULT, MOTOR_OUT_FAULT
    bool     ctrl_wdt_tripped;        // single only, stays true until reboot
    uint16_t loop_max_us;             // single: longest tg_ctrl iteration in the last 1 s.  Split: largest CRSF frame lateness
    uint16_t loop_overruns_1s;        // single: iterations over 800 us.  Split: frames more than 5 ms late
    uint16_t loop_max_gap_us;         // single only
    CalKind  cal_kind;
    CalStatus cal_status;
    uint8_t  cal_fail_detail;         // values of EVENT CAL_RESULT arg2
};

struct StateSnapshot {                // element of snapshot_mailbox
    uint32_t t_ms;
    FlightState state; Reason last_reason; FsPhase fs_phase;
    uint16_t status_flags; uint16_t prearm_fail_mask; uint16_t fault_flags;
    VehicleFeedback fb;
    uint16_t vbat_comp_mv;
    float    thr_out; float hover_est; float thr_ceiling;
    uint16_t last_sp_seq; uint16_t sp_age_ms; uint16_t sp_loss_permille;
    bool     echo_hb_valid; uint16_t echo_hb_seq; uint32_t echo_hb_rx_ms;
    uint8_t  degrade_level;
};

struct VideoControl {                 // guarded by video_ctrl_mutex
    uint8_t requested_profile;        // 0..2
    uint8_t requested_fps_cap;        // 0: profile default
    uint8_t forced_profile;           // 0xFF: no override
    uint8_t forced_fps_cap;           // 0: no override
    uint8_t quality_offset;           // added to the JPEG quality number
    bool    enabled;
    uint32_t generation;              // +1 per change
    uint8_t zoom;                     // CAM_ZOOM, 1 or 2 (I-25). 0 reads as 1.
};

// arg2 of EVENT CAM_ZOOM.
enum class CamZoomResult : uint8_t { OK = 0, UNSUPPORTED = 1, SENSOR_ERROR = 2 };

struct SessionInfo { bool bound; uint16_t session_id; PeerAddr control_peer; uint16_t video_port; uint32_t generation; };

}  // namespace tg
