import Foundation

/// One of Betaflight's arming-disable flags (armingDisableFlags_e of src/main/fc/runtime_config.h). Option I-22: the
/// split drone reads them over MSP_STATUS_EX and sends them in EVENT FC_ARM_REFUSED (arg1 the flags, arg2 their
/// count), so the HUD can say why the flight controller refused to arm.
public enum FcArmingFlag: String, Sendable, CaseIterable {
    case noGyro, failsafe, rxFailsafe, notDisarmed, boxFailsafe, runawayTakeoff, crashDetected, throttle, angle,
         bootGraceTime, noPrearm, load, calibrating, cli, cmsMenu, bst, msp, paralyze, gps, resc, dshotTelem,
         rebootRequired, dshotBitbang, accCalibration, motorProtocol, crashflip, althold, poshold, autopilot,
         armSwitch

    /// What the pilot reads after "Flight controller refused to arm:".
    public var text: String {
        switch self {
        case .noGyro: return "no gyro found"
        case .failsafe: return "failsafe is active"
        case .rxFailsafe: return "no RC frames from the drone's computer"
        case .notDisarmed: return "it was not disarmed first"
        case .boxFailsafe: return "the failsafe switch is on"
        case .runawayTakeoff: return "runaway takeoff was detected"
        case .crashDetected: return "a crash was detected"
        case .throttle: return "throttle is not at the bottom"
        case .angle: return "the drone is not level"
        case .bootGraceTime: return "it has only just started"
        case .noPrearm: return "the prearm switch is off"
        case .load: return "its processor is overloaded"
        case .calibrating: return "it is still calibrating"
        case .cli: return "the CLI is open"
        case .cmsMenu: return "the OSD menu is open"
        case .bst: return "a BST device blocks it"
        case .msp: return "the Configurator blocks arming"
        case .paralyze: return "paralyze mode is on, restart the drone"
        case .gps: return "GPS rescue has no fix"
        case .resc: return "the GPS rescue switch is on"
        case .dshotTelem: return "DShot telemetry is missing"
        case .rebootRequired: return "it needs a restart after a settings change"
        case .dshotBitbang: return "DShot bitbang is not ready"
        case .accCalibration: return "the accelerometer is not calibrated"
        case .motorProtocol: return "no motor protocol is set"
        case .crashflip: return "crash flip mode is on"
        case .althold: return "altitude hold is on"
        case .poshold: return "position hold is on"
        case .autopilot: return "an autopilot mode is on"
        case .armSwitch: return "the arm switch was already on"
        }
    }
}

public enum FcArmingFlags {
    /// Bits 0 to 24 are the same in every Betaflight version; the flag count tells which later bits apply.
    private static let common: [FcArmingFlag] = [.noGyro, .failsafe, .rxFailsafe, .notDisarmed, .boxFailsafe, .runawayTakeoff, .crashDetected, .throttle, .angle, .bootGraceTime, .noPrearm, .load, .calibrating, .cli, .cmsMenu, .bst, .msp, .paralyze, .gps, .resc, .dshotTelem, .rebootRequired, .dshotBitbang, .accCalibration, .motorProtocol]

    /// The bit table for a flag count, or nil for a count no supported Betaflight sends.
    public static func table(flagCount: Int) -> [FcArmingFlag]? {
        switch flagCount {
        case 26: return common + [.armSwitch]                                                 // 4.5 (MSP API 1.46)
        case 29: return common + [.crashflip, .althold, .poshold, .armSwitch]                 // 2025.12 (1.47)
        case 30: return common + [.crashflip, .althold, .poshold, .autopilot, .armSwitch]     // 2026.6 (1.48)
        default: return nil
        }
    }

    /// The flags set in `bits`, in bit order. Bits beyond the table are left out.
    public static func decode(_ bits: UInt32, flagCount: Int) -> [FcArmingFlag] {
        guard let t = table(flagCount: flagCount) else { return [] }
        return t.indices.filter { bits >> UInt32($0) & 1 == 1 }.map { t[$0] }
    }

    /// Betaflight sets ARM_SWITCH whenever the arm switch is on while anything else blocks arming, so it is
    /// shown only when it is the only reason.
    public static func reasons(_ bits: UInt32, flagCount: Int) -> [FcArmingFlag] {
        let all = decode(bits, flagCount: flagCount)
        let others = all.filter { $0 != .armSwitch }
        return others.isEmpty ? all : others
    }
}

/// The sentences of 6.9 for drone events that need more than the event name.
public enum DroneEventText {
    /// EVENT FC_ARM_REFUSED: arg0 fc_mode_code, arg1 the arming-disable flags, arg2 their count (0 without MSP).
    public static func armRefused(_ e: EventMessage) -> String {
        let base = "Flight controller refused to arm"
        let reasons = e.argCount >= 3 ? FcArmingFlags.reasons(UInt32(bitPattern: e.arg1), flagCount: Int(e.arg2)) : []
        if reasons.isEmpty { return "\(base) (mode code \(e.arg0))" }
        return "\(base): " + reasons.map(\.text).joined(separator: ", ")
    }

    /// EVENT CAL_RESULT with arg0 0 (fail): arg1 the kind, arg2 the fail detail. nil for a pass.
    public static func calibrationFailed(_ e: EventMessage) -> String? {
        guard e.code == .calResult, e.arg0 == 0 else { return nil }
        switch e.arg2 {
        case 1: return "Keep the drone still"
        case 2: return "Calibration failed: put the drone on a level surface"
        case 3: return "Calibration failed: no telemetry from the flight controller"
        case 4: return "Level calibration failed: the drone is tilted more than 5 degrees"
        default: return "Calibration failed"
        }
    }

    /// EVENT STANDOFF (I-9): arg0 StandoffLevel, arg1 forward range in mm (-1 without a reading).
    public static func standoff(_ e: EventMessage) -> String? {
        guard e.code == .standoff, let level = StandoffLevel(rawValue: e.arg0) else { return nil }
        let at = e.arg1 >= 0 ? String(format: " at %.1f m", Double(e.arg1) / 1000) : ""
        switch level {
        case .clear: return nil
        case .hold: return "Obstacle ahead\(at): assist stops moving forward"
        case .backOff: return "Obstacle close ahead\(at): assist backs off"
        case .fault: return "Forward sensor not working: assist does not move forward"
        }
    }
}
