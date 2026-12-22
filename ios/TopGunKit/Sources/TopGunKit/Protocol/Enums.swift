import Foundation

public enum FlightState: UInt8, Sendable, CaseIterable {
    case boot = 0, calibrating, disarmedSafe, armedIdle, manualFlight, assistedTracking, failsafeHoldOrDescend, emergencyDisarmed

    public var motorsLive: Bool { self == .armedIdle || isAirborne }
    public var isAirborne: Bool { self == .manualFlight || self == .assistedTracking || self == .failsafeHoldOrDescend }
}

public enum Reason: UInt8, Sendable, CaseIterable {      // values 0 to 33 of 3.1.5, in order
    case none = 0, bootOK, calDone, cmdCalibrate, cmdArm, cmdDisarm, idleTimeout, takeoffThrottle, landedStick, cmdModeAssist,
         cmdModeManual, trackLost, pilotOverride, linkDegraded, linkLoss, linkRecovered, lowBattLand, cmdLand, cmdResume,
         descendComplete, touchdown, resourceCritical, cmdEstop, vbatCritical, imuFault, fcLinkFault, tiltLimit, ctrlWdt,
         initFault, fcArmRefused, cmdClearEmergency, cmdReboot, motorOutFault, calTimeout
}

public enum MessageType: UInt8, Sendable, CaseIterable {
    case hello = 0x01, heartbeat = 0x02, setpoint = 0x03, command = 0x04
    case helloAck = 0x81, telemetry = 0x82, status = 0x83, commandAck = 0x84, event = 0x85, videoChunk = 0xA0
}

public enum CommandID: UInt8, Sendable, CaseIterable {
    case arm = 0x01, disarm, estop, setMode, land, resume, calibrate, setVideoProfile, sdRecord, setParam, getParam,
         saveParams, clearEmergency, reboot
}

public enum CommandResult: UInt8, Sendable, CaseIterable {
    case ok = 0, errState, errArg, errUnsupported, errPrearm, errBusy, errToken, errStorage
}

public enum SetpointSource: UInt8, Sendable, CaseIterable {
    case none = 0, touch, gesture, assistPlanner, gamepad, scriptTest

    /// Pilot sources of 3.3.2. GESTURE and ASSIST_PLANNER are not.
    public var isPilot: Bool { self == .touch || self == .gamepad || self == .scriptTest }
}

public enum AssistSubmode: UInt8, Sendable, CaseIterable { case none = 0, follow, zoom, relocate, orbit }
public enum HelloResult: UInt8, Sendable, CaseIterable { case ok = 0, busy, version }
public enum TargetType: UInt8, Sendable, CaseIterable { case splitFC = 1, singleESP32 = 2 }
public enum SDState: UInt8, Sendable, CaseIterable { case noSlot = 0, noCard, idle, recording, pausedOverload, error }

public enum EventCode: UInt16, Sendable, CaseIterable {
    case stateChange = 1, degradeChange, faultRaised, faultCleared, sdState, videoProfile, session, prearmFail,
         fcArmRefused, calResult, paramChanged, battery, bootInfo, ctrlOverrun, thrCeiling, camZoom, standoff
}

/// arg2 of EVENT CAM_ZOOM (I-25).
public enum CamZoomResult: Int32, Sendable { case ok = 0, unsupported = 1, sensorError = 2 }

/// arg0 of EVENT STANDOFF (I-9): what the forward rangefinder lets assisted flight do.
public enum StandoffLevel: Int32, Sendable { case clear = 0, hold = 1, backOff = 2, fault = 3 }

// Option sets. Bit positions are those of 3.1.4 and 3.1.5.

public struct StatusFlags: OptionSet, Sendable, Hashable {
    public let rawValue: UInt16
    public init(rawValue: UInt16) { self.rawValue = rawValue }
    public static let linkOK = StatusFlags(rawValue: 1 << 0)
    public static let vehicleHealthy = StatusFlags(rawValue: 1 << 1)
    public static let calibrated = StatusFlags(rawValue: 1 << 2)
    public static let motorsLive = StatusFlags(rawValue: 1 << 3)
    public static let airborne = StatusFlags(rawValue: 1 << 4)
    public static let hoverValid = StatusFlags(rawValue: 1 << 5)
    public static let battWarn = StatusFlags(rawValue: 1 << 6)
    public static let battLand = StatusFlags(rawValue: 1 << 7)
    public static let fsPhaseHold = StatusFlags(rawValue: 1 << 8)
    public static let fsPhaseDescend = StatusFlags(rawValue: 1 << 9)
    public static let thrCeilingActive = StatusFlags(rawValue: 1 << 10)
    public static let assistLimitsActive = StatusFlags(rawValue: 1 << 11)
    public static let setpointStale = StatusFlags(rawValue: 1 << 12)
    public static let physCtrlActive = StatusFlags(rawValue: 1 << 13)
    public static let faultLatched = StatusFlags(rawValue: 1 << 14)
    public static let benchMode = StatusFlags(rawValue: 1 << 15)
}

public struct PrearmFlags: OptionSet, Sendable, Hashable {
    public let rawValue: UInt16
    public init(rawValue: UInt16) { self.rawValue = rawValue }
    public static let linkNotFresh = PrearmFlags(rawValue: 1 << 0)
    public static let throttleNotLow = PrearmFlags(rawValue: 1 << 1)
    public static let notCalibrated = PrearmFlags(rawValue: 1 << 2)
    public static let tiltTooHigh = PrearmFlags(rawValue: 1 << 3)
    public static let vbatTooLow = PrearmFlags(rawValue: 1 << 4)
    public static let faultActive = PrearmFlags(rawValue: 1 << 5)
    public static let benchMode = PrearmFlags(rawValue: 1 << 6)
    public static let fcNotReady = PrearmFlags(rawValue: 1 << 7)
    public static let gyroMoving = PrearmFlags(rawValue: 1 << 8)
    public static let appNotForeground = PrearmFlags(rawValue: 1 << 9)
    public static let degraded = PrearmFlags(rawValue: 1 << 10)
    public static let emergencyLatched = PrearmFlags(rawValue: 1 << 11)
    public static let flashBusy = PrearmFlags(rawValue: 1 << 12)

    /// Every defined bit, lowest first, with its name.
    public static let named: [(PrearmFlags, String)] = [
        (.linkNotFresh, "LINK_NOT_FRESH"), (.throttleNotLow, "THROTTLE_NOT_LOW"), (.notCalibrated, "NOT_CALIBRATED"),
        (.tiltTooHigh, "TILT_TOO_HIGH"), (.vbatTooLow, "VBAT_TOO_LOW"), (.faultActive, "FAULT_ACTIVE"),
        (.benchMode, "BENCH_MODE"), (.fcNotReady, "FC_NOT_READY"), (.gyroMoving, "GYRO_MOVING"),
        (.appNotForeground, "APP_NOT_FOREGROUND"), (.degraded, "DEGRADED"), (.emergencyLatched, "EMERGENCY_LATCHED"),
        (.flashBusy, "FLASH_BUSY"),
    ]
}

public struct FaultFlags: OptionSet, Sendable, Hashable {
    public let rawValue: UInt16
    public init(rawValue: UInt16) { self.rawValue = rawValue }
    public static let imuFault = FaultFlags(rawValue: 1 << 0)
    public static let fcLinkFault = FaultFlags(rawValue: 1 << 1)
    public static let camFault = FaultFlags(rawValue: 1 << 2)
    public static let sdFault = FaultFlags(rawValue: 1 << 3)
    public static let nvsFault = FaultFlags(rawValue: 1 << 4)
    public static let wdtResetLastBoot = FaultFlags(rawValue: 1 << 5)
    public static let brownoutLastBoot = FaultFlags(rawValue: 1 << 6)
    public static let stackLow = FaultFlags(rawValue: 1 << 7)
    public static let heapLow = FaultFlags(rawValue: 1 << 8)
    public static let motorOutFault = FaultFlags(rawValue: 1 << 9)
    public static let panicResetLastBoot = FaultFlags(rawValue: 1 << 10)

    public static let named: [(FaultFlags, String)] = [
        (.imuFault, "IMU_FAULT"), (.fcLinkFault, "FC_LINK_FAULT"), (.camFault, "CAM_FAULT"), (.sdFault, "SD_FAULT"),
        (.nvsFault, "NVS_FAULT"), (.wdtResetLastBoot, "WDT_RESET_LAST_BOOT"), (.brownoutLastBoot, "BROWNOUT_LAST_BOOT"),
        (.stackLow, "STACK_LOW"), (.heapLow, "HEAP_LOW"), (.motorOutFault, "MOTOR_OUT_FAULT"),
        (.panicResetLastBoot, "PANIC_RESET_LAST_BOOT"),
    ]
}

public struct SetpointFlags: OptionSet, Sendable, Hashable {
    public let rawValue: UInt8
    public init(rawValue: UInt8) { self.rawValue = rawValue }
    public static let thrRelative = SetpointFlags(rawValue: 1 << 0)
    public static let trackValid = SetpointFlags(rawValue: 1 << 1)
    public static let pilotPresent = SetpointFlags(rawValue: 1 << 2)
    public static let holdRequest = SetpointFlags(rawValue: 1 << 3)
    public static let estop = SetpointFlags(rawValue: 1 << 7)
    public static let reservedMask: UInt8 = 0x70
}

public struct AppFlags: OptionSet, Sendable, Hashable {
    public let rawValue: UInt16
    public init(rawValue: UInt16) { self.rawValue = rawValue }
    public static let appForeground = AppFlags(rawValue: 1 << 0)
    public static let recordingLocal = AppFlags(rawValue: 1 << 1)
    public static let trackerLocked = AppFlags(rawValue: 1 << 2)
    public static let gesturesEnabled = AppFlags(rawValue: 1 << 3)
    public static let thermalSerious = AppFlags(rawValue: 1 << 4)
    public static let thermalCritical = AppFlags(rawValue: 1 << 5)
    public static let lowPhoneBattery = AppFlags(rawValue: 1 << 6)
    public static let pilotTouchPresent = AppFlags(rawValue: 1 << 7)
    public static let reservedMask: UInt16 = 0xFF00
}

public struct AppCaps: OptionSet, Sendable, Hashable {
    public let rawValue: UInt16
    public init(rawValue: UInt16) { self.rawValue = rawValue }
    public static let touch = AppCaps(rawValue: 1 << 0)
    public static let gestureFrontCamera = AppCaps(rawValue: 1 << 1)
    public static let gestureDroneFeed = AppCaps(rawValue: 1 << 2)
    public static let tracker = AppCaps(rawValue: 1 << 3)
    public static let gamepad = AppCaps(rawValue: 1 << 4)
    public static let recorder = AppCaps(rawValue: 1 << 5)
    public static let reservedMask: UInt16 = 0xFFC0
}

public struct Capabilities: OptionSet, Sendable, Hashable {
    public let rawValue: UInt32
    public init(rawValue: UInt32) { self.rawValue = rawValue }
    public static let camera = Capabilities(rawValue: 1 << 0)
    public static let sdSlot = Capabilities(rawValue: 1 << 1)
    public static let sdCardMounted = Capabilities(rawValue: 1 << 2)
    public static let baro = Capabilities(rawValue: 1 << 3)
    public static let tofForward = Capabilities(rawValue: 1 << 4)
    public static let opticalFlow = Capabilities(rawValue: 1 << 5)
    public static let currentSensor = Capabilities(rawValue: 1 << 6)
    public static let physControllerPort = Capabilities(rawValue: 1 << 7)
    public static let attitude25Hz = Capabilities(rawValue: 1 << 8)
}
