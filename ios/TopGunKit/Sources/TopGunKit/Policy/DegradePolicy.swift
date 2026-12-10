import Foundation

public enum ThermalLevel: Int, Sendable { case nominal = 0, fair, serious, critical }
public enum AppScene: Sendable { case active, inactive, background }
public enum LinkIndicator: Sendable { case green, amber, poor, lost }

public struct DegradeInputs: Sendable {
    public var nowNs: UInt64
    public var linkConnected: Bool; public var airborne: Bool; public var assistActive: Bool; public var recording: Bool
    public var smoothedRttMs: Double?; public var telemetryAgeMs: Double?
    public var videoDropPermille: Int; public var videoFpsX10: Int; public var lastFrameAgeMs: Double?
    public var meanVisionMs: Double            // tracker and hand pose together, mean per frame over 1000 ms
    public var thermal: ThermalLevel
    public var availableMemoryMB: Int          // os_proc_available_memory()
    public var memoryWarning: Bool             // a system memory warning arrived since the last call
    public var recorderSkipPermille: Int       // over 5000 ms
    public var freeStorageMB: Int
    public var phoneBatteryPct: Int?           // nil when unknown
    public var scene: AppScene

    /// Defaults describe a healthy, connected link on the ground.
    public init(nowNs: UInt64, linkConnected: Bool = true, airborne: Bool = false, assistActive: Bool = false,
                recording: Bool = false, smoothedRttMs: Double? = 20, telemetryAgeMs: Double? = 40,
                videoDropPermille: Int = 0, videoFpsX10: Int = 250, lastFrameAgeMs: Double? = 90,
                meanVisionMs: Double = 15, thermal: ThermalLevel = .nominal, availableMemoryMB: Int = 2000,
                memoryWarning: Bool = false, recorderSkipPermille: Int = 0, freeStorageMB: Int = 20_000,
                phoneBatteryPct: Int? = 80, scene: AppScene = .active) {
        self.nowNs = nowNs; self.linkConnected = linkConnected; self.airborne = airborne
        self.assistActive = assistActive; self.recording = recording; self.smoothedRttMs = smoothedRttMs
        self.telemetryAgeMs = telemetryAgeMs; self.videoDropPermille = videoDropPermille; self.videoFpsX10 = videoFpsX10
        self.lastFrameAgeMs = lastFrameAgeMs; self.meanVisionMs = meanVisionMs; self.thermal = thermal
        self.availableMemoryMB = availableMemoryMB; self.memoryWarning = memoryWarning
        self.recorderSkipPermille = recorderSkipPermille; self.freeStorageMB = freeStorageMB
        self.phoneBatteryPct = phoneBatteryPct; self.scene = scene
    }
}

public struct DegradeWarnings: OptionSet, Sendable, Hashable {
    public let rawValue: UInt16
    public init(rawValue: UInt16) { self.rawValue = rawValue }
    public static let linkAmber = DegradeWarnings(rawValue: 1 << 0)
    public static let linkPoor = DegradeWarnings(rawValue: 1 << 1)
    public static let telemetryLost = DegradeWarnings(rawValue: 1 << 2)
    public static let videoLossy = DegradeWarnings(rawValue: 1 << 3)
    public static let visionSlow = DegradeWarnings(rawValue: 1 << 4)
    public static let thermalSerious = DegradeWarnings(rawValue: 1 << 5)
    public static let thermalCritical = DegradeWarnings(rawValue: 1 << 6)
    public static let memoryLow = DegradeWarnings(rawValue: 1 << 7)
    public static let memoryCritical = DegradeWarnings(rawValue: 1 << 8)
    public static let recorderSkipping = DegradeWarnings(rawValue: 1 << 9)
    public static let storageLow = DegradeWarnings(rawValue: 1 << 10)
    public static let phoneBatteryLow = DegradeWarnings(rawValue: 1 << 11)
    public static let phoneBatteryCritical = DegradeWarnings(rawValue: 1 << 12)
}

/// Levels. Each holds until its trigger clears.
public struct DegradeDecision: Equatable, Sendable {
    public var linkIndicator: LinkIndicator = .green
    public var plannerGainsHalved = false      // mirrors the planner's own RTT rule, for the HUD
    public var engageAllowed = true
    public var gesturesAllowed = true; public var droneFeedGesturesAllowed = true; public var handPosePaused = false
    public var visionDivider = 1               // 1 or 2
    public var frontCameraFps = 30             // 30 or 15
    public var framePoolSize = 8               // 8 or 4
    public var recorderBitRateScale = 1.0      // 1.0 or 0.5
    public var armAllowed = true               // false below 5 % phone battery
    public var holdRequest = false             // scene not active
    public var warnings: DegradeWarnings = []
    public init() {}
}

/// Edges. Each fires once when its trigger starts.
public enum DegradeAction: Equatable, Sendable {
    case cancelAssist(rule: String)
    case setVideoProfile(UInt8)
    case stopRecording(rule: String)
    case land(repeats: Int, spacingMs: Int, rule: String)
    case haptic(rule: String)
    case log(rule: String)
}

/// The table of 1.3.2, one named rule per row. A rule becomes active when its trigger has held for the rule's time
/// (0 for an instant rule) and clears when the metric has been back inside the limit for 1000 ms.
public struct DegradePolicy: Sendable {
    public enum Rule: String, CaseIterable, Sendable {
        case rttAmber, rttCancel, rttPoor, telemetryStale, telemetryLost, videoProfileDrop, videoCancel,
             videoFpsEngage, videoFpsCancel, visionSlow, visionOverload, thermalSerious, thermalCritical, memoryLow,
             memoryCritical, recorderSkipping, storageLow, phoneBatteryLow, phoneBatteryCritical, sceneInactive,
             sceneBackground

        /// How long the trigger must hold before the rule becomes active, in ms.
        public var holdMs: Int {
            switch self {
            case .rttAmber, .videoFpsCancel: return 1000
            case .rttCancel, .rttPoor: return 500
            default: return 0
            }
        }

        /// Rules whose action cancels assisted flight. While one is active, engagement is not allowed either.
        public var cancelsAssist: Bool {
            switch self {
            case .rttCancel, .telemetryStale, .videoCancel, .videoFpsCancel, .visionOverload, .thermalCritical, .memoryCritical:
                return true
            default: return false
            }
        }

        public var stopsRecording: Bool {
            self == .thermalCritical || self == .memoryCritical || self == .storageLow
        }
    }

    public static let clearMs = 1000
    public static let handPosePauseMs = 5000

    private struct RuleState: Sendable {
        var conditionSinceNs: UInt64?
        var clearSinceNs: UInt64?
        var active = false
        var assistCancelled = false
        var recordingStopped = false
        var landed = false
    }

    private var states: [Rule: RuleState] = [:]
    private var handPosePausedUntilNs: UInt64?

    public init() {}

    public mutating func reset() {
        states.removeAll()
        handPosePausedUntilNs = nil
    }

    public func isActive(_ r: Rule) -> Bool { states[r]?.active ?? false }

    /// The trigger condition of each row.
    static func condition(_ r: Rule, _ i: DegradeInputs) -> Bool {
        let rtt = i.smoothedRttMs ?? 0
        let tAge = i.telemetryAgeMs ?? 0
        switch r {
        case .rttAmber: return rtt > 120
        case .rttCancel: return rtt > 200
        case .rttPoor: return rtt > 350
        case .telemetryStale: return i.linkConnected && tAge > Double(Timing.telemetryStale)
        case .telemetryLost: return i.linkConnected && tAge > Double(Timing.telemetryLost)
        case .videoProfileDrop: return i.linkConnected && i.videoDropPermille > 150
        case .videoCancel: return i.linkConnected && i.videoDropPermille > 400
        case .videoFpsEngage, .videoFpsCancel: return i.videoFpsX10 < 100
        case .visionSlow: return i.meanVisionMs > 50
        case .visionOverload: return i.meanVisionMs > 100
        case .thermalSerious: return i.thermal.rawValue >= ThermalLevel.serious.rawValue
        case .thermalCritical: return i.thermal == .critical
        case .memoryLow: return i.availableMemoryMB < 500
        case .memoryCritical: return i.availableMemoryMB < 200 || i.memoryWarning
        case .recorderSkipping: return i.recorderSkipPermille > 200
        case .storageLow: return i.freeStorageMB < 200
        case .phoneBatteryLow: return (i.phoneBatteryPct ?? 100) < 10
        case .phoneBatteryCritical: return (i.phoneBatteryPct ?? 100) < 5
        case .sceneInactive: return i.scene == .inactive
        case .sceneBackground: return i.scene == .background
        }
    }

    public mutating func evaluate(_ inputs: DegradeInputs) -> (decision: DegradeDecision, actions: [DegradeAction]) {
        let now = inputs.nowNs
        var actions: [DegradeAction] = []

        for rule in Rule.allCases {
            var s = states[rule] ?? RuleState()
            var started = false
            if Self.condition(rule, inputs) {
                s.clearSinceNs = nil
                let since = s.conditionSinceNs ?? now
                s.conditionSinceNs = since
                if !s.active && elapsedMs(since, now) >= Double(rule.holdMs) {
                    s.active = true
                    started = true
                }
            } else {
                s.conditionSinceNs = nil
                if s.active {
                    let since = s.clearSinceNs ?? now
                    s.clearSinceNs = since
                    if elapsedMs(since, now) >= Double(Self.clearMs) {
                        s = RuleState()
                    }
                }
            }

            if started {
                actions.append(.log(rule: rule.rawValue))
                switch rule {
                case .rttPoor: actions.append(.haptic(rule: rule.rawValue))
                case .videoProfileDrop: actions.append(.setVideoProfile(0))
                case .visionOverload: handPosePausedUntilNs = now &+ msToNs(Self.handPosePauseMs)
                default: break
                }
            }
            if s.active {
                // Once per activation, and only while there is something to act on.
                if rule.cancelsAssist && inputs.assistActive && !s.assistCancelled {
                    s.assistCancelled = true
                    actions.append(.cancelAssist(rule: rule.rawValue))
                }
                if rule.stopsRecording && inputs.recording && !s.recordingStopped {
                    s.recordingStopped = true
                    actions.append(.stopRecording(rule: rule.rawValue))
                }
                if inputs.airborne && !s.landed {
                    if rule == .thermalCritical {
                        s.landed = true
                        actions.append(.land(repeats: 1, spacingMs: 0, rule: rule.rawValue))
                    } else if rule == .sceneBackground && started {
                        s.landed = true
                        actions.append(.land(repeats: 3, spacingMs: 20, rule: rule.rawValue))
                    }
                }
            }
            states[rule] = s
        }

        var d = DegradeDecision()
        let snapshot = states
        let on = { (r: Rule) -> Bool in snapshot[r]?.active ?? false }

        if !inputs.linkConnected || (inputs.telemetryAgeMs ?? 0) > Double(Timing.telemetryLost) {
            d.linkIndicator = .lost
        } else if on(.rttPoor) {
            d.linkIndicator = .poor
        } else if on(.rttAmber) {
            d.linkIndicator = .amber
        }
        d.plannerGainsHalved = on(.rttAmber)
        d.engageAllowed = inputs.linkConnected && !Rule.allCases.contains(where: { $0.cancelsAssist && on($0) })
            && !on(.videoFpsEngage)
        d.gesturesAllowed = !on(.rttPoor) && !on(.telemetryStale)
        d.droneFeedGesturesAllowed = d.gesturesAllowed && !on(.videoCancel)
        if let until = handPosePausedUntilNs, now >= until, !on(.visionOverload) { handPosePausedUntilNs = nil }
        d.handPosePaused = handPosePausedUntilNs != nil || on(.visionOverload) || on(.memoryLow)
        d.visionDivider = on(.visionSlow) || on(.thermalSerious) ? 2 : 1
        d.frontCameraFps = on(.visionSlow) || on(.thermalSerious) ? 15 : 30
        d.framePoolSize = on(.memoryLow) ? 4 : 8
        d.recorderBitRateScale = on(.thermalSerious) ? 0.5 : 1.0
        d.armAllowed = !on(.phoneBatteryCritical)
        d.holdRequest = inputs.scene != .active

        var w: DegradeWarnings = []
        if on(.rttAmber) { w.insert(.linkAmber) }
        if on(.rttPoor) { w.insert(.linkPoor) }
        if on(.telemetryStale) { w.insert(.telemetryLost) }
        if on(.videoProfileDrop) { w.insert(.videoLossy) }
        if on(.visionSlow) { w.insert(.visionSlow) }
        if on(.thermalSerious) { w.insert(.thermalSerious) }
        if on(.thermalCritical) { w.insert(.thermalCritical) }
        if on(.memoryLow) { w.insert(.memoryLow) }
        if on(.memoryCritical) { w.insert(.memoryCritical) }
        if on(.recorderSkipping) { w.insert(.recorderSkipping) }
        if on(.storageLow) { w.insert(.storageLow) }
        if on(.phoneBatteryLow) { w.insert(.phoneBatteryLow) }
        if on(.phoneBatteryCritical) { w.insert(.phoneBatteryCritical) }
        d.warnings = w
        return (d, actions)
    }
}
