import Foundation

/// The track behind a planner intent (6.5).
public struct TrackStamp: Equatable, Sendable {
    public var valid: Bool
    public var ageAtProductionMs: Double       // frame age when the planner ran
    public var confidence: Double              // 0...1
    public init(valid: Bool, ageAtProductionMs: Double, confidence: Double) {
        self.valid = valid; self.ageAtProductionMs = ageAtProductionMs; self.confidence = confidence
    }
}

/// One source's wish, before clamps. Angles in degrees, yaw rate in deg/s, throttle relative to hover in -1...+1.
public struct ControlIntent: Equatable, Sendable {
    public var rollDeg: Double; public var pitchDeg: Double; public var yawRateDps: Double
    public var throttle: Double                // always relative to hover, -1...+1
    public var source: SetpointSource
    public var pilotPresent: Bool; public var holdRequest: Bool
    public var track: TrackStamp?              // planner intents only
    public var assistSubmode: AssistSubmode
    public var producedAtNs: UInt64

    public init(rollDeg: Double = 0, pitchDeg: Double = 0, yawRateDps: Double = 0, throttle: Double = 0,
                source: SetpointSource, pilotPresent: Bool = false, holdRequest: Bool = false,
                track: TrackStamp? = nil, assistSubmode: AssistSubmode = .none, producedAtNs: UInt64) {
        self.rollDeg = rollDeg; self.pitchDeg = pitchDeg; self.yawRateDps = yawRateDps; self.throttle = throttle
        self.source = source; self.pilotPresent = pilotPresent; self.holdRequest = holdRequest
        self.track = track; self.assistSubmode = assistSubmode; self.producedAtNs = producedAtNs
    }

    /// All zero, no flags.
    public static func neutral(source: SetpointSource, nowNs: UInt64) -> ControlIntent {
        ControlIntent(source: source, producedAtNs: nowNs)
    }

    /// All zero, `holdRequest` set.
    public static func hold(source: SetpointSource, nowNs: UInt64) -> ControlIntent {
        ControlIntent(source: source, holdRequest: true, producedAtNs: nowNs)
    }

    /// True when every number in the intent, the track included, is finite.
    public var isFinite: Bool {
        guard rollDeg.isFinite, pitchDeg.isFinite, yawRateDps.isFinite, throttle.isFinite else { return false }
        if let track { return track.ageAtProductionMs.isFinite && track.confidence.isFinite }
        return true
    }
}

/// Slow-changing facts, written from the main actor.
public struct ControlContext: Equatable, Sendable {
    public var linkConnected: Bool; public var limits: DroneLimits?; public var flightState: FlightState?
    public var sceneActive: Bool; public var gesturesEnabled: Bool; public var stickSettings: StickSettings
    public init(linkConnected: Bool = false, limits: DroneLimits? = nil, flightState: FlightState? = nil,
                sceneActive: Bool = true, gesturesEnabled: Bool = false, stickSettings: StickSettings = StickSettings()) {
        self.linkConnected = linkConnected; self.limits = limits; self.flightState = flightState
        self.sceneActive = sceneActive; self.gesturesEnabled = gesturesEnabled; self.stickSettings = stickSettings
    }
}

public struct ArbiterInputs: Sendable {
    public var nowNs: UInt64
    public var touch: ControlIntent; public var touchActive: Bool          // a finger is on either stick
    public var gamepad: ControlIntent?; public var gamepadActive: Bool     // connected, enabled, and an axis is outside its deadband
    public var gesture: ControlIntent?                                      // nil when no gesture is commanding
    public var assist: ControlIntent?; public var assistEngaged: Bool      // engaged covers pre-roll, 6.6
    public init(nowNs: UInt64, touch: ControlIntent, touchActive: Bool, gamepad: ControlIntent? = nil,
                gamepadActive: Bool = false, gesture: ControlIntent? = nil, assist: ControlIntent? = nil,
                assistEngaged: Bool = false) {
        self.nowNs = nowNs; self.touch = touch; self.touchActive = touchActive
        self.gamepad = gamepad; self.gamepadActive = gamepadActive; self.gesture = gesture
        self.assist = assist; self.assistEngaged = assistEngaged
    }
}

public struct ArbiterOutput: Equatable, Sendable {
    public var intent: ControlIntent
    public var gesturesSuppressed: Bool        // the 1000 ms touch-priority window is running
    public var pilotOverrodeAssist: Bool       // edge: touch or gamepad became active while assist was engaged
    public var plannerStale: Bool              // the planner output was older than 150 ms, so a hold went out
    public init(intent: ControlIntent, gesturesSuppressed: Bool = false, pilotOverrodeAssist: Bool = false,
                plannerStale: Bool = false) {
        self.intent = intent; self.gesturesSuppressed = gesturesSuppressed
        self.pilotOverrodeAssist = pilotOverrodeAssist; self.plannerStale = plannerStale
    }
}

public struct GovernorInputs: Sendable {
    public var nowNs: UInt64; public var intent: ControlIntent; public var context: ControlContext
    public var lastStickTouchNs: UInt64?; public var gamepadActive: Bool
    public init(nowNs: UInt64, intent: ControlIntent, context: ControlContext, lastStickTouchNs: UInt64? = nil,
                gamepadActive: Bool = false) {
        self.nowNs = nowNs; self.intent = intent; self.context = context
        self.lastStickTouchNs = lastStickTouchNs; self.gamepadActive = gamepadActive
    }
}

public struct GovernorOutput: Equatable, Sendable {
    public var message: SetpointMessage        // wire-scaled, clamped, flags final
    public var clamped: Bool                   // any axis hit a clamp
    public var handsFreeLand: Bool             // edge: the hands-free guard of 4.8 fired
    public var sanitised: Bool                 // a non-finite value was replaced by a hold
    public init(message: SetpointMessage, clamped: Bool = false, handsFreeLand: Bool = false, sanitised: Bool = false) {
        self.message = message; self.clamped = clamped; self.handsFreeLand = handsFreeLand; self.sanitised = sanitised
    }
}
