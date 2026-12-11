import Foundation

/// Clamps the arbiter's intent, scales it to the wire, and sets the flags (6.5, steps 1 to 9).
public struct SafetyGovernor: Sendable {
    public static let estopFlagMs = 1000
    public static let handsFreeMs = 5000
    public static let assistTiltCapDeg = 6.0, assistYawCapDps = 40.0, assistThrottleCap = 0.5
    public static let gestureYawCapDps = 30.0

    private var estopUntilNs: UInt64?
    private var guardSinceNs: UInt64?          // when the hands-free conditions last became true
    private var guardFired = false
    private var guardFiredAtNs: UInt64 = 0

    public init() {}

    public mutating func noteEstop(nowNs: UInt64) {
        estopUntilNs = nowNs &+ msToNs(Self.estopFlagMs)
    }

    public mutating func reset() {
        estopUntilNs = nil
        guardSinceNs = nil
        guardFired = false
        guardFiredAtNs = 0
    }

    public mutating func govern(_ inputs: GovernorInputs) -> GovernorOutput {
        let now = inputs.nowNs
        var intent = inputs.intent
        var sanitised = false
        var clamped = false

        // 1. Sanitise.
        if !intent.isFinite {
            intent = .hold(source: intent.source, nowNs: now)
            sanitised = true
        }

        // 5. No limits known: hold. Checked before the clamps, which need the limits.
        if let limits = inputs.context.limits {
            // 2 to 4. Clamp per source.
            switch intent.source {
            case .assistPlanner:
                let tilt = min(Self.assistTiltCapDeg, limits.tiltMaxAssistDeg)
                let yaw = min(Self.assistYawCapDps, limits.yawRateMaxAssistDps)
                clamped = Self.clamp(&intent, tilt: tilt, yaw: yaw, throttle: Self.assistThrottleCap)
            case .gesture:
                clamped = intent.rollDeg != 0 || intent.pitchDeg != 0 || intent.throttle != 0
                intent.rollDeg = 0; intent.pitchDeg = 0; intent.throttle = 0
                let y = intent.yawRateDps.clamped(to: -Self.gestureYawCapDps...Self.gestureYawCapDps)
                if y != intent.yawRateDps { clamped = true; intent.yawRateDps = y }
            case .touch, .gamepad, .scriptTest, .none:
                let s = inputs.context.stickSettings
                let tilt = min(s.tiltMaxAppDeg, limits.tiltMaxManualDeg)
                let yaw = min(s.yawMaxAppDps, limits.yawRateMaxManualDps)
                clamped = Self.clamp(&intent, tilt: tilt, yaw: yaw, throttle: 1)
            }
        } else {
            let keep = intent.source
            intent = .hold(source: keep, nowNs: now)
        }

        // 6. Scale.
        var m = SetpointMessage(rollCmd: Self.wire(intent.rollDeg * 100), pitchCmd: Self.wire(intent.pitchDeg * 100),
                                yawRateCmd: Self.wire(intent.yawRateDps * 10), throttleCmd: Self.wire(intent.throttle * 10000),
                                source: intent.source, flags: [.thrRelative])

        // 7. Track fields.
        if intent.source == .assistPlanner {
            m.assistSubmode = intent.assistSubmode
            if let t = intent.track {
                let age = t.ageAtProductionMs + elapsedMs(intent.producedAtNs, now)
                let ageMs = UInt16(min(65534, max(0, age.rounded())))
                m.trackAgeMs = ageMs
                m.trackQuality = UInt8(min(255, max(0, (t.confidence * 255).rounded())))
                if t.valid && Int(ageMs) <= Timing.trackAgeMax { m.flags.insert(.trackValid) }
            }
        }

        // 8. Flags.
        if intent.pilotPresent { m.flags.insert(.pilotPresent) }
        if intent.holdRequest || !inputs.context.sceneActive { m.flags.insert(.holdRequest) }
        if let until = estopUntilNs {
            if now < until { m.flags.insert(.estop) } else { estopUntilNs = nil }
        }

        // 9. Hands-free guard.
        let handsFree = guardStep(inputs)

        return GovernorOutput(message: m, clamped: clamped, handsFreeLand: handsFree, sanitised: sanitised)
    }

    /// Raised once when gestures are on, the state is MANUAL_FLIGHT, no gamepad is active, and no stick was touched for
    /// 5000 ms. The 5000 ms count from the later of the last stick touch and the moment the conditions became true.
    /// A stick touch after the guard fired, or the conditions dropping, re-arms it.
    private mutating func guardStep(_ inputs: GovernorInputs) -> Bool {
        let now = inputs.nowNs
        let c = inputs.context
        let conditions = c.gesturesEnabled && c.flightState == .manualFlight && !inputs.gamepadActive
        guard conditions else {
            guardSinceNs = nil
            guardFired = false
            return false
        }
        if guardSinceNs == nil { guardSinceNs = now }
        if guardFired, let touch = inputs.lastStickTouchNs, touch > guardFiredAtNs { guardFired = false }
        guard !guardFired else { return false }
        let reference = max(guardSinceNs ?? now, inputs.lastStickTouchNs ?? 0)
        guard elapsedMs(reference, now) >= Double(Self.handsFreeMs) else { return false }
        guardFired = true
        guardFiredAtNs = now
        return true
    }

    /// Clamps roll and pitch to ±tilt, yaw rate to ±yaw, throttle to ±throttle. True when anything changed.
    private static func clamp(_ i: inout ControlIntent, tilt: Double, yaw: Double, throttle: Double) -> Bool {
        let r = i.rollDeg.clamped(to: -tilt...tilt), p = i.pitchDeg.clamped(to: -tilt...tilt)
        let y = i.yawRateDps.clamped(to: -yaw...yaw), t = i.throttle.clamped(to: -throttle...throttle)
        let changed = r != i.rollDeg || p != i.pitchDeg || y != i.yawRateDps || t != i.throttle
        i.rollDeg = r; i.pitchDeg = p; i.yawRateDps = y; i.throttle = t
        return changed
    }

    /// round() half away from zero, then saturated to Int16.
    static func wire(_ v: Double) -> Int16 {
        guard v.isFinite else { return 0 }
        return Int16(max(-32768, min(32767, v.rounded())))
    }
}
