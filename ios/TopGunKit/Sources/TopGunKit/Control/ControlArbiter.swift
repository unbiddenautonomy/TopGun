import Foundation

/// Picks one intent per 20 ms tick (6.5). First match wins:
/// 1 touch, 2 gamepad, 3 gesture outside the suppression window, 4 fresh planner, 5 stale planner hold, 6 centred touch.
public struct ControlArbiter: Sendable {
    public static let suppressionMs = 1000
    public static let plannerMaxAgeMs = Timing.plannerOutputValid

    private var lastPilotTickNs: UInt64?       // last tick with a finger on a stick or the gamepad active
    private var pilotWasActive = false

    public init() {}

    public mutating func arbitrate(_ inputs: ArbiterInputs) -> ArbiterOutput {
        let now = inputs.nowNs
        let pilotActive = inputs.touchActive || inputs.gamepadActive
        let overrode = pilotActive && !pilotWasActive && inputs.assistEngaged
        pilotWasActive = pilotActive
        if pilotActive { lastPilotTickNs = now }
        let suppressed: Bool = {
            guard let last = lastPilotTickNs else { return false }
            return now < last &+ msToNs(Self.suppressionMs)
        }()

        if inputs.touchActive {
            var i = inputs.touch
            i.source = .touch; i.pilotPresent = true; i.track = nil; i.assistSubmode = .none
            return ArbiterOutput(intent: i, gesturesSuppressed: suppressed, pilotOverrodeAssist: overrode)
        }
        if inputs.gamepadActive, var i = inputs.gamepad {
            i.source = .gamepad; i.pilotPresent = true; i.track = nil; i.assistSubmode = .none
            return ArbiterOutput(intent: i, gesturesSuppressed: suppressed, pilotOverrodeAssist: overrode)
        }
        if !suppressed, var i = inputs.gesture {
            i.source = .gesture; i.pilotPresent = false; i.track = nil; i.assistSubmode = .none
            return ArbiterOutput(intent: i, gesturesSuppressed: false, pilotOverrodeAssist: overrode)
        }
        if inputs.assistEngaged {
            // An intent stamped after `now` (written while this tick ran) counts as age 0.
            if var i = inputs.assist, elapsedMs(i.producedAtNs, now) <= Double(Self.plannerMaxAgeMs) {
                i.source = .assistPlanner; i.pilotPresent = false
                return ArbiterOutput(intent: i, gesturesSuppressed: suppressed, pilotOverrodeAssist: overrode)
            }
            return ArbiterOutput(intent: .hold(source: .assistPlanner, nowNs: now), gesturesSuppressed: suppressed,
                                 pilotOverrodeAssist: overrode, plannerStale: true)
        }
        return ArbiterOutput(intent: .neutral(source: .touch, nowNs: now), gesturesSuppressed: suppressed,
                             pilotOverrodeAssist: overrode)
    }

    public mutating func reset() {
        lastPilotTickNs = nil
        pilotWasActive = false
    }
}
