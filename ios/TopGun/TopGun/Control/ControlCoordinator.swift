import Foundation
import os
import TopGunKit

struct ControlEdges: Equatable, Sendable { var pilotOverrodeAssist = false, handsFreeLand = false, plannerStale = false }
struct ControlSnapshot: Equatable, Sendable { var arbiter: ArbiterOutput; var governor: GovernorOutput; var atNs: UInt64 }

/// One unfair lock around the inputs, the arbiter, and the governor (6.5). Writers store the newest value and return.
/// The reader runs on tg.setpoint at 50 Hz and never blocks on anything but this lock.
final class ControlCoordinator: @unchecked Sendable {
    private struct State: Sendable {
        var touchInput = StickInput.centred
        var lastStickTouchNs: UInt64?
        var gamepad: ControlIntent?; var gamepadActive = false
        var gesture: ControlIntent?
        var assist: ControlIntent?; var assistEngaged = false
        var context = ControlContext()
        var arbiter = ControlArbiter()
        var governor = SafetyGovernor()
        var edges = ControlEdges()
        var last: ControlSnapshot?
    }
    private let lock = OSAllocatedUnfairLock(initialState: State())

    init() {}

    func setTouch(_ input: StickInput, atNs: UInt64) {
        lock.withLock { s in
            s.touchInput = input
            if input.anyTouched { s.lastStickTouchNs = atNs }
        }
    }

    func setGamepad(_ intent: ControlIntent?, active: Bool) {
        lock.withLock { s in s.gamepad = intent; s.gamepadActive = active && intent != nil }
    }

    func setGesture(_ intent: ControlIntent?) { lock.withLock { $0.gesture = intent } }
    func setAssist(_ intent: ControlIntent?) { lock.withLock { $0.assist = intent } }
    func setAssistEngaged(_ on: Bool) {
        lock.withLock { s in
            s.assistEngaged = on
            if !on { s.assist = nil }
        }
    }
    func setContext(_ c: ControlContext) { lock.withLock { $0.context = c } }
    func noteEstop(atNs: UInt64) { lock.withLock { $0.governor.noteEstop(nowNs: atNs) } }

    /// Called by SetpointPump on tg.setpoint. Arbitrate and govern under the lock.
    func setpoint(nowNs: UInt64) -> SetpointMessage {
        lock.withLock { s in
            let settings = s.context.limits.map { s.context.stickSettings.capped(by: $0) } ?? s.context.stickSettings
            let touch = StickShaping.intent(s.touchInput, settings: settings, source: .touch, nowNs: nowNs)
            let a = s.arbiter.arbitrate(ArbiterInputs(nowNs: nowNs, touch: touch, touchActive: s.touchInput.anyTouched,
                                                      gamepad: s.gamepad, gamepadActive: s.gamepadActive,
                                                      gesture: s.gesture, assist: s.assist, assistEngaged: s.assistEngaged))
            let g = s.governor.govern(GovernorInputs(nowNs: nowNs, intent: a.intent, context: s.context,
                                                     lastStickTouchNs: s.lastStickTouchNs, gamepadActive: s.gamepadActive))
            if a.pilotOverrodeAssist { s.edges.pilotOverrodeAssist = true }
            if a.plannerStale { s.edges.plannerStale = true }
            if g.handsFreeLand { s.edges.handsFreeLand = true }
            s.last = ControlSnapshot(arbiter: a, governor: g, atNs: nowNs)
            return g.message
        }
    }

    /// FlightSession, 10 Hz. Returns and clears the latched edges.
    func drainEdges() -> ControlEdges {
        lock.withLock { s in
            defer { s.edges = ControlEdges() }
            return s.edges
        }
    }

    func snapshot() -> ControlSnapshot? { lock.withLock { $0.last } }
}
