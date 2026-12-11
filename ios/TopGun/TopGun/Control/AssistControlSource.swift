import Foundation
import os
import TopGunKit

struct EngageBlockers: OptionSet, Equatable, Sendable {
    let rawValue: UInt16
    static let noSession = EngageBlockers(rawValue: 1 << 0)
    static let notManualFlight = EngageBlockers(rawValue: 1 << 1)
    static let hoverNotValid = EngageBlockers(rawValue: 1 << 2)
    static let telemetryStale = EngageBlockers(rawValue: 1 << 3)
    static let rttHigh = EngageBlockers(rawValue: 1 << 4)
    static let lowFrameRate = EngageBlockers(rawValue: 1 << 5)
    static let frameStale = EngageBlockers(rawValue: 1 << 6)
    static let noTarget = EngageBlockers(rawValue: 1 << 7)
    static let lowConfidence = EngageBlockers(rawValue: 1 << 8)
    static let policyBlocked = EngageBlockers(rawValue: 1 << 9)
    static let moveRunning = EngageBlockers(rawValue: 1 << 10)

    static let texts: [(EngageBlockers, String)] = [
        (.noSession, "Not connected"), (.notManualFlight, "Take off first"), (.hoverNotValid, "Hover estimate not ready"),
        (.telemetryStale, "Telemetry late"), (.rttHigh, "Link too slow"), (.lowFrameRate, "Video below 10 fps"),
        (.frameStale, "Video too old"), (.noTarget, "Tap a target"), (.lowConfidence, "Target not held well"),
        (.policyBlocked, "Phone is degraded"), (.moveRunning, "A move is running"),
    ]
    var text: String { Self.texts.filter { contains($0.0) }.map(\.1).joined(separator: ", ") }
}

enum AssistEndReason: Equatable, Sendable {
    case pilot                                  // Disengage button
    case pilotOverride                          // sticks, gamepad, or OPEN_PALM
    case targetLost
    case policy(String)                         // a DegradePolicy rule, by name
    case droneCancelled(Reason)                 // telemetry left state 5 first
    case refused(value: Int32)                  // SET_MODE(ASSISTED) answered ERR_STATE. value holds the bits of 3.1.5.
    case commandFailed(CommandError)
}

enum AssistPhase: Equatable, Sendable {
    case off
    case preRoll                                // planner setpoints are flowing, SET_MODE(ASSISTED) not sent yet
    case requested                              // SET_MODE(ASSISTED) sent, waiting for state 5
    case engaged
    case ended(AssistEndReason)                 // shown for 3000 ms, then off

    var isActive: Bool {
        switch self {
        case .preRoll, .requested, .engaged: return true
        case .off, .ended: return false
        }
    }
}

struct AssistContext: Equatable, Sendable {    // gathered on the main actor when the pilot presses Engage
    var session: SessionInfo?; var telemetry: TelemetrySample?; var telemetryAgeMs: Double?
    var smoothedRttMs: Double?; var videoFpsX10: Int; var lastFrameAgeMs: Double?; var engageAllowedByPolicy: Bool
}

/// The engagement sequence of 6.6. Planner state sits under one lock: observations step it on tg.vision.track, and
/// requests from the main actor take the same lock briefly.
final class AssistControlSource: ControlSource, @unchecked Sendable {
    static let preRollMs = 200, endedShowMs = 3000

    let kind: SetpointSource = .assistPlanner
    let phases: AsyncStream<AssistPhase>
    let outputs: AsyncStream<PlannerOutput>
    private let phasesOut: AsyncStream<AssistPhase>.Continuation
    private let outputsOut: AsyncStream<PlannerOutput>.Continuation
    private let link: DroneLink
    private let coordinator: ControlCoordinator

    private struct State: Sendable {
        var planner: AssistPlanner
        var phase: AssistPhase = .off
        var preRollSinceNs: UInt64?
        var lastObservation: TrackObservation?
        var lastTelemetry: TelemetrySample?
        var hasCamera = false
        var hasAttitude25Hz = false
        var modeAckOK = false
        var endedAtNs: UInt64?
    }
    private let state: OSAllocatedUnfairLock<State>

    init(link: DroneLink, coordinator: ControlCoordinator, config: PlannerConfig = PlannerConfig()) {
        self.link = link
        self.coordinator = coordinator
        state = OSAllocatedUnfairLock(initialState: State(planner: AssistPlanner(config: config)))
        (phases, phasesOut) = AsyncStream.makeStream(of: AssistPhase.self, bufferingPolicy: .bufferingNewest(4))
        (outputs, outputsOut) = AsyncStream.makeStream(of: PlannerOutput.self, bufferingPolicy: .bufferingNewest(1))
    }

    /// A session with capability CAMERA.
    var isAvailable: Bool { state.withLock { $0.hasCamera } }

    func start() {}
    func stop() { disengage(.pilot) }

    func sessionChanged(_ s: SessionInfo?) {
        state.withLock { st in
            st.hasCamera = s?.capabilities.contains(.camera) ?? false
            st.hasAttitude25Hz = s?.capabilities.contains(.attitude25Hz) ?? false
        }
    }

    // MARK: Inputs

    /// ObjectTracker.onObservation. Runs AssistPlanner.step, then coordinator.setAssist.
    func observe(_ o: TrackObservation) {
        let now = MonotonicClock.nowNs()
        let rtt = link.smoothedRttMs()
        let (output, sendMode) = state.withLock { st -> (PlannerOutput?, Bool) in
            st.lastObservation = o
            guard st.phase.isActive, st.planner.isEngaged else { return (nil, false) }
            let out = st.planner.step(PlannerInputs(observation: o, hasAttitude25Hz: st.hasAttitude25Hz,
                                                    smoothedRttMs: rtt, nowNs: now))
            var send = false
            if st.phase == .preRoll {
                if !out.trackValid { st.preRollSinceNs = nil }
                else if st.preRollSinceNs == nil { st.preRollSinceNs = now }
                if let since = st.preRollSinceNs, elapsedMs(since, now) >= Double(Self.preRollMs) {
                    st.phase = .requested
                    send = true
                }
            }
            return (out, send)
        }
        guard let output else { return }
        coordinator.setAssist(output.intent)
        outputsOut.yield(output)
        if sendMode {
            phasesOut.yield(.requested)
            requestAssistedMode()
        }
    }

    /// ObjectTracker.onLost.
    func trackLost() {
        let active = state.withLock { $0.phase.isActive }
        if active { disengage(.targetLost) }
    }

    func noteTelemetry(_ s: TelemetrySample) {
        let confirm = state.withLock { st -> Bool in
            st.planner.noteTelemetry(s)
            st.lastTelemetry = s
            guard st.phase == .requested, st.modeAckOK, s.state == .assistedTracking else { return false }
            st.phase = .engaged
            return true
        }
        if confirm { phasesOut.yield(.engaged) }
        expireEnded()
    }

    // MARK: Engagement

    func blockers(_ c: AssistContext) -> EngageBlockers {
        var b: EngageBlockers = []
        let st = state.withLock { ($0.lastObservation, $0.planner.isMoveRunning) }
        guard c.session != nil else { return [.noSession] }
        if c.telemetry?.state != .manualFlight { b.insert(.notManualFlight) }
        if !(c.telemetry?.statusFlags.contains(.hoverValid) ?? false) { b.insert(.hoverNotValid) }
        if (c.telemetryAgeMs ?? .infinity) >= 200 { b.insert(.telemetryStale) }
        if (c.smoothedRttMs ?? .infinity) > 120 { b.insert(.rttHigh) }
        if c.videoFpsX10 < 100 { b.insert(.lowFrameRate) }
        if (c.lastFrameAgeMs ?? .infinity) > 200 { b.insert(.frameStale) }
        if let o = st.0 {
            if elapsedMs(o.producedAtNs, MonotonicClock.nowNs()) > Double(Timing.trackAgeMax) { b.insert(.noTarget) }
            else if o.confidence < 0.5 { b.insert(.lowConfidence) }
        } else {
            b.insert(.noTarget)
        }
        if !c.engageAllowedByPolicy { b.insert(.policyBlocked) }
        if st.1 { b.insert(.moveRunning) }
        return b
    }

    /// An empty set means pre-roll has started.
    func engage(_ c: AssistContext) -> EngageBlockers {
        let b = blockers(c)
        guard b.isEmpty else { return b }
        let now = MonotonicClock.nowNs()
        let started = state.withLock { st -> Bool in
            guard !st.phase.isActive, let first = st.lastObservation else { return false }
            st.planner.engage(first: first, nowNs: now)
            st.phase = .preRoll
            st.preRollSinceNs = nil
            st.modeAckOK = false
            st.endedAtNs = nil
            return true
        }
        guard started else { return [.noTarget] }
        coordinator.setAssistEngaged(true)
        phasesOut.yield(.preRoll)
        return []
    }

    /// Settings: the Orbit rate and roll limit.
    func setOrbitSettings(omegaStarDps: Double, thetaOrbitDeg: Double) {
        state.withLock { $0.planner.setOrbitSettings(omegaStarDps: omegaStarDps, thetaOrbitDeg: thetaOrbitDeg) }
    }

    func request(_ r: AssistRequest) -> Bool {
        let now = MonotonicClock.nowNs()
        return state.withLock { $0.planner.request(r, nowNs: now) }
    }

    /// Any AssistEndReason: setAssistEngaged(false), AssistPlanner.disengage(), and SET_MODE(MANUAL) if telemetry
    /// still shows state 5.
    func disengage(_ reason: AssistEndReason) {
        let (wasActive, inState5) = state.withLock { st -> (Bool, Bool) in
            let active = st.phase.isActive
            guard active else { return (false, false) }
            st.planner.disengage()
            st.phase = .ended(reason)
            st.endedAtNs = MonotonicClock.nowNs()
            st.modeAckOK = false
            return (true, st.lastTelemetry?.state == .assistedTracking)
        }
        guard wasActive else { return }
        coordinator.setAssistEngaged(false)
        coordinator.setAssist(nil)
        phasesOut.yield(.ended(reason))
        if inState5 {
            let link = self.link
            Task { _ = try? await link.send(.setMode, arg0: 0) }
        }
    }

    // MARK: Private

    private func requestAssistedMode() {
        let link = self.link
        Task { [weak self] in
            do {
                let ack = try await link.send(.setMode, arg0: 1)
                guard let self else { return }
                switch ack.result {
                case .ok:
                    let confirm = self.state.withLock { st -> Bool in
                        st.modeAckOK = true
                        guard st.phase == .requested, st.lastTelemetry?.state == .assistedTracking else { return false }
                        st.phase = .engaged
                        return true
                    }
                    if confirm { self.phasesOut.yield(.engaged) }
                case .errState:
                    self.disengage(.refused(value: ack.value))
                default:
                    self.disengage(.refused(value: ack.value))
                }
            } catch let e as CommandError {
                self?.disengage(.commandFailed(e))
            } catch {}
        }
    }

    private func expireEnded() {
        let off = state.withLock { st -> Bool in
            guard case .ended = st.phase, let at = st.endedAtNs,
                  elapsedMs(at, MonotonicClock.nowNs()) >= Double(Self.endedShowMs) else { return false }
            st.phase = .off
            st.endedAtNs = nil
            return true
        }
        if off { phasesOut.yield(.off) }
    }
}
