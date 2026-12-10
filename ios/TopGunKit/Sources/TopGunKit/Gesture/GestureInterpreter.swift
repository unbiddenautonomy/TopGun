import Foundation

public enum GestureAction: Equatable, Sendable {
    case holdBegan, holdEnded                  // OPEN_PALM in states 4 and 5
    case windowOpened, windowClosed
    case landCancelled
    case land
    case nudgeCyStar(steps: Int)               // +1 or -1
    case relocate(dir: Int, angleDeg: Double)  // +1 or -1, 30
    case yawNudge(rateDps: Double, durationMs: Int)       // plus or minus 30, 700
    case toggleRecording
}

public struct InterpreterInputs: Sendable {
    public var nowNs: UInt64
    public var active: GestureClass; public var activeSinceNs: UInt64?
    public var camera: GestureCamera
    public var flightState: FlightState?
    public var enabled: Bool                   // HUD switch, off at every launch
    public var suppressedByTouch: Bool         // ArbiterOutput.gesturesSuppressed
    public var linkHealthy: Bool               // smoothed round-trip time <= 350 ms and telemetry age <= 300 ms
    public var policyAllows: Bool              // DegradeDecision.gesturesAllowed, or droneFeedGesturesAllowed for the drone feed
    public var moveRunning: Bool               // AssistPlanner.isMoveRunning

    public init(nowNs: UInt64, active: GestureClass, activeSinceNs: UInt64?, camera: GestureCamera = .front,
                flightState: FlightState?, enabled: Bool = true, suppressedByTouch: Bool = false,
                linkHealthy: Bool = true, policyAllows: Bool = true, moveRunning: Bool = false) {
        self.nowNs = nowNs; self.active = active; self.activeSinceNs = activeSinceNs; self.camera = camera
        self.flightState = flightState; self.enabled = enabled; self.suppressedByTouch = suppressedByTouch
        self.linkHealthy = linkHealthy; self.policyAllows = policyAllows; self.moveRunning = moveRunning
    }
}

/// Turns the debounced class into bounded actions (4.8, 6.7 steps 1 to 7).
public struct GestureInterpreter: Sendable {
    public struct Output: Equatable, Sendable {
        public var actions: [GestureAction]    // edge actions of this step, in order
        public var holding: Bool               // the OPEN_PALM hold is active now
        public var yawNudgeDps: Double?        // non-nil while a yaw nudge is running
        public var windowOpen: Bool; public var windowRemainingMs: Int
        public var landProgress: Double?       // 0...1 while FIST is held inside the window
        public init(actions: [GestureAction] = [], holding: Bool = false, yawNudgeDps: Double? = nil,
                    windowOpen: Bool = false, windowRemainingMs: Int = 0, landProgress: Double? = nil) {
            self.actions = actions; self.holding = holding; self.yawNudgeDps = yawNudgeDps
            self.windowOpen = windowOpen; self.windowRemainingMs = windowRemainingMs; self.landProgress = landProgress
        }
    }

    public static let windowOpenHoldMs = 800, windowMs = 5000, landHoldMs = 1500
    public static let refractoryMs = 1000, victoryRefractoryMs = 2000
    public static let yawNudgeDps = 30.0, yawNudgeMs = 700, relocateAngleDeg = 30.0

    private var holding = false
    private var windowUntilNs: UInt64?
    private var windowOpenedForThisPalm = false
    private var lastAcceptedNs: UInt64?
    private var firedNotReleased: Set<GestureClass> = []
    private var previousActive: GestureClass = .none
    private var landStartNs: UInt64?
    private var yawNudgeUntilNs: UInt64?
    private var yawNudgeRate = 0.0

    public init() {}

    public mutating func reset() {
        self = GestureInterpreter()
    }

    public mutating func step(_ i: InterpreterInputs) -> Output {
        let now = i.nowNs
        var actions: [GestureAction] = []
        // A class that is no longer active has been released.
        firedNotReleased = firedNotReleased.filter { $0 == i.active }

        // 1. Gate.
        if !i.enabled || !i.linkHealthy || !i.policyAllows || i.suppressedByTouch {
            if holding { actions.append(.holdEnded) }
            if landStartNs != nil { actions.append(.landCancelled) }
            if windowUntilNs != nil { actions.append(.windowClosed) }
            self = GestureInterpreter()
            // The class still showing must be released before it can act after the gate reopens.
            if i.active != .none && i.active != .openPalm { firedNotReleased.insert(i.active) }
            windowOpenedForThisPalm = i.active == .openPalm
            previousActive = i.active
            return Output(actions: actions)
        }

        let state = i.flightState
        let palm = i.active == .openPalm

        // 2. Hold.
        if palm && (state == .manualFlight || state == .assistedTracking) {
            if !holding {
                holding = true
                actions.append(.holdBegan)
                endYawNudge()
            }
        } else if holding {
            holding = false
            actions.append(.holdEnded)
        }

        // 3. Drone-feed camera: hold only.
        if i.camera == .droneFeed {
            if landStartNs != nil { actions.append(.landCancelled); landStartNs = nil }
            if windowUntilNs != nil { actions.append(.windowClosed); windowUntilNs = nil }
            endYawNudge()
            previousActive = i.active
            return Output(actions: actions, holding: holding)
        }

        // 4. Window.
        if let until = windowUntilNs, now >= until {
            windowUntilNs = nil
            if landStartNs != nil { actions.append(.landCancelled); landStartNs = nil }
            actions.append(.windowClosed)
        }
        if palm {
            if !windowOpenedForThisPalm, let since = i.activeSinceNs,
               elapsedMs(since, now) >= Double(Self.windowOpenHoldMs) {
                windowOpenedForThisPalm = true
                if windowUntilNs == nil { actions.append(.windowOpened) }
                windowUntilNs = now &+ msToNs(Self.windowMs)
            }
        } else {
            windowOpenedForThisPalm = false
        }
        let windowOpen = windowUntilNs != nil

        // 5. Commands on an activation edge inside the window.
        let edge = i.active != previousActive && i.active != .none && i.active != .openPalm && i.active != .fist
        if edge && windowOpen && !firedNotReleased.contains(i.active), let action = lookup(i.active, i) {
            if refractoryOver(now, i.active) {
                accept(i.active, now)
                actions.append(action)
                if case .yawNudge(let rate, let ms) = action {
                    yawNudgeRate = rate
                    yawNudgeUntilNs = now &+ msToNs(ms)
                }
            }
        }

        // 6. Land.
        var landProgress: Double?
        let landStates: [FlightState] = [.armedIdle, .manualFlight, .assistedTracking, .failsafeHoldOrDescend]
        let landState = state.map { landStates.contains($0) } ?? false
        if i.active == .fist && windowUntilNs != nil && landState && !firedNotReleased.contains(.fist) {
            let start = landStartNs ?? now
            landStartNs = start
            let p = min(1, elapsedMs(start, now) / Double(Self.landHoldMs))
            landProgress = p
            if p >= 1 && refractoryOver(now, .fist) {
                accept(.fist, now)
                actions.append(.land)
                landStartNs = nil
                landProgress = nil
            }
        } else if landStartNs != nil {
            landStartNs = nil
            actions.append(.landCancelled)
        }

        // 7. Yaw nudge.
        if let until = yawNudgeUntilNs, now >= until || state != .manualFlight { endYawNudge() }

        previousActive = i.active
        let remaining = windowUntilNs.map { Int(max(0, elapsedMs(now, $0)).rounded(.up)) } ?? 0
        return Output(actions: actions, holding: holding, yawNudgeDps: yawNudgeUntilNs != nil ? yawNudgeRate : nil,
                      windowOpen: windowUntilNs != nil, windowRemainingMs: remaining, landProgress: landProgress)
    }

    /// The table of 4.8 for the current state. nil: the class does nothing here.
    private func lookup(_ c: GestureClass, _ i: InterpreterInputs) -> GestureAction? {
        let s = i.flightState
        switch c {
        case .pointUp: return s == .assistedTracking ? .nudgeCyStar(steps: 1) : nil
        case .pointDown: return s == .assistedTracking ? .nudgeCyStar(steps: -1) : nil
        case .thumbLeft, .thumbRight:
            let dir = c == .thumbLeft ? 1 : -1
            if s == .assistedTracking {
                return i.moveRunning ? nil : .relocate(dir: dir, angleDeg: Self.relocateAngleDeg)
            }
            if s == .manualFlight {
                return .yawNudge(rateDps: Double(dir) * Self.yawNudgeDps, durationMs: Self.yawNudgeMs)
            }
            return nil
        case .victory: return .toggleRecording
        case .none, .openPalm, .fist: return nil
        }
    }

    private func refractoryOver(_ now: UInt64, _ c: GestureClass) -> Bool {
        guard let last = lastAcceptedNs else { return true }
        let need = c == .victory ? Self.victoryRefractoryMs : Self.refractoryMs
        return elapsedMs(last, now) >= Double(need)
    }

    /// An accepted command restarts the window.
    private mutating func accept(_ c: GestureClass, _ now: UInt64) {
        lastAcceptedNs = now
        firedNotReleased.insert(c)
        windowUntilNs = now &+ msToNs(Self.windowMs)
    }

    private mutating func endYawNudge() {
        yawNudgeUntilNs = nil
        yawNudgeRate = 0
    }
}
