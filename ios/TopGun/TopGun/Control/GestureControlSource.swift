import Foundation
import os
import TopGunKit

enum GestureDisabledReason: Equatable, Sendable {
    case switchOff, cameraPermission, cameraError(CameraError), touchPriority, linkPoor, policy, noSession
}

struct GestureStatus: Equatable, Sendable {                // for GesturePanelView
    var camera: GestureCamera; var handCount: Int
    var rawClass: GestureClass; var activeClass: GestureClass
    var holding: Bool; var windowOpen: Bool; var windowRemainingMs: Int; var landProgress: Double?
    var disabled: GestureDisabledReason?
}

struct GestureContext: Equatable, Sendable {               // written from the main actor at 10 Hz and on change
    var enabled: Bool; var camera: GestureCamera; var flightState: FlightState?
    var linkHealthy: Bool; var policyAllows: Bool; var moveRunning: Bool; var trackedPersonBox: NormalizedRect?
    var suppressedByTouch = false
    var cameraError: CameraError?
    var cameraPermitted = true

    static let off = GestureContext(enabled: false, camera: .front, flightState: nil, linkHealthy: false,
                                    policyAllows: false, moveRunning: false, trackedPersonBox: nil)
}

/// Classifier, debouncer, and interpreter on tg.vision.hand (6.7). Hold and yaw-nudge outputs become intents for the
/// coordinator. Every other action goes to onAction.
final class GestureControlSource: ControlSource, @unchecked Sendable {
    let kind: SetpointSource = .gesture
    let statuses: AsyncStream<GestureStatus>
    private let statusesOut: AsyncStream<GestureStatus>.Continuation
    private let coordinator: ControlCoordinator
    private let onAction: @Sendable (GestureAction) -> Void
    private let context = OSAllocatedUnfairLock(initialState: GestureContext.off)
    private let running = OSAllocatedUnfairLock(initialState: false)

    // Only on tg.vision.hand.
    private var debouncer = GestureDebouncer()
    private var interpreter = GestureInterpreter()
    private let classifier = ClassifierConfig()
    private var sending = false

    init(coordinator: ControlCoordinator, onAction: @escaping @Sendable (GestureAction) -> Void) {
        self.coordinator = coordinator
        self.onAction = onAction
        (statuses, statusesOut) = AsyncStream.makeStream(of: GestureStatus.self, bufferingPolicy: .bufferingNewest(1))
    }

    /// Camera permission granted and the HUD switch is on.
    var isAvailable: Bool {
        let c = context.withLock { $0 }
        return c.enabled && c.cameraPermitted
    }

    func start() { running.withLock { $0 = true } }

    func stop() {
        running.withLock { $0 = false }
        coordinator.setGesture(nil)
    }

    func setContext(_ c: GestureContext) { context.withLock { $0 = c } }

    /// Classify, debounce, interpret, then handle.
    func process(_ frame: HandFrame) {
        let c = context.withLock { $0 }
        var f = frame
        // Drone feed with a tracked person: the wrist must lie inside the tracked box grown by 20 %.
        if f.camera == .droneFeed, let box = c.trackedPersonBox, let hand = f.hands.first {
            let grown = NormalizedRect(x: box.x - box.width * 0.1, y: box.y - box.height * 0.1,
                                       width: box.width * 1.2, height: box.height * 1.2)
            let wrist = hand[.wrist]
            // Hand points are in image heights; the box x is in image widths. 640 x 480 frames give 4:3.
            if !grown.contains(x: wrist.x * 0.75, y: wrist.y) { f.hands = [] }
        }
        let raw = f.camera == c.camera ? GestureClassifier.classify(f, config: classifier) : .none
        _ = debouncer.push(raw, atNs: f.atNs)
        interpret(c, raw: raw, handCount: f.hands.count, nowNs: f.atNs)
    }

    /// 100 ms timer on tg.vision.hand. Applies the silence rule.
    func idleTick(nowNs: UInt64) {
        _ = debouncer.tick(nowNs: nowNs)
        interpret(context.withLock { $0 }, raw: .none, handCount: 0, nowNs: nowNs)
    }

    private func interpret(_ c: GestureContext, raw: GestureClass, handCount: Int, nowNs: UInt64) {
        let enabled = c.enabled && running.withLock { $0 } && c.cameraError == nil && c.cameraPermitted
        let out = interpreter.step(InterpreterInputs(nowNs: nowNs, active: debouncer.active,
                                                     activeSinceNs: debouncer.activeSinceNs, camera: c.camera,
                                                     flightState: c.flightState, enabled: enabled,
                                                     suppressedByTouch: c.suppressedByTouch, linkHealthy: c.linkHealthy,
                                                     policyAllows: c.policyAllows, moveRunning: c.moveRunning))
        handle(out, nowNs: nowNs)
        let reason: GestureDisabledReason? = {
            if !c.enabled { return .switchOff }
            if !c.cameraPermitted { return .cameraPermission }
            if let e = c.cameraError { return .cameraError(e) }
            if c.flightState == nil { return .noSession }
            if !c.linkHealthy { return .linkPoor }
            if !c.policyAllows { return .policy }
            if c.suppressedByTouch { return .touchPriority }
            return nil
        }()
        statusesOut.yield(GestureStatus(camera: c.camera, handCount: handCount, rawClass: raw, activeClass: debouncer.active,
                                        holding: out.holding, windowOpen: out.windowOpen,
                                        windowRemainingMs: out.windowRemainingMs, landProgress: out.landProgress,
                                        disabled: reason))
    }

    /// Hold and yaw-nudge outputs become intents for the coordinator. Every other action goes to onAction.
    func handle(_ output: GestureInterpreter.Output, nowNs: UInt64) {
        if output.holding {
            coordinator.setGesture(.hold(source: .gesture, nowNs: nowNs))
            sending = true
        } else if let rate = output.yawNudgeDps {
            coordinator.setGesture(ControlIntent(yawRateDps: rate, source: .gesture, producedAtNs: nowNs))
            sending = true
        } else if sending {
            coordinator.setGesture(nil)
            sending = false
        }
        for a in output.actions {
            if case .yawNudge = a { continue }
            onAction(a)
        }
    }
}
