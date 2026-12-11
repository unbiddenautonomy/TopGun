import Foundation
import GameController
import os
import TopGunKit

enum GamepadEvent: Equatable, Sendable { case connected(name: String), disconnected, landPressed, estopHeld }

/// The phone-side gamepad hook (6.5). Version 1 ships with it dark: `featureEnabled` is false, so `isAvailable` is
/// false and nothing is observed. Arming stays on the on-screen slider; the gamepad cannot arm.
final class GameControllerSource: ControlSource, @unchecked Sendable {
    static let featureEnabled = false          // compile-time switch

    let kind: SetpointSource = .gamepad
    let events: AsyncStream<GamepadEvent>
    private let eventsOut: AsyncStream<GamepadEvent>.Continuation
    private let coordinator: ControlCoordinator
    private let settings = OSAllocatedUnfairLock(initialState: StickSettings())
    private let estopPressedAtNs = OSAllocatedUnfairLock<UInt64?>(initialState: nil)
    private var observers: [NSObjectProtocol] = []

    init(coordinator: ControlCoordinator, settings: StickSettings) {
        self.coordinator = coordinator
        self.settings.withLock { $0 = settings }
        (events, eventsOut) = AsyncStream.makeStream(of: GamepadEvent.self, bufferingPolicy: .bufferingNewest(8))
    }

    var isAvailable: Bool { Self.featureEnabled && GCController.current?.extendedGamepad != nil }

    func setSettings(_ s: StickSettings) { settings.withLock { $0 = s } }

    func start() {
        guard Self.featureEnabled else { return }
        let nc = NotificationCenter.default
        observers.append(nc.addObserver(forName: .GCControllerDidConnect, object: nil, queue: .main) { [weak self] n in
            guard let self, let c = n.object as? GCController else { return }
            self.install(c)
            self.eventsOut.yield(.connected(name: c.vendorName ?? "Controller"))
        })
        observers.append(nc.addObserver(forName: .GCControllerDidDisconnect, object: nil, queue: .main) { [weak self] _ in
            guard let self else { return }
            // The intent becomes nil at once, so the arbiter falls to priority 6.
            self.coordinator.setGamepad(nil, active: false)
            self.eventsOut.yield(.disconnected)
        })
        if let c = GCController.current { install(c) }
    }

    func stop() {
        observers.forEach { NotificationCenter.default.removeObserver($0) }
        observers.removeAll()
        coordinator.setGamepad(nil, active: false)
    }

    private func install(_ controller: GCController) {
        guard let pad = controller.extendedGamepad else { return }
        pad.valueChangedHandler = { [weak self] g, _ in self?.changed(g) }
        pad.buttonA.pressedChangedHandler = { [weak self] _, _, pressed in
            if pressed { self?.eventsOut.yield(.landPressed) }
        }
        pad.buttonB.pressedChangedHandler = { [weak self] _, _, pressed in
            guard let self else { return }
            if pressed {
                let at = MonotonicClock.nowNs()
                self.estopPressedAtNs.withLock { $0 = at }
                DispatchQueue.main.asyncAfter(deadline: .now() + .milliseconds(Timing.estopHold)) { [weak self] in
                    guard let self, self.estopPressedAtNs.withLock({ $0 }) == at else { return }
                    self.eventsOut.yield(.estopHeld)
                }
            } else {
                self.estopPressedAtNs.withLock { $0 = nil }
            }
        }
    }

    /// Left stick: throttle and yaw. Right stick: pitch and roll. Shaping as the touch sticks, source GAMEPAD.
    private func changed(_ g: GCExtendedGamepad) {
        let input = StickInput(leftX: Double(g.leftThumbstick.xAxis.value), leftY: Double(g.leftThumbstick.yAxis.value),
                               rightX: Double(g.rightThumbstick.xAxis.value), rightY: Double(g.rightThumbstick.yAxis.value),
                               leftTouched: true, rightTouched: true)
        let s = settings.withLock { $0 }
        let now = MonotonicClock.nowNs()
        let intent = StickShaping.intent(input, settings: s, source: .gamepad, nowNs: now)
        let active = abs(input.leftX) > StickSettings.axisDeadband || abs(input.leftY) > StickSettings.throttleDeadband
            || abs(input.rightX) > StickSettings.axisDeadband || abs(input.rightY) > StickSettings.axisDeadband
        coordinator.setGamepad(intent, active: active)
    }
}
