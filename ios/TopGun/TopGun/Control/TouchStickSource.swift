import Foundation
import TopGunKit

/// The two on-screen sticks (4.6). Lifting a finger sends 0, 0, false for that stick.
@MainActor final class TouchStickSource: ObservableObject, ControlSource {
    @Published private(set) var input: StickInput = .centred
    @Published var settings: StickSettings {
        didSet { onSettingsChange?(settings) }
    }
    nonisolated let kind: SetpointSource = .touch
    nonisolated var isAvailable: Bool { true }
    var onSettingsChange: ((StickSettings) -> Void)?
    private let coordinator: ControlCoordinator
    private var started = false

    init(coordinator: ControlCoordinator) {
        self.coordinator = coordinator
        settings = StickSettings()
    }

    nonisolated func start() { Task { @MainActor in self.started = true } }
    nonisolated func stop() { Task { @MainActor in self.started = false; self.releaseAll() } }

    func leftChanged(x: Double, y: Double, touched: Bool) {
        input.leftX = touched ? x : 0
        input.leftY = touched ? y : 0
        input.leftTouched = touched
        push()
    }

    func rightChanged(x: Double, y: Double, touched: Bool) {
        input.rightX = touched ? x : 0
        input.rightY = touched ? y : 0
        input.rightTouched = touched
        push()
    }

    /// Scene inactive, HUD hidden, or link lost.
    func releaseAll() {
        input = .centred
        push()
    }

    /// leftTouched and leftY <= -0.95. Gates the Arm slider and the Disarm button.
    var leftFullyDown: Bool { input.leftTouched && input.leftY <= -0.95 }

    private func push() { coordinator.setTouch(input, atNs: MonotonicClock.nowNs()) }
}
