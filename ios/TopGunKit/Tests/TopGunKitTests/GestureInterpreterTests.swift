import XCTest
@testable import TopGunKit

private func ms(_ v: Int) -> UInt64 { UInt64(v) * 1_000_000 }

final class GestureDebouncerTests: XCTestCase {
    func testActivatesAt12Of15() {
        var d = GestureDebouncer()
        for k in 0..<11 { XCTAssertEqual(d.push(.openPalm, atNs: ms(k * 33)), GestureClass.none) }
        XCTAssertEqual(d.push(.openPalm, atNs: ms(11 * 33)), .openPalm)
        XCTAssertEqual(d.activeSinceNs, ms(11 * 33))
    }

    func testReleasesBelow6Of15() {
        var d = GestureDebouncer()
        for k in 0..<15 { _ = d.push(.openPalm, atNs: ms(k * 33)) }
        for k in 15..<24 { XCTAssertEqual(d.push(.none, atNs: ms(k * 33)), .openPalm, "6 of 15 still holds") }
        XCTAssertEqual(d.push(.none, atNs: ms(24 * 33)), GestureClass.none)
        XCTAssertNil(d.activeSinceNs)
    }

    func testOneClassAtATime() {
        var d = GestureDebouncer()
        for k in 0..<15 { _ = d.push(.openPalm, atNs: ms(k * 33)) }
        for k in 15..<24 { XCTAssertEqual(d.push(.fist, atNs: ms(k * 33)), .openPalm) }
        // Palm drops to 5 of 15, is released, and fist (10 of 15) is still short of 12.
        XCTAssertEqual(d.push(.fist, atNs: ms(24 * 33)), GestureClass.none)
        XCTAssertEqual(d.push(.fist, atNs: ms(25 * 33)), GestureClass.none)
        XCTAssertEqual(d.push(.fist, atNs: ms(26 * 33)), .fist)
    }

    func testSilenceReleases() {
        var d = GestureDebouncer()
        for k in 0..<15 { _ = d.push(.openPalm, atNs: ms(k * 33)) }
        let last = 14 * 33
        XCTAssertEqual(d.tick(nowNs: ms(last + 299)), .openPalm)
        XCTAssertEqual(d.tick(nowNs: ms(last + 300)), GestureClass.none)
        XCTAssertEqual(d.push(.openPalm, atNs: ms(last + 310)), GestureClass.none, "the window was emptied")
    }

    func testOldFramesLeaveTheWindow() {
        var d = GestureDebouncer()
        for k in 0..<11 { _ = d.push(.openPalm, atNs: ms(k)) }
        XCTAssertEqual(d.push(.openPalm, atNs: ms(1100)), GestureClass.none)
    }
}

final class GestureInterpreterTests: XCTestCase {
    private var g = GestureInterpreter()

    override func setUp() { g = GestureInterpreter() }

    @discardableResult
    private func step(_ t: Int, _ c: GestureClass, since: Int? = nil, state: FlightState? = .manualFlight,
                      camera: GestureCamera = .front, suppressed: Bool = false, moveRunning: Bool = false,
                      enabled: Bool = true) -> GestureInterpreter.Output {
        g.step(InterpreterInputs(nowNs: ms(t), active: c, activeSinceNs: c == .none ? nil : ms(since ?? t), camera: camera,
                                 flightState: state, enabled: enabled, suppressedByTouch: suppressed, linkHealthy: true,
                                 policyAllows: true, moveRunning: moveRunning))
    }

    /// Palm from t0 for 800 ms opens the window. Returns with the palm released.
    private func openWindow(at t0: Int = 0, state: FlightState = .manualFlight) {
        step(t0, .openPalm, since: t0, state: state)
        let out = step(t0 + 800, .openPalm, since: t0, state: state)
        XCTAssertTrue(out.actions.contains(.windowOpened))
        step(t0 + 850, .none, state: state)
    }

    func testHoldInFlightOnly() {
        XCTAssertEqual(step(0, .openPalm, state: .manualFlight).actions, [.holdBegan])
        XCTAssertTrue(step(33, .openPalm, since: 0).holding)
        XCTAssertEqual(step(66, .none).actions, [.holdEnded])
        setUp()
        let ground = step(0, .openPalm, state: .armedIdle)
        XCTAssertFalse(ground.holding)
        XCTAssertTrue(ground.actions.isEmpty)
    }

    func testWindowOpensAt800msAndCloses() {
        step(0, .openPalm, since: 0)
        XCTAssertFalse(step(799, .openPalm, since: 0).windowOpen)
        let opened = step(800, .openPalm, since: 0)
        XCTAssertTrue(opened.windowOpen)
        XCTAssertEqual(opened.windowRemainingMs, 5000)
        XCTAssertTrue(step(5799, .none).windowOpen)
        XCTAssertEqual(step(5800, .none).actions, [.windowClosed])
    }

    func testCommandsNeedTheWindow() {
        XCTAssertTrue(step(0, .pointUp, state: .assistedTracking).actions.isEmpty)
        setUp()
        openWindow(state: .assistedTracking)
        XCTAssertEqual(step(900, .pointUp, state: .assistedTracking).actions, [.nudgeCyStar(steps: 1)])
    }

    func testStateTable() {
        openWindow()
        XCTAssertTrue(step(900, .pointUp).actions.isEmpty, "POINT_UP acts only in state 5")
        step(950, .none)
        let nudge = step(1000, .thumbLeft)
        XCTAssertEqual(nudge.actions, [.yawNudge(rateDps: 30, durationMs: 700)])
        XCTAssertEqual(nudge.yawNudgeDps, 30)
        XCTAssertEqual(step(1699, .thumbLeft, since: 1000).yawNudgeDps, 30)
        XCTAssertNil(step(1700, .thumbLeft, since: 1000).yawNudgeDps)
    }

    func testRelocateDroppedWhileAMoveRuns() {
        openWindow(state: .assistedTracking)
        XCTAssertTrue(step(900, .thumbRight, state: .assistedTracking, moveRunning: true).actions.isEmpty)
        step(950, .none, state: .assistedTracking)
        XCTAssertEqual(step(1000, .thumbRight, state: .assistedTracking).actions, [.relocate(dir: -1, angleDeg: 30)])
    }

    func testRefractoryAndRelease() {
        openWindow(state: .assistedTracking)
        XCTAssertEqual(step(900, .pointUp, state: .assistedTracking).actions, [.nudgeCyStar(steps: 1)])
        XCTAssertTrue(step(1000, .pointUp, since: 900, state: .assistedTracking).actions.isEmpty, "no repeat while held")
        step(1100, .none, state: .assistedTracking)
        XCTAssertTrue(step(1200, .pointDown, state: .assistedTracking).actions.isEmpty, "inside 1000 ms")
        step(1300, .none, state: .assistedTracking)
        XCTAssertEqual(step(1900, .pointDown, state: .assistedTracking).actions, [.nudgeCyStar(steps: -1)])
    }

    func testVictoryRefractory() {
        openWindow()
        XCTAssertEqual(step(900, .victory).actions, [.toggleRecording])
        step(1000, .none)
        XCTAssertTrue(step(2500, .victory).actions.isEmpty, "2000 ms for VICTORY")
        step(2600, .none)
        XCTAssertEqual(step(2900, .victory).actions, [.toggleRecording])
    }

    func testLandAfter1500ms() {
        openWindow()
        let start = step(900, .fist)
        XCTAssertEqual(start.landProgress ?? -1, 0, accuracy: 1e-9)
        XCTAssertEqual(step(1650, .fist, since: 900).landProgress ?? -1, 0.5, accuracy: 1e-9)
        let done = step(2400, .fist, since: 900)
        XCTAssertEqual(done.actions, [.land])
        XCTAssertNil(done.landProgress)
        XCTAssertTrue(step(2500, .fist, since: 900).actions.isEmpty, "one command per activation")
    }

    func testOpeningTheHandCancelsLand() {
        openWindow()
        step(900, .fist)
        XCTAssertEqual(step(1500, .none).actions, [.landCancelled])
    }

    func testLandNotInDisarmedState() {
        openWindow(state: .disarmedSafe)
        XCTAssertNil(step(900, .fist, state: .disarmedSafe).landProgress)
    }

    func testGateResetsEverything() {
        step(0, .openPalm, since: 0)
        step(800, .openPalm, since: 0)
        let out = step(850, .openPalm, since: 0, suppressed: true)
        XCTAssertEqual(out.actions, [.holdEnded, .windowClosed])
        XCTAssertFalse(out.windowOpen)
        XCTAssertFalse(out.holding)
    }

    func testDroneFeedIsHoldOnly() {
        XCTAssertEqual(step(0, .openPalm, since: 0, camera: .droneFeed).actions, [.holdBegan])
        let later = step(900, .openPalm, since: 0, camera: .droneFeed)
        XCTAssertFalse(later.windowOpen)
        XCTAssertTrue(later.holding)
    }

    func testHoldEndsAYawNudge() {
        openWindow()
        XCTAssertNotNil(step(900, .thumbLeft).yawNudgeDps)
        step(950, .none)
        let held = step(1000, .openPalm)
        XCTAssertEqual(held.actions, [.holdBegan])
        XCTAssertNil(held.yawNudgeDps)
    }
}
