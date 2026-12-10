import XCTest
@testable import TopGunKit

private func ms(_ v: Int) -> UInt64 { UInt64(v) * 1_000_000 }

final class SafetyGovernorTests: XCTestCase {
    private let limits = DroneLimits(tiltMaxManualDeg: 20, tiltMaxAssistDeg: 8, yawRateMaxManualDps: 150,
                                     yawRateMaxAssistDps: 45, thrRelUp: 0.2, thrRelDown: 0.1)
    private func context(state: FlightState? = .manualFlight, gestures: Bool = false, scene: Bool = true,
                         limits: DroneLimits? = nil) -> ControlContext {
        ControlContext(linkConnected: true, limits: limits ?? self.limits, flightState: state, sceneActive: scene,
                       gesturesEnabled: gestures, stickSettings: StickSettings())
    }
    private func govern(_ g: inout SafetyGovernor, _ i: ControlIntent, at t: UInt64, ctx: ControlContext? = nil,
                        lastTouch: UInt64? = nil, gamepad: Bool = false) -> GovernorOutput {
        g.govern(GovernorInputs(nowNs: t, intent: i, context: ctx ?? context(), lastStickTouchNs: lastTouch,
                                gamepadActive: gamepad))
    }

    func testSanitiseReplacesWithHold() {
        var g = SafetyGovernor()
        let bad = ControlIntent(rollDeg: .nan, source: .touch, pilotPresent: true, producedAtNs: 0)
        let out = govern(&g, bad, at: 0)
        XCTAssertTrue(out.sanitised)
        XCTAssertEqual(out.message.rollCmd, 0)
        XCTAssertTrue(out.message.flags.contains(.holdRequest))
        XCTAssertFalse(out.message.flags.contains(.pilotPresent))
        XCTAssertEqual(out.message.source, .touch)
    }

    func testManualClampAndScale() {
        var g = SafetyGovernor()
        let i = ControlIntent(rollDeg: 30, pitchDeg: -12.125, yawRateDps: -200, throttle: 1.5, source: .touch,
                              pilotPresent: true, producedAtNs: 0)
        let out = govern(&g, i, at: 0)
        XCTAssertTrue(out.clamped)
        XCTAssertEqual(out.message.rollCmd, 1500, "min(15 app, 20 drone) degrees")
        XCTAssertEqual(out.message.pitchCmd, -1213, "round half away from zero")
        XCTAssertEqual(out.message.yawRateCmd, -900)
        XCTAssertEqual(out.message.throttleCmd, 10000)
        XCTAssertEqual(out.message.flags, [.thrRelative, .pilotPresent])
        XCTAssertEqual(out.message.trackAgeMs, 0xFFFF)
        XCTAssertEqual(out.message.trackQuality, 0)
        XCTAssertEqual(out.message.assistSubmode, AssistSubmode.none)
    }

    func testAssistClampAndTrackFields() {
        var g = SafetyGovernor()
        let i = ControlIntent(rollDeg: -9, pitchDeg: 7, yawRateDps: 44, throttle: -0.8, source: .assistPlanner,
                              track: TrackStamp(valid: true, ageAtProductionMs: 120.4, confidence: 0.5),
                              assistSubmode: .orbit, producedAtNs: ms(1000))
        let out = govern(&g, i, at: ms(1030))
        XCTAssertEqual(out.message.rollCmd, -600)
        XCTAssertEqual(out.message.pitchCmd, 600)
        XCTAssertEqual(out.message.yawRateCmd, 400)
        XCTAssertEqual(out.message.throttleCmd, -5000)
        XCTAssertEqual(out.message.trackAgeMs, 150)
        XCTAssertEqual(out.message.trackQuality, 128)
        XCTAssertEqual(out.message.assistSubmode, .orbit)
        XCTAssertTrue(out.message.flags.contains(.trackValid))
    }

    func testTrackValidWithheldWhenOld() {
        var g = SafetyGovernor()
        let i = ControlIntent(source: .assistPlanner, track: TrackStamp(valid: true, ageAtProductionMs: 200, confidence: 1),
                              assistSubmode: .follow, producedAtNs: ms(0))
        let out = govern(&g, i, at: ms(51))
        XCTAssertEqual(out.message.trackAgeMs, 251)
        XCTAssertFalse(out.message.flags.contains(.trackValid))
        let invalid = ControlIntent(source: .assistPlanner, track: TrackStamp(valid: false, ageAtProductionMs: 10, confidence: 0.2),
                                    producedAtNs: ms(0))
        XCTAssertFalse(govern(&g, invalid, at: ms(0)).message.flags.contains(.trackValid))
    }

    func testGestureClamp() {
        var g = SafetyGovernor()
        let i = ControlIntent(rollDeg: 3, pitchDeg: 3, yawRateDps: 45, throttle: 0.2, source: .gesture, producedAtNs: 0)
        let out = govern(&g, i, at: 0)
        XCTAssertEqual(out.message.rollCmd, 0)
        XCTAssertEqual(out.message.pitchCmd, 0)
        XCTAssertEqual(out.message.throttleCmd, 0)
        XCTAssertEqual(out.message.yawRateCmd, 300)
        XCTAssertTrue(out.clamped)
    }

    func testNoLimitsMeansHold() {
        var g = SafetyGovernor()
        var ctx = context()
        ctx.limits = nil
        let out = govern(&g, ControlIntent(rollDeg: 5, source: .touch, pilotPresent: true, producedAtNs: 0), at: 0, ctx: ctx)
        XCTAssertEqual(out.message.rollCmd, 0)
        XCTAssertTrue(out.message.flags.contains(.holdRequest))
    }

    func testSceneInactiveAddsHold() {
        var g = SafetyGovernor()
        let out = govern(&g, .neutral(source: .touch, nowNs: 0), at: 0, ctx: context(scene: false))
        XCTAssertTrue(out.message.flags.contains(.holdRequest))
    }

    func testEstopFlagFor1000ms() {
        var g = SafetyGovernor()
        g.noteEstop(nowNs: ms(100))
        XCTAssertTrue(govern(&g, .neutral(source: .touch, nowNs: 0), at: ms(100)).message.flags.contains(.estop))
        XCTAssertTrue(govern(&g, .neutral(source: .touch, nowNs: 0), at: ms(1099)).message.flags.contains(.estop))
        XCTAssertFalse(govern(&g, .neutral(source: .touch, nowNs: 0), at: ms(1100)).message.flags.contains(.estop))
    }

    func testHandsFreeGuardFiresOnceAndRearms() {
        var g = SafetyGovernor()
        let ctx = context(gestures: true)
        let n = ControlIntent.neutral(source: .touch, nowNs: 0)
        XCTAssertFalse(govern(&g, n, at: ms(0), ctx: ctx, lastTouch: ms(0)).handsFreeLand)
        XCTAssertFalse(govern(&g, n, at: ms(4999), ctx: ctx, lastTouch: ms(0)).handsFreeLand)
        XCTAssertTrue(govern(&g, n, at: ms(5000), ctx: ctx, lastTouch: ms(0)).handsFreeLand)
        XCTAssertFalse(govern(&g, n, at: ms(6000), ctx: ctx, lastTouch: ms(0)).handsFreeLand, "raised once")
        // A touch re-arms it.
        XCTAssertFalse(govern(&g, n, at: ms(7000), ctx: ctx, lastTouch: ms(7000)).handsFreeLand)
        XCTAssertTrue(govern(&g, n, at: ms(12_000), ctx: ctx, lastTouch: ms(7000)).handsFreeLand)
    }

    func testHandsFreeGuardNeedsAllConditions() {
        var g = SafetyGovernor()
        let n = ControlIntent.neutral(source: .touch, nowNs: 0)
        XCTAssertFalse(govern(&g, n, at: ms(9000), ctx: context(gestures: false), lastTouch: 0).handsFreeLand)
        g.reset()
        XCTAssertFalse(govern(&g, n, at: ms(9000), ctx: context(state: .assistedTracking, gestures: true), lastTouch: 0)
            .handsFreeLand)
        g.reset()
        _ = govern(&g, n, at: ms(0), ctx: context(gestures: true), lastTouch: 0, gamepad: true)
        XCTAssertFalse(govern(&g, n, at: ms(9000), ctx: context(gestures: true), lastTouch: 0, gamepad: true).handsFreeLand)
    }

    func testWireSaturates() {
        XCTAssertEqual(SafetyGovernor.wire(1e9), Int16.max)
        XCTAssertEqual(SafetyGovernor.wire(-1e9), Int16.min)
        XCTAssertEqual(SafetyGovernor.wire(2.5), 3)
        XCTAssertEqual(SafetyGovernor.wire(-2.5), -3)
    }
}
