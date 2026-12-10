import XCTest
@testable import TopGunKit

private func ms(_ v: Int) -> UInt64 { UInt64(v) * 1_000_000 }

final class ControlArbiterTests: XCTestCase {
    private func touch(_ roll: Double, at t: UInt64) -> ControlIntent {
        ControlIntent(rollDeg: roll, source: .touch, pilotPresent: true, producedAtNs: t)
    }
    private func planner(at t: UInt64) -> ControlIntent {
        ControlIntent(yawRateDps: 10, source: .assistPlanner,
                      track: TrackStamp(valid: true, ageAtProductionMs: 80, confidence: 0.9), assistSubmode: .follow,
                      producedAtNs: t)
    }
    private func gesture(at t: UInt64) -> ControlIntent { .hold(source: .gesture, nowNs: t) }

    func testPriority1TouchWins() {
        var a = ControlArbiter()
        let t = ms(100)
        let out = a.arbitrate(ArbiterInputs(nowNs: t, touch: touch(5, at: t), touchActive: true,
                                            gamepad: ControlIntent(source: .gamepad, producedAtNs: t), gamepadActive: true,
                                            gesture: gesture(at: t), assist: planner(at: t), assistEngaged: true))
        XCTAssertEqual(out.intent.source, .touch)
        XCTAssertEqual(out.intent.rollDeg, 5)
        XCTAssertTrue(out.intent.pilotPresent)
        XCTAssertTrue(out.gesturesSuppressed)
        XCTAssertTrue(out.pilotOverrodeAssist)
    }

    func testPriority2Gamepad() {
        var a = ControlArbiter()
        let t = ms(100)
        let pad = ControlIntent(pitchDeg: -3, source: .gamepad, producedAtNs: t)
        let out = a.arbitrate(ArbiterInputs(nowNs: t, touch: .neutral(source: .touch, nowNs: t), touchActive: false,
                                            gamepad: pad, gamepadActive: true, gesture: gesture(at: t)))
        XCTAssertEqual(out.intent.source, .gamepad)
        XCTAssertEqual(out.intent.pitchDeg, -3)
        XCTAssertTrue(out.intent.pilotPresent)
        XCTAssertTrue(out.gesturesSuppressed)
        XCTAssertFalse(out.pilotOverrodeAssist, "assist was not engaged")
    }

    func testPriority3GestureAfterTheSuppressionWindow() {
        var a = ControlArbiter()
        _ = a.arbitrate(ArbiterInputs(nowNs: ms(0), touch: touch(1, at: 0), touchActive: true))
        let during = a.arbitrate(ArbiterInputs(nowNs: ms(999), touch: .neutral(source: .touch, nowNs: ms(999)),
                                               touchActive: false, gesture: gesture(at: ms(999))))
        XCTAssertTrue(during.gesturesSuppressed)
        XCTAssertEqual(during.intent, .neutral(source: .touch, nowNs: ms(999)), "priority 6 while suppressed")
        let after = a.arbitrate(ArbiterInputs(nowNs: ms(1000), touch: .neutral(source: .touch, nowNs: ms(1000)),
                                              touchActive: false, gesture: gesture(at: ms(1000))))
        XCTAssertFalse(after.gesturesSuppressed)
        XCTAssertEqual(after.intent.source, .gesture)
        XCTAssertTrue(after.intent.holdRequest)
        XCTAssertFalse(after.intent.pilotPresent)
    }

    func testPriority4FreshPlanner() {
        var a = ControlArbiter()
        let produced = ms(1000)
        let out = a.arbitrate(ArbiterInputs(nowNs: ms(1150), touch: .neutral(source: .touch, nowNs: ms(1150)),
                                            touchActive: false, assist: planner(at: produced), assistEngaged: true))
        XCTAssertEqual(out.intent.source, .assistPlanner)
        XCTAssertEqual(out.intent.yawRateDps, 10)
        XCTAssertNotNil(out.intent.track)
        XCTAssertFalse(out.plannerStale)
    }

    func testPriority5StalePlannerHolds() {
        var a = ControlArbiter()
        let out = a.arbitrate(ArbiterInputs(nowNs: ms(1151), touch: .neutral(source: .touch, nowNs: ms(1151)),
                                            touchActive: false, assist: planner(at: ms(1000)), assistEngaged: true))
        XCTAssertEqual(out.intent, .hold(source: .assistPlanner, nowNs: ms(1151)))
        XCTAssertNil(out.intent.track)
        XCTAssertTrue(out.plannerStale)
        let missing = a.arbitrate(ArbiterInputs(nowNs: ms(1200), touch: .neutral(source: .touch, nowNs: ms(1200)),
                                                touchActive: false, assist: nil, assistEngaged: true))
        XCTAssertTrue(missing.plannerStale)
    }

    func testPriority6Neutral() {
        var a = ControlArbiter()
        let out = a.arbitrate(ArbiterInputs(nowNs: ms(5), touch: touch(9, at: ms(5)), touchActive: false,
                                            gamepad: ControlIntent(rollDeg: 4, source: .gamepad, producedAtNs: ms(5)),
                                            gamepadActive: false, assist: planner(at: ms(5)), assistEngaged: false))
        XCTAssertEqual(out.intent, .neutral(source: .touch, nowNs: ms(5)))
        XCTAssertFalse(out.intent.pilotPresent)
    }

    func testOverrideIsAnEdge() {
        var a = ControlArbiter()
        let first = a.arbitrate(ArbiterInputs(nowNs: ms(0), touch: touch(1, at: 0), touchActive: true, assistEngaged: true))
        XCTAssertTrue(first.pilotOverrodeAssist)
        let second = a.arbitrate(ArbiterInputs(nowNs: ms(20), touch: touch(1, at: ms(20)), touchActive: true, assistEngaged: true))
        XCTAssertFalse(second.pilotOverrodeAssist)
        a.reset()
        let afterReset = a.arbitrate(ArbiterInputs(nowNs: ms(40), touch: touch(1, at: ms(40)), touchActive: true,
                                                   assistEngaged: true))
        XCTAssertTrue(afterReset.pilotOverrodeAssist)
    }
}
