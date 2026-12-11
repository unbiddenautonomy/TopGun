import XCTest
@testable import TopGunKit

final class StickShapingTests: XCTestCase {
    func testDeadbandAndExpo() {
        XCTAssertEqual(StickShaping.deadband(0.05, 0.06), 0)
        XCTAssertEqual(StickShaping.deadband(-0.06, 0.06), 0)
        XCTAssertEqual(StickShaping.deadband(1, 0.06), 1, accuracy: 1e-12)
        XCTAssertEqual(StickShaping.deadband(-0.53, 0.06), -0.5, accuracy: 1e-12)
        XCTAssertEqual(StickShaping.deadband(1.4, 0.1), 1, accuracy: 1e-12, "input limited to 1")
        XCTAssertEqual(StickShaping.expo(0.5, 0.3), 0.7 * 0.5 + 0.3 * 0.125, accuracy: 1e-12)
        XCTAssertEqual(StickShaping.expo(-1, 0.3), -1, accuracy: 1e-12)
        XCTAssertEqual(StickShaping.deadband(.nan, 0.1), 0)
    }

    func testFullDeflectionMapsToTheSettings() {
        let s = StickSettings()
        let full = StickInput(leftX: 1, leftY: 1, rightX: -1, rightY: 1, leftTouched: true, rightTouched: true)
        let i = StickShaping.intent(full, settings: s, source: .touch, nowNs: 5)
        XCTAssertEqual(i.throttle, 1, accuracy: 1e-12)
        XCTAssertEqual(i.yawRateDps, 90, accuracy: 1e-9)
        XCTAssertEqual(i.rollDeg, -15, accuracy: 1e-9)
        XCTAssertEqual(i.pitchDeg, -15, accuracy: 1e-9, "stick up is nose down")
        XCTAssertTrue(i.pilotPresent)
        XCTAssertEqual(i.source, .touch)
        XCTAssertEqual(i.producedAtNs, 5)
    }

    func testCentredIsNeutralWithoutPilot() {
        let i = StickShaping.intent(.centred, settings: StickSettings(), source: .touch, nowNs: 0)
        XCTAssertEqual(i, ControlIntent.neutral(source: .touch, nowNs: 0))
    }

    func testThrottleUsesItsOwnDeadbandAndExpo() {
        let input = StickInput(leftY: 0.55, leftTouched: true)
        let i = StickShaping.intent(input, settings: StickSettings(), source: .touch, nowNs: 0)
        let s1 = (0.55 - 0.10) / 0.90
        XCTAssertEqual(i.throttle, 0.8 * s1 + 0.2 * s1 * s1 * s1, accuracy: 1e-12)
    }

    func testSettingsRangesAndCap() {
        let s = StickSettings(tiltMaxAppDeg: 40, yawMaxAppDps: 10)
        XCTAssertEqual(s.tiltMaxAppDeg, 20)
        XCTAssertEqual(s.yawMaxAppDps, 30)
        let limits = DroneLimits(tiltMaxManualDeg: 12, tiltMaxAssistDeg: 8, yawRateMaxManualDps: 100,
                                 yawRateMaxAssistDps: 45, thrRelUp: 0.2, thrRelDown: 0.1)
        let capped = StickSettings().capped(by: limits)
        XCTAssertEqual(capped.tiltMaxAppDeg, 12)
        XCTAssertEqual(capped.yawMaxAppDps, 90)
    }
}
