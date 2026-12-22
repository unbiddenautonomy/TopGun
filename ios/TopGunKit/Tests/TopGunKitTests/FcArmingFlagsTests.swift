import XCTest
@testable import TopGunKit

final class FcArmingFlagsTests: XCTestCase {
    func testTablesHaveOneNamePerFlagAndEndWithArmSwitch() {
        for count in [26, 29, 30] {
            let t = FcArmingFlags.table(flagCount: count)
            XCTAssertEqual(t?.count, count)
            XCTAssertEqual(t?.last, .armSwitch)
            XCTAssertEqual(t?[8], .angle)
        }
        XCTAssertNil(FcArmingFlags.table(flagCount: 0))
        XCTAssertNil(FcArmingFlags.table(flagCount: 27))
    }

    func testDecodeByVersion() {
        XCTAssertEqual(FcArmingFlags.decode(0x0200_0100, flagCount: 26), [.angle, .armSwitch])
        XCTAssertEqual(FcArmingFlags.decode(1 << 26, flagCount: 29), [.althold])
        XCTAssertEqual(FcArmingFlags.decode(1 << 28, flagCount: 29), [.armSwitch])
        XCTAssertEqual(FcArmingFlags.decode(1 << 28, flagCount: 30), [.autopilot])
        XCTAssertEqual(FcArmingFlags.decode(1 << 31 | 1 << 2, flagCount: 26), [.rxFailsafe])   // unknown bits dropped
        XCTAssertEqual(FcArmingFlags.decode(0x0200_0100, flagCount: 0), [])
    }

    func testArmSwitchIsShownOnlyAlone() {
        XCTAssertEqual(FcArmingFlags.reasons(0x0200_0100, flagCount: 26), [.angle])
        XCTAssertEqual(FcArmingFlags.reasons(1 << 25, flagCount: 26), [.armSwitch])
        XCTAssertEqual(FcArmingFlags.reasons(0, flagCount: 26), [])
    }

    func testArmRefusedText() {
        let full = EventMessage(code: .fcArmRefused, severity: 3, argCount: 3, arg0: 6,
                                arg1: Int32(bitPattern: 0x0200_0180), arg2: 26)
        XCTAssertEqual(DroneEventText.armRefused(full),
                       "Flight controller refused to arm: throttle is not at the bottom, the drone is not level")
        let noMsp = EventMessage(code: .fcArmRefused, severity: 3, argCount: 3, arg0: 6, arg1: 0, arg2: 0)
        XCTAssertEqual(DroneEventText.armRefused(noMsp), "Flight controller refused to arm (mode code 6)")
        let old = EventMessage(code: .fcArmRefused, severity: 3, argCount: 1, arg0: 2)
        XCTAssertEqual(DroneEventText.armRefused(old), "Flight controller refused to arm (mode code 2)")
    }

    func testCalibrationTexts() {
        func cal(_ pass: Int32, _ detail: Int32) -> EventMessage {
            EventMessage(code: .calResult, severity: 2, argCount: 3, arg0: pass, arg1: 0, arg2: detail)
        }
        XCTAssertNil(DroneEventText.calibrationFailed(cal(1, 0)))
        XCTAssertEqual(DroneEventText.calibrationFailed(cal(0, 1)), "Keep the drone still")
        XCTAssertEqual(DroneEventText.calibrationFailed(cal(0, 3)),
                       "Calibration failed: no telemetry from the flight controller")
        XCTAssertEqual(DroneEventText.calibrationFailed(cal(0, 9)), "Calibration failed")
    }

    func testStandoffTexts() {
        func ev(_ level: Int32, _ mm: Int32) -> EventMessage {
            EventMessage(code: .standoff, severity: 2, argCount: 2, arg0: level, arg1: mm)
        }
        XCTAssertEqual(EventCode.standoff.rawValue, 0x0011)
        XCTAssertNil(DroneEventText.standoff(ev(0, 2400)))
        XCTAssertEqual(DroneEventText.standoff(ev(1, 1340)), "Obstacle ahead at 1.3 m: assist stops moving forward")
        XCTAssertEqual(DroneEventText.standoff(ev(2, 870)), "Obstacle close ahead at 0.9 m: assist backs off")
        XCTAssertEqual(DroneEventText.standoff(ev(3, -1)), "Forward sensor not working: assist does not move forward")
        XCTAssertNil(DroneEventText.standoff(ev(7, 0)))
    }
}
