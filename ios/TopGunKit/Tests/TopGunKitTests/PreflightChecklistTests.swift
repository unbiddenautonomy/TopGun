import XCTest
@testable import TopGunKit

final class PreflightChecklistTests: XCTestCase {
    func testAllClearCanArm() {
        let r = PreflightChecklist.evaluate(PreflightInputs())
        XCTAssertTrue(r.canArm)
        XCTAssertNil(r.firstBlocker)
        XCTAssertEqual(r.items.count, PreflightItem.allCases.count)
        XCTAssertTrue(r.items.values.allSatisfy { $0 == .pass })
    }

    func testHardFailures() {
        XCTAssertEqual(PreflightChecklist.evaluate(PreflightInputs(linkConnected: false)).firstBlocker, .link)
        XCTAssertEqual(PreflightChecklist.evaluate(PreflightInputs(protocolOK: false)).firstBlocker, .firmware)
        XCTAssertEqual(PreflightChecklist.evaluate(PreflightInputs(telemetryAgeMs: 301)).firstBlocker, .telemetry)
        XCTAssertEqual(PreflightChecklist.evaluate(PreflightInputs(telemetryAgeMs: nil)).firstBlocker, .telemetry)
        XCTAssertEqual(PreflightChecklist.evaluate(PreflightInputs(phoneBatteryPct: 4)).firstBlocker, .phoneBattery)
        XCTAssertEqual(PreflightChecklist.evaluate(PreflightInputs(thermal: .critical)).firstBlocker, .thermal)
    }

    func testPrearmListsEveryBitWithItsRemedy() {
        let r = PreflightChecklist.evaluate(PreflightInputs(prearm: [.throttleNotLow, .vbatTooLow]))
        XCTAssertFalse(r.canArm)
        XCTAssertEqual(r.firstBlocker, .prearm)
        guard case .fail(let text)? = r.items[.prearm] else { return XCTFail("prearm should fail") }
        XCTAssertTrue(text.contains("THROTTLE_NOT_LOW"))
        XCTAssertTrue(text.contains(PreflightChecklist.remedy(for: .throttleNotLow)))
        XCTAssertTrue(text.contains("VBAT_TOO_LOW"))
    }

    func testEveryPrearmBitHasItsOwnRemedy() {
        let remedies = PrearmFlags.named.map { PreflightChecklist.remedy(for: $0.0) }
        XCTAssertEqual(Set(remedies).count, remedies.count)
        XCTAssertFalse(remedies.contains(PreflightChecklist.remedy(for: PrearmFlags(rawValue: 1 << 15))))
    }

    func testWarningsDoNotBlock() {
        let r = PreflightChecklist.evaluate(PreflightInputs(statusFlags: [.battWarn], phoneBatteryPct: 8, videoFpsX10: 50,
                                                            freeStorageMB: 100, thermal: .serious))
        XCTAssertTrue(r.canArm)
        for item in [PreflightItem.droneBattery, .phoneBattery, .video, .storage, .thermal] {
            guard case .warn? = r.items[item] else { return XCTFail("\(item) should warn") }
        }
        let noRecord = PreflightChecklist.evaluate(PreflightInputs(freeStorageMB: 100, autoRecord: false))
        XCTAssertEqual(noRecord.items[.storage], .pass)
    }

    func testResetReasonAddsAWarning() {
        let r = PreflightChecklist.evaluate(PreflightInputs(faults: [.brownoutLastBoot], resetReason: 9))
        guard case .warn(let text)? = r.items[.prearm] else { return XCTFail("prearm should warn") }
        XCTAssertTrue(text.contains("brownout"))
        XCTAssertTrue(text.contains("9"))
        XCTAssertTrue(r.canArm)
    }

    func testConfirmations() {
        var i = PreflightInputs(loggedMassGrams: nil, propsAndDuctsConfirmed: false, areaClearConfirmed: false,
                                outdoorFlight: true, airspaceConfirmedToday: false)
        var r = PreflightChecklist.evaluate(i)
        XCTAssertEqual(r.items[.massLogged], .needsConfirmation)
        XCTAssertEqual(r.items[.propsAndDucts], .needsConfirmation)
        XCTAssertEqual(r.items[.areaClear], .needsConfirmation)
        XCTAssertEqual(r.items[.airspace], .needsConfirmation)
        XCTAssertEqual(r.firstBlocker, .massLogged)
        i.loggedMassGrams = 180; i.propsAndDuctsConfirmed = true; i.areaClearConfirmed = true; i.airspaceConfirmedToday = true
        r = PreflightChecklist.evaluate(i)
        XCTAssertTrue(r.canArm)
        i.outdoorFlight = false; i.airspaceConfirmedToday = false
        XCTAssertEqual(PreflightChecklist.evaluate(i).items[.airspace], .pass, "indoor flight")
    }

    func testMassAtOrOver250gFails() {
        let r = PreflightChecklist.evaluate(PreflightInputs(loggedMassGrams: 250))
        guard case .fail? = r.items[.massLogged] else { return XCTFail("250 g is not under 250 g") }
        XCTAssertFalse(r.canArm)
    }
}
