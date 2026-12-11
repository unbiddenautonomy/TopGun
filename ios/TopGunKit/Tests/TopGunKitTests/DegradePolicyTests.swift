import XCTest
@testable import TopGunKit

private func ms(_ v: Int) -> UInt64 { UInt64(v) * 1_000_000 }

/// One test per row of 1.3.2.
final class DegradePolicyTests: XCTestCase {
    private var p = DegradePolicy()
    override func setUp() { p = DegradePolicy() }

    @discardableResult
    private func eval(_ t: Int, _ edit: (inout DegradeInputs) -> Void = { _ in }) -> (decision: DegradeDecision, actions: [DegradeAction]) {
        var i = DegradeInputs(nowNs: ms(t))
        edit(&i)
        return p.evaluate(i)
    }

    func testHealthyBaseline() {
        let r = eval(0)
        XCTAssertEqual(r.decision, DegradeDecision())
        XCTAssertTrue(r.actions.isEmpty)
    }

    func testRttAbove120For1000msHalvesGains() {
        XCTAssertFalse(eval(0) { $0.smoothedRttMs = 130 }.decision.plannerGainsHalved)
        XCTAssertFalse(eval(999) { $0.smoothedRttMs = 130 }.decision.plannerGainsHalved)
        let on = eval(1000) { $0.smoothedRttMs = 130 }
        XCTAssertTrue(on.decision.plannerGainsHalved)
        XCTAssertEqual(on.decision.linkIndicator, .amber)
        XCTAssertTrue(on.actions.contains(.log(rule: "rttAmber")))
        // Clears 1000 ms after the metric returns.
        XCTAssertTrue(eval(1100).decision.plannerGainsHalved)
        XCTAssertFalse(eval(2100).decision.plannerGainsHalved)
    }

    func testRttAbove200For500msCancelsAssist() {
        eval(0) { $0.smoothedRttMs = 210; $0.assistActive = true }
        let r = eval(500) { $0.smoothedRttMs = 210; $0.assistActive = true }
        XCTAssertTrue(r.actions.contains(.cancelAssist(rule: "rttCancel")))
        XCTAssertFalse(r.decision.engageAllowed)
        XCTAssertFalse(eval(600) { $0.smoothedRttMs = 210; $0.assistActive = true }.actions.contains(.cancelAssist(rule: "rttCancel")),
                       "edge only")
    }

    func testRttAbove350For500msIsLinkPoor() {
        eval(0) { $0.smoothedRttMs = 400 }
        let r = eval(500) { $0.smoothedRttMs = 400 }
        XCTAssertEqual(r.decision.linkIndicator, .poor)
        XCTAssertFalse(r.decision.gesturesAllowed)
        XCTAssertTrue(r.actions.contains(.haptic(rule: "rttPoor")))
        XCTAssertTrue(r.decision.warnings.contains(.linkPoor))
    }

    func testTelemetryOlderThan300msCancelsAssist() {
        let r = eval(0) { $0.telemetryAgeMs = 301; $0.assistActive = true }
        XCTAssertTrue(r.actions.contains(.cancelAssist(rule: "telemetryStale")))
        XCTAssertTrue(r.decision.warnings.contains(.telemetryLost))
        XCTAssertFalse(r.decision.engageAllowed)
    }

    func testTelemetryOlderThan1000msShowsLost() {
        XCTAssertEqual(eval(0) { $0.telemetryAgeMs = 1001 }.decision.linkIndicator, .lost)
        XCTAssertEqual(eval(100) { $0.linkConnected = false }.decision.linkIndicator, .lost)
    }

    func testVideoLossAbove15PercentDropsProfile() {
        let r = eval(0) { $0.videoDropPermille = 151 }
        XCTAssertTrue(r.actions.contains(.setVideoProfile(0)))
        XCTAssertTrue(r.decision.warnings.contains(.videoLossy))
        XCTAssertFalse(eval(100) { $0.videoDropPermille = 151 }.actions.contains(.setVideoProfile(0)), "edge only")
    }

    func testVideoLossAbove40PercentCancelsAssistAndDroneFeedGestures() {
        let r = eval(0) { $0.videoDropPermille = 401; $0.assistActive = true }
        XCTAssertTrue(r.actions.contains(.cancelAssist(rule: "videoCancel")))
        XCTAssertFalse(r.decision.droneFeedGesturesAllowed)
        XCTAssertTrue(r.decision.gesturesAllowed)
    }

    func testVideoBelow10fps() {
        let first = eval(0) { $0.videoFpsX10 = 90; $0.assistActive = true }
        XCTAssertFalse(first.decision.engageAllowed)
        XCTAssertFalse(first.actions.contains(.cancelAssist(rule: "videoFpsCancel")))
        let later = eval(1000) { $0.videoFpsX10 = 90; $0.assistActive = true }
        XCTAssertTrue(later.actions.contains(.cancelAssist(rule: "videoFpsCancel")))
    }

    func testVisionAbove50msHalvesRate() {
        let r = eval(0) { $0.meanVisionMs = 51 }
        XCTAssertEqual(r.decision.visionDivider, 2)
        XCTAssertEqual(r.decision.frontCameraFps, 15)
    }

    func testVisionAbove100msPausesHandPoseFor5000ms() {
        let r = eval(0) { $0.meanVisionMs = 101; $0.assistActive = true }
        XCTAssertTrue(r.actions.contains(.cancelAssist(rule: "visionOverload")))
        XCTAssertTrue(r.decision.handPosePaused)
        eval(100)                                            // Vision is fast again; the level clears at 1100 ms
        XCTAssertTrue(eval(4999).decision.handPosePaused, "the pause lasts 5000 ms")
        XCTAssertFalse(eval(5000).decision.handPosePaused)
    }

    func testThermalSerious() {
        let r = eval(0) { $0.thermal = .serious }
        XCTAssertEqual(r.decision.visionDivider, 2)
        XCTAssertEqual(r.decision.recorderBitRateScale, 0.5)
    }

    func testThermalCritical() {
        let r = eval(0) { $0.thermal = .critical; $0.airborne = true; $0.recording = true; $0.assistActive = true }
        XCTAssertTrue(r.actions.contains(.cancelAssist(rule: "thermalCritical")))
        XCTAssertTrue(r.actions.contains(.land(repeats: 1, spacingMs: 0, rule: "thermalCritical")))
        XCTAssertTrue(r.actions.contains(.stopRecording(rule: "thermalCritical")))
    }

    func testMemoryBelow500MB() {
        let r = eval(0) { $0.availableMemoryMB = 499 }
        XCTAssertTrue(r.decision.handPosePaused)
        XCTAssertEqual(r.decision.framePoolSize, 4)
    }

    func testMemoryBelow200MBOrWarning() {
        let r = eval(0) { $0.memoryWarning = true; $0.recording = true; $0.assistActive = true }
        XCTAssertTrue(r.actions.contains(.stopRecording(rule: "memoryCritical")))
        XCTAssertTrue(r.actions.contains(.cancelAssist(rule: "memoryCritical")))
        XCTAssertTrue(eval(500).decision.warnings.contains(.memoryCritical), "first clear reading at 500 ms")
        XCTAssertTrue(eval(1499).decision.warnings.contains(.memoryCritical))
        XCTAssertFalse(eval(1500).decision.warnings.contains(.memoryCritical), "clear for 1000 ms")
    }

    func testRecorderSkipping() {
        XCTAssertTrue(eval(0) { $0.recorderSkipPermille = 201 }.decision.warnings.contains(.recorderSkipping))
    }

    func testStorageBelow200MB() {
        let r = eval(0) { $0.freeStorageMB = 199; $0.recording = true }
        XCTAssertTrue(r.actions.contains(.stopRecording(rule: "storageLow")))
    }

    func testPhoneBattery() {
        XCTAssertTrue(eval(0) { $0.phoneBatteryPct = 9 }.decision.warnings.contains(.phoneBatteryLow))
        XCTAssertTrue(eval(100) { $0.phoneBatteryPct = 9 }.decision.armAllowed)
        XCTAssertFalse(eval(200) { $0.phoneBatteryPct = 4 }.decision.armAllowed)
    }

    func testSceneInactiveHolds() {
        XCTAssertTrue(eval(0) { $0.scene = .inactive }.decision.holdRequest)
    }

    func testSceneBackgroundLandsWhenAirborne() {
        let r = eval(0) { $0.scene = .background; $0.airborne = true }
        XCTAssertTrue(r.actions.contains(.land(repeats: 3, spacingMs: 20, rule: "sceneBackground")))
        XCTAssertFalse(eval(100) { $0.scene = .background; $0.airborne = true }.actions
            .contains(.land(repeats: 3, spacingMs: 20, rule: "sceneBackground")))
    }

    func testNoReengagementAfterCancel() {
        eval(0) { $0.telemetryAgeMs = 400; $0.assistActive = true }
        XCTAssertFalse(eval(500).decision.engageAllowed, "a level holds for 1000 ms after the metric returns")
        XCTAssertFalse(eval(1499).decision.engageAllowed)
        XCTAssertTrue(eval(1500).decision.engageAllowed)
    }
}
