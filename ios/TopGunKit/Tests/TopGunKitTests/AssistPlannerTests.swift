import XCTest
@testable import TopGunKit

private func ms(_ v: Int) -> UInt64 { UInt64(v) * 1_000_000 }

final class AssistPlannerTests: XCTestCase {
    private func obs(cx: Double = 0.5, cy: Double = 0.5, h: Double = 0.3, confidence: Double = 0.9, ts: Int,
                     age: Double = 120, kind: TargetKind = .person) -> TrackObservation {
        let w = h * 0.5
        return TrackObservation(box: NormalizedRect(x: cx - w / 2, y: cy - h / 2, width: w, height: h),
                                confidence: confidence, kind: kind, captureTsMs: UInt32(ts), frameAgeMs: age,
                                producedAtNs: ms(ts))
    }
    private func inputs(_ o: TrackObservation, rtt: Double? = 40, attitude: Bool = false) -> PlannerInputs {
        PlannerInputs(observation: o, hasAttitude25Hz: attitude, smoothedRttMs: rtt, nowNs: o.producedAtNs)
    }
    private func engaged(h: Double = 0.3, kind: TargetKind = .person) -> AssistPlanner {
        var p = AssistPlanner()
        p.engage(first: obs(h: h, ts: 0, kind: kind), nowNs: 0)
        return p
    }
    private func telemetry(pitchDeg: Double, yawDeg: Double, droneMs: Int) -> TelemetrySample {
        let m = TelemetryMessage(state: .assistedTracking, pitch: Int16((pitchDeg * 100).rounded()), yaw: Int16((yawDeg * 100).rounded()))
        let h = PacketHeader(type: .telemetry, sessionID: 1, seq: 1, timestampMs: UInt32(droneMs), payloadLength: 40)
        return TelemetrySample(m, header: h, receivedAtNs: ms(droneMs))
    }

    func testEngageSetsReferences() {
        let p = engaged(h: 0.7)
        XCTAssertTrue(p.isEngaged)
        XCTAssertEqual(p.submode, .follow)
        var q = p
        let out = q.step(inputs(obs(h: 0.5, ts: 50)))
        XCTAssertEqual(out.hStar, 0.55, accuracy: 1e-12, "a person's hStar is clamped to 0.55")
        XCTAssertEqual(out.cyStar, 0.5, accuracy: 1e-12)
    }

    func testCentredTargetGivesZero() {
        var p = engaged()
        let out = p.step(inputs(obs(ts: 50)))
        XCTAssertTrue(out.trackValid)
        XCTAssertEqual(out.intent.rollDeg, 0)
        XCTAssertEqual(out.intent.pitchDeg, 0)
        XCTAssertEqual(out.intent.yawRateDps, 0)
        XCTAssertEqual(out.intent.throttle, 0)
        XCTAssertEqual(out.intent.source, .assistPlanner)
        XCTAssertEqual(out.intent.track?.valid, true)
        XCTAssertEqual(out.intent.assistSubmode, .follow)
        XCTAssertEqual(out.debug.dt, 0.05, accuracy: 1e-12, "first step uses 0.05 s")
    }

    func testSigns() {
        var right = engaged()
        XCTAssertGreaterThan(right.step(inputs(obs(cx: 0.7, ts: 50))).intent.yawRateDps, 0, "right of centre: clockwise")
        var below = engaged()
        XCTAssertLessThan(below.step(inputs(obs(cy: 0.7, ts: 50))).intent.throttle, 0, "below centre: descend")
        var small = engaged()
        XCTAssertLessThan(small.step(inputs(obs(h: 0.2, ts: 50))).intent.pitchDeg, 0, "too small: forward")
    }

    func testOutputsStayInsideClampsAndSlew() {
        var p = engaged()
        var lastYaw = 0.0
        for k in 1...100 {
            let out = p.step(inputs(obs(cx: 0.95, cy: 0.9, h: 0.1, ts: k * 50)))
            XCTAssertLessThanOrEqual(abs(out.intent.yawRateDps), 40 + 1e-9)
            XCTAssertLessThanOrEqual(abs(out.intent.throttle), 0.5 + 1e-9)
            XCTAssertLessThanOrEqual(abs(out.intent.pitchDeg), 6 + 1e-9)
            XCTAssertLessThanOrEqual(abs(out.intent.yawRateDps - lastYaw), 120 * out.debug.dt + 1e-9)
            lastYaw = out.intent.yawRateDps
        }
    }

    func testLowConfidenceInvalidatesTrack() {
        var p = engaged()
        _ = p.step(inputs(obs(cx: 0.7, ts: 50)))
        let out = p.step(inputs(obs(cx: 0.7, confidence: 0.29, ts: 100)))
        XCTAssertFalse(out.trackValid)
        XCTAssertEqual(out.intent.track?.valid, false)
        XCTAssertEqual(out.intent.yawRateDps, 0)
        let old = p.step(inputs(obs(ts: 150, age: 251)))
        XCTAssertFalse(old.trackValid)
    }

    func testTooCloseGuard() {
        var p = engaged()
        var out = p.step(inputs(obs(h: 0.65, ts: 50)))
        XCTAssertTrue(out.tooCloseActive)
        for k in 2...10 { out = p.step(inputs(obs(h: 0.6, ts: k * 50))) }
        XCTAssertTrue(out.tooCloseActive, "holds until h falls below 0.55")
        XCTAssertEqual(out.intent.pitchDeg, 3, accuracy: 1e-9)
        out = p.step(inputs(obs(h: 0.5, ts: 550)))
        XCTAssertFalse(out.tooCloseActive)
    }

    func testRttHalvesGains() {
        var a = engaged(), b = engaged()
        let fast = a.step(inputs(obs(cy: 0.6, ts: 50), rtt: 40))
        let slow = b.step(inputs(obs(cy: 0.6, ts: 50), rtt: 121))
        XCTAssertFalse(fast.gainsHalved)
        XCTAssertTrue(slow.gainsHalved)
        XCTAssertGreaterThan(abs(fast.intent.throttle), abs(slow.intent.throttle) - 1e-12)
    }

    func testPitchCompensationUsesTelemetry() {
        var p = engaged()
        p.noteTelemetry(telemetry(pitchDeg: -4.8, yawDeg: 0, droneMs: 50))
        let out = p.step(inputs(obs(cy: 0.4, ts: 50), attitude: true))
        XCTAssertEqual(out.debug.thetaUsedDeg, -4.8, accuracy: 1e-9)
        XCTAssertEqual(out.debug.ey, 0, accuracy: 1e-9)
        XCTAssertEqual(out.intent.throttle, 0, accuracy: 1e-12)
    }

    func testRequests() {
        var p = AssistPlanner()
        XCTAssertFalse(p.request(.follow, nowNs: 0), "not engaged")
        p = engaged()
        XCTAssertFalse(p.request(.relocate(dir: 1, angleDeg: 20), nowNs: 0), "angle not in the list")
        XCTAssertFalse(p.request(.relocate(dir: 2, angleDeg: 30), nowNs: 0), "dir must be +1 or -1")
        XCTAssertTrue(p.request(.relocate(dir: 1, angleDeg: 30), nowNs: 0))
        XCTAssertTrue(p.isMoveRunning)
        XCTAssertFalse(p.request(.orbit(dir: 1), nowNs: 0), "a move is running")
        XCTAssertFalse(p.request(.zoom(hStar: 0.4), nowNs: 0), "a move is running")
        XCTAssertTrue(p.request(.nudgeCyStar(steps: 1), nowNs: 0))
        XCTAssertTrue(p.request(.follow, nowNs: 0))
        XCTAssertFalse(p.isMoveRunning)
        let out = p.step(inputs(obs(ts: 50)))
        XCTAssertEqual(out.moveEnded, .replaced)
    }

    func testZoomMovesHStarAtItsRate() {
        var p = engaged()
        XCTAssertTrue(p.request(.zoom(hStar: 0.35), nowNs: 0))
        XCTAssertEqual(p.submode, .zoom)
        var out = p.step(inputs(obs(ts: 50)))
        XCTAssertEqual(log(out.hStar / 0.3), 0.25 * 0.05, accuracy: 1e-9)
        var k = 1
        while out.submode == .zoom && k < 100 { k += 1; out = p.step(inputs(obs(ts: k * 50))) }
        XCTAssertEqual(out.hStar, 0.35, accuracy: 1e-12)
        XCTAssertEqual(out.submode, .follow)
        XCTAssertGreaterThanOrEqual(k, 12, "0.154 ln-units at 0.25 per second takes about 0.62 s")
    }

    func testZoomStepAndObjectLimits() {
        var p = engaged(h: 0.2, kind: .object)
        XCTAssertTrue(p.request(.zoomStep(lnUnits: 2), nowNs: 0))
        var out = p.step(inputs(obs(h: 0.2, ts: 50, kind: .object)))
        for k in 2...200 { out = p.step(inputs(obs(h: 0.2, ts: k * 50, kind: .object))) }
        XCTAssertEqual(out.hStar, 0.3, accuracy: 1e-12, "object: at most 1.5 h0")
    }

    func testCyStarNudgeRate() {
        var p = engaged()
        XCTAssertTrue(p.request(.nudgeCyStar(steps: 1), nowNs: 0))
        let out = p.step(inputs(obs(ts: 50)))
        XCTAssertEqual(out.cyStar, 0.5 + 0.05 * 0.05, accuracy: 1e-12)
        for _ in 0..<10 { _ = p.request(.nudgeCyStar(steps: 1), nowNs: 0) }
        var last = out
        for k in 2...400 { last = p.step(inputs(obs(ts: k * 50))) }
        XCTAssertEqual(last.cyStar, 0.65, accuracy: 1e-12)
    }

    func testRelocateCompletes() {
        var p = engaged()
        XCTAssertTrue(p.request(.relocate(dir: 1, angleDeg: 30), nowNs: 0))
        var ended: MoveEnd?
        var k = 0
        // The target sits left of centre, so the drone yaws counter-clockwise and the arc grows for dir +1.
        while ended == nil && k < 400 {
            k += 1
            let out = p.step(inputs(obs(cx: 0.3, ts: k * 50)))
            XCTAssertGreaterThanOrEqual(out.intent.rollDeg, 0)
            ended = out.moveEnded
            if ended != nil { XCTAssertGreaterThanOrEqual(out.arcDeg, 27) }
        }
        XCTAssertEqual(ended, .relocateDone)
        XCTAssertEqual(p.submode, .follow)
    }

    func testRelocateTimesOut() {
        var p = engaged()
        XCTAssertTrue(p.request(.relocate(dir: 1, angleDeg: 30), nowNs: 0))
        var ended: MoveEnd?
        var k = 0
        while ended == nil && k < 400 {
            k += 1
            ended = p.step(inputs(obs(ts: k * 50))).moveEnded
        }
        XCTAssertEqual(ended, .relocateTimeout)
        XCTAssertEqual(k, 201, "30 / 6 + 5 = 10 s")
    }

    func testRelocateYawMismatch() {
        var p = engaged()
        p.noteTelemetry(telemetry(pitchDeg: 0, yawDeg: 10, droneMs: 0))
        XCTAssertTrue(p.request(.relocate(dir: 1, angleDeg: 90), nowNs: 0))
        var ended: MoveEnd?
        var k = 0
        while ended == nil && k < 400 {
            k += 1
            p.noteTelemetry(telemetry(pitchDeg: 0, yawDeg: 10, droneMs: k * 50))   // the drone is not turning
            ended = p.step(inputs(obs(cx: 0.3, ts: k * 50))).moveEnded
        }
        XCTAssertEqual(ended, .yawMismatch)
    }

    func testOrbitRollAndLimit() {
        var p = engaged()
        XCTAssertTrue(p.request(.orbit(dir: 1), nowNs: 0))
        var out = p.step(inputs(obs(ts: 50)))
        for k in 2...6 { out = p.step(inputs(obs(ts: k * 50))) }
        XCTAssertEqual(out.intent.rollDeg, 4, accuracy: 1e-9, "theta_orbit with the target centred and no yaw yet")
        XCTAssertEqual(out.submode, .orbit)
        var ended: MoveEnd?
        var k = 6
        while ended == nil && k < 2000 {
            k += 1
            ended = p.step(inputs(obs(ts: k * 50))).moveEnded
        }
        XCTAssertEqual(ended, .orbitLimit, "90 s at the latest")
        XCTAssertLessThanOrEqual(k, 1801)
    }

    func testFadeRemovesRollOffCentre() {
        var p = engaged()
        XCTAssertTrue(p.request(.orbit(dir: -1), nowNs: 0))
        var out = p.step(inputs(obs(cx: 0.76, ts: 50)))
        for k in 2...10 { out = p.step(inputs(obs(cx: 0.76, ts: k * 50))) }
        XCTAssertEqual(out.intent.rollDeg, 0, accuracy: 1e-9, "|e_x| of 0.26 fades the push to zero")
    }

    func testOrbitSettingsAreClampedToTheirRanges() {
        var p = AssistPlanner()
        p.setOrbitSettings(omegaStarDps: 40, thetaOrbitDeg: 1)
        XCTAssertEqual(p.orbitSettings.omegaStarDps, 20)
        XCTAssertEqual(p.orbitSettings.thetaOrbitDeg, 2)
        p.setOrbitSettings(omegaStarDps: .nan, thetaOrbitDeg: 5)
        XCTAssertEqual(p.orbitSettings.omegaStarDps, 20, "a non-finite value is ignored")
        XCTAssertEqual(p.orbitSettings.thetaOrbitDeg, 5)
    }
}
