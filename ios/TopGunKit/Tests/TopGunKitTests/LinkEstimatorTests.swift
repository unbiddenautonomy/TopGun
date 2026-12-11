import XCTest
@testable import TopGunKit

private func ms(_ v: Int) -> UInt64 { UInt64(v) * 1_000_000 }

final class LinkEstimatorTests: XCTestCase {
    func testSequenceLossOverTwoSeconds() {
        var t = SequenceTracker()
        XCTAssertTrue(t.accept(1, nowNs: ms(0)))
        XCTAssertTrue(t.accept(2, nowNs: ms(20)))
        XCTAssertTrue(t.accept(5, nowNs: ms(40)))     // 3 and 4 lost
        XCTAssertEqual(t.lossPermille(nowNs: ms(50)), 1000 * 2 / 5)
        // After the window passes, the gap no longer counts.
        XCTAssertTrue(t.accept(6, nowNs: ms(2100)))
        XCTAssertEqual(t.lossPermille(nowNs: ms(2100)), 0)
        t.reset()
        XCTAssertTrue(t.accept(1, nowNs: ms(3000)))   // any first seq is accepted after a reset
    }

    func testRTTFromHeartbeatEcho() {
        var r = RTTEstimator()
        r.heartbeatSent(seq: 7, atNs: ms(1000))
        XCTAssertEqual(r.telemetryReceived(echoSeq: 7, echoHoldMs: 5, atNs: ms(1030))!, 25, accuracy: 1e-9)
        XCTAssertEqual(r.smoothedMs!, 25, accuracy: 1e-9)
        r.heartbeatSent(seq: 8, atNs: ms(1100))
        _ = r.telemetryReceived(echoSeq: 8, echoHoldMs: 0, atNs: ms(1175))
        XCTAssertEqual(r.smoothedMs!, 25 + 0.2 * (75 - 25), accuracy: 1e-9)
        XCTAssertNil(r.telemetryReceived(echoSeq: 99, echoHoldMs: 0, atNs: ms(1200)), "unknown seq")
        r.heartbeatSent(seq: 9, atNs: ms(1200))
        XCTAssertNil(r.telemetryReceived(echoSeq: 9, echoHoldMs: 50, atNs: ms(1210)), "negative sample")
    }

    func testRTTKeepsThirtyTwoSendTimes() {
        var r = RTTEstimator()
        for s in 0..<40 { r.heartbeatSent(seq: UInt16(s), atNs: ms(s * 100)) }
        XCTAssertNil(r.telemetryReceived(echoSeq: 0, echoHoldMs: 0, atNs: ms(5000)))
        XCTAssertNotNil(r.telemetryReceived(echoSeq: 39, echoHoldMs: 0, atNs: ms(5000)))
    }

    func testClockOffsetNeedsFiveSamples() {
        var c = ClockOffsetEstimator()
        for i in 0..<4 {
            c.update(droneTimestampMs: UInt32(1000 + i * 40), receivedAtNs: ms(51_000 + i * 40 + 10), smoothedRttMs: 20)
            XCTAssertNil(c.ageMs(ofDroneMs: 1000, nowNs: ms(52_000)))
        }
        c.update(droneTimestampMs: 1160, receivedAtNs: ms(51_170), smoothedRttMs: 20)
        // Smallest sample 50_010, minus half the RTT: phone = drone + 50_000.
        XCTAssertEqual(c.offsetMs!, 50_000, accuracy: 1e-6)
        XCTAssertEqual(c.ageMs(ofDroneMs: 1160, nowNs: ms(51_200))!, 40, accuracy: 1e-6)
    }

    func testClockOffsetUsesSmallestSampleOfTwoBuckets() {
        var c = ClockOffsetEstimator()
        for i in 0..<5 { c.update(droneTimestampMs: UInt32(i * 100), receivedAtNs: ms(10_000 + i * 100 + 30), smoothedRttMs: nil) }
        XCTAssertEqual(c.offsetMs!, 10_030, accuracy: 1e-6)
        // A later bucket with a smaller delay lowers the estimate.
        c.update(droneTimestampMs: 6000, receivedAtNs: ms(16_005), smoothedRttMs: nil)
        XCTAssertEqual(c.offsetMs!, 10_005, accuracy: 1e-6)
        // Two buckets later the old samples are gone.
        c.update(droneTimestampMs: 12_000, receivedAtNs: ms(22_050), smoothedRttMs: nil)
        c.update(droneTimestampMs: 18_000, receivedAtNs: ms(28_060), smoothedRttMs: nil)
        XCTAssertEqual(c.offsetMs!, 10_050, accuracy: 1e-6)
    }

    func testClockOffsetAcrossDroneClockWrap() {
        var c = ClockOffsetEstimator()
        let start: UInt32 = 0xFFFF_FF00
        for i in 0..<10 {
            let drone = start &+ UInt32(i * 100)
            c.update(droneTimestampMs: drone, receivedAtNs: ms(100_000 + i * 100), smoothedRttMs: nil)
        }
        let last = start &+ 900
        XCTAssertEqual(c.ageMs(ofDroneMs: last, nowNs: ms(100_950))!, 50, accuracy: 1e-6)
    }

    func testReconnectBackoff() {
        var b = ReconnectBackoff()
        XCTAssertEqual((0..<6).map { _ in b.nextDelayMs() }, [250, 500, 1000, 2000, 2000, 2000])
        b.reset()
        XCTAssertEqual(b.nextDelayMs(), 250)
    }

    func testCommandRetriesAndTimeout() {
        var t = CommandTracker()
        let m = t.begin(.land, arg0: 0, arg1: 0, nowNs: ms(0))
        XCTAssertEqual(m.cmdSeq, 1)
        var sends = 1
        var now = 0
        var outcome: [CommandTracker.Outcome] = []
        while outcome.isEmpty && now < 2000 {
            now += 10
            sends += t.dueResends(nowNs: ms(now)).count
            outcome = t.expire(nowNs: ms(now))
        }
        XCTAssertEqual(sends, 10)
        XCTAssertEqual(outcome, [.timedOut(.land)])
        XCTAssertEqual(now, 500, "the 10th send at 450 ms, the timeout 50 ms later")
    }

    func testCommandAckMatchesSeqAndID() {
        var t = CommandTracker(firstSeq: 0xFFFF)
        let a = t.begin(.arm, arg0: TGLP.armToken, arg1: 0, nowNs: 0)
        let b = t.begin(.calibrate, arg0: 0, arg1: 0, nowNs: 0)
        XCTAssertEqual(a.cmdSeq, 0xFFFF)
        XCTAssertEqual(b.cmdSeq, 1, "cmdSeq skips 0")
        let wrong = CommandAckMessage(id: .arm, result: .ok, cmdSeq: 1, value: 0, stateAfter: .armedIdle, prearmFailMask: [])
        XCTAssertNil(t.ackReceived(wrong))
        let right = CommandAckMessage(id: .arm, result: .ok, cmdSeq: 0xFFFF, value: 0, stateAfter: .armedIdle, prearmFailMask: [])
        XCTAssertEqual(t.ackReceived(right), .acked(right))
        XCTAssertNil(t.ackReceived(right), "a repeated ack is unknown")
        XCTAssertNotNil(t.pending[.calibrate])
    }

    func testBurstCountsTowardTheTenSends() {
        var t = CommandTracker()
        _ = t.begin(.estop, arg0: 0, arg1: 0, nowNs: ms(0))
        t.noteBurst(.estop, extraSends: 4, resumeAtNs: ms(90))
        XCTAssertEqual(t.pending[.estop]?.sends, 5)
        XCTAssertTrue(t.dueResends(nowNs: ms(80)).isEmpty)
        XCTAssertEqual(t.dueResends(nowNs: ms(90)).count, 1)
    }
}
