import XCTest
@testable import TopGunKit

private func ms(_ v: Int) -> UInt64 { UInt64(v) * 1_000_000 }

/// A JPEG-shaped byte string: FF D8, filler, FF D9.
private func jpeg(length: Int, fill: UInt8 = 0x11) -> Data {
    var d = Data(repeating: fill, count: length)
    d[0] = 0xFF; d[1] = 0xD8; d[length - 2] = 0xFF; d[length - 1] = 0xD9
    return d
}

/// The chunks the drone would send for one frame.
private func chunks(_ frame: Data, id: UInt16, ts: UInt32 = 1000) -> [(VideoChunkHeader, Data)] {
    let count = (frame.count + 1399) / 1400
    return (0..<count).map { i in
        let lo = i * 1400, hi = min(frame.count, lo + 1400)
        let h = VideoChunkHeader(frameID: id, chunkIndex: UInt8(i), chunkCount: UInt8(count),
                                 frameLength: UInt32(frame.count), captureTsMs: ts)
        return (h, frame.subdata(in: lo..<hi))
    }
}

final class FrameAssemblerTests: XCTestCase {
    func testCompletesInAnyOrder() {
        var a = FrameAssembler()
        let f = jpeg(length: 5000)
        var parts = chunks(f, id: 7)
        parts.reverse()
        var out: AssembledFrame?
        for (i, (h, d)) in parts.enumerated() {
            out = a.ingest(chunk: h, data: d, nowNs: ms(10 + i))
            if i < parts.count - 1 { XCTAssertNil(out) }
        }
        XCTAssertEqual(out?.jpeg, f)
        XCTAssertEqual(out?.frameID, 7)
        XCTAssertEqual(out?.firstChunkAtNs, ms(10))
        XCTAssertEqual(out?.completedAtNs, ms(13))
        XCTAssertEqual(a.stats.framesCompleted, 1)
        XCTAssertEqual(a.stats.chunksAccepted, 4)
    }

    func testDuplicateAndLateChunksAreRejected() {
        var a = FrameAssembler()
        let p = chunks(jpeg(length: 3000), id: 10)
        XCTAssertNil(a.ingest(chunk: p[0].0, data: p[0].1, nowNs: 0))
        XCTAssertNil(a.ingest(chunk: p[0].0, data: p[0].1, nowNs: 0))      // duplicate chunk
        XCTAssertEqual(a.stats.chunksRejected, 1)
        _ = a.ingest(chunk: p[1].0, data: p[1].1, nowNs: 0)
        XCTAssertNotNil(a.ingest(chunk: p[2].0, data: p[2].1, nowNs: 0))
        XCTAssertNil(a.ingest(chunk: p[2].0, data: p[2].1, nowNs: 0))      // chunk of a finished frame
        let old = chunks(jpeg(length: 100), id: 9)[0]
        XCTAssertNil(a.ingest(chunk: old.0, data: old.1, nowNs: 0))         // older frame id
        XCTAssertEqual(a.stats.chunksRejected, 3)
    }

    func testNewerCompletedFrameDropsOlderPartials() {
        var a = FrameAssembler()
        let older = chunks(jpeg(length: 3000), id: 1)
        _ = a.ingest(chunk: older[0].0, data: older[0].1, nowNs: 0)
        let newer = chunks(jpeg(length: 500), id: 2)
        XCTAssertNotNil(a.ingest(chunk: newer[0].0, data: newer[0].1, nowNs: ms(5)))
        XCTAssertEqual(a.framesInFlight, 0)
        XCTAssertEqual(a.stats.framesDropped, 1)
        XCTAssertNil(a.ingest(chunk: older[1].0, data: older[1].1, nowNs: ms(6)))
    }

    func testAtMostFourFramesInFlight() {
        var a = FrameAssembler(maxFramesInFlight: 4)
        for id in 1...5 {
            let c = chunks(jpeg(length: 3000), id: UInt16(id))[0]
            _ = a.ingest(chunk: c.0, data: c.1, nowNs: ms(id))
        }
        XCTAssertEqual(a.framesInFlight, 4)
        XCTAssertEqual(a.stats.framesDropped, 1)
    }

    func testPartialFrameExpiresAfter100ms() {
        var a = FrameAssembler()
        let c = chunks(jpeg(length: 3000), id: 3)[0]
        _ = a.ingest(chunk: c.0, data: c.1, nowNs: ms(1000))
        a.expire(nowNs: ms(1100))
        XCTAssertEqual(a.framesInFlight, 1, "exactly 100 ms is not older than 100 ms")
        a.expire(nowNs: ms(1101))
        XCTAssertEqual(a.framesInFlight, 0)
        XCTAssertEqual(a.stats.framesDropped, 1)
    }

    func testNonJPEGIsDropped() {
        var a = FrameAssembler()
        var f = jpeg(length: 800)
        f[f.count - 1] = 0x00
        let c = chunks(f, id: 4)[0]
        XCTAssertNil(a.ingest(chunk: c.0, data: c.1, nowNs: 0))
        XCTAssertEqual(a.stats.framesDropped, 1)
        XCTAssertEqual(a.stats.framesCompleted, 0)
    }

    func testFrameIDWrap() {
        var a = FrameAssembler()
        let last = chunks(jpeg(length: 200), id: 0xFFFF)[0]
        XCTAssertNotNil(a.ingest(chunk: last.0, data: last.1, nowNs: 0))
        let first = chunks(jpeg(length: 200), id: 0x0000)[0]
        XCTAssertNotNil(a.ingest(chunk: first.0, data: first.1, nowNs: 0), "0 is newer than 0xFFFF")
    }

    func testResetKeepsCounters() {
        var a = FrameAssembler()
        let c = chunks(jpeg(length: 200), id: 50)[0]
        XCTAssertNotNil(a.ingest(chunk: c.0, data: c.1, nowNs: 0))
        a.reset()
        XCTAssertNotNil(a.ingest(chunk: c.0, data: c.1, nowNs: 0), "a new session may reuse frame ids")
        XCTAssertEqual(a.stats.framesCompleted, 2)
    }
}
