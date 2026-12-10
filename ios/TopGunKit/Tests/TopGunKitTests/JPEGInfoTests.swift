import XCTest
@testable import TopGunKit

/// SOI, an APP0 segment, a DQT-sized filler segment, SOF (type given), SOS, a few scan bytes, EOI.
private func makeJPEG(width: Int, height: Int, sof: UInt8 = 0xC0, includeSOF: Bool = true) -> Data {
    var b: [UInt8] = [0xFF, 0xD8]
    b += [0xFF, 0xE0, 0x00, 0x10] + Array("JFIF".utf8) + [0x00, 0x01, 0x01, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00]
    b += [0xFF, 0xDB, 0x00, 0x05, 0x00, 0x01, 0x02]
    if includeSOF {
        b += [0xFF, sof, 0x00, 0x11, 0x08, UInt8(height >> 8), UInt8(height & 0xFF), UInt8(width >> 8), UInt8(width & 0xFF), 0x03]
        b += [0x01, 0x22, 0x00, 0x02, 0x11, 0x01, 0x03, 0x11, 0x01]
    }
    b += [0xFF, 0xDA, 0x00, 0x08, 0x01, 0x01, 0x00, 0x00, 0x3F, 0x00, 0x12, 0x34, 0x56]
    b += [0xFF, 0xD9]
    return Data(b)
}

final class JPEGInfoTests: XCTestCase {
    func testReadsTheThreeProfileSizes() {
        for (w, h) in [(320, 240), (640, 480), (800, 600)] {
            XCTAssertEqual(JPEGInfo.parse(makeJPEG(width: w, height: h)), JPEGInfo(width: w, height: h))
        }
    }

    func testRejectsMissingSOI() {
        var d = makeJPEG(width: 640, height: 480)
        d[1] = 0x00
        XCTAssertNil(JPEGInfo.parse(d))
    }

    func testRejectsMissingSOF0() {
        XCTAssertNil(JPEGInfo.parse(makeJPEG(width: 640, height: 480, includeSOF: false)))
    }

    func testRejectsProgressive() {
        XCTAssertNil(JPEGInfo.parse(makeJPEG(width: 640, height: 480, sof: 0xC2)))
    }

    func testRejectsTruncatedSegment() {
        let d = makeJPEG(width: 640, height: 480)
        XCTAssertNil(JPEGInfo.parse(d.prefix(30)))
    }

    func testRejectsZeroSize() {
        XCTAssertNil(JPEGInfo.parse(makeJPEG(width: 0, height: 480)))
    }

    func testWorksOnASlice() {
        var padded = Data([0x00, 0x00])
        padded.append(makeJPEG(width: 320, height: 240))
        XCTAssertEqual(JPEGInfo.parse(padded.dropFirst(2)), JPEGInfo(width: 320, height: 240))
    }

    func testFillBytesBeforeAMarker() {
        var b = [UInt8](makeJPEG(width: 640, height: 480))
        b.insert(contentsOf: [0xFF, 0xFF], at: 2)          // fill bytes before the APP0 marker
        XCTAssertEqual(JPEGInfo.parse(Data(b)), JPEGInfo(width: 640, height: 480))
    }
}
