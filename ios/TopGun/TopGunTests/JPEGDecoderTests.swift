import CoreGraphics
import CoreVideo
import ImageIO
import TopGunKit
import UniformTypeIdentifiers
import XCTest
@testable import TopGun

/// Gate -1, suite 6 (7.2): the decoder output format, its error paths, the exact pool limit, and the 6 ms budget.
final class JPEGDecoderTests: XCTestCase {

    // MARK: Helpers

    /// A synthetic picture: colour bars plus a moving square, so successive frames differ.
    static func makeJPEG(width: Int, height: Int, quality: Double = 0.7, phase: Int = 0) -> Data {
        let ctx = CGContext(data: nil, width: width, height: height, bitsPerComponent: 8, bytesPerRow: 0,
                            space: CGColorSpaceCreateDeviceRGB(), bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue)!
        let bars: [(CGFloat, CGFloat, CGFloat)] = [(1, 1, 1), (1, 1, 0), (0, 1, 1), (0, 1, 0), (1, 0, 1), (1, 0, 0), (0, 0, 1)]
        let barWidth = CGFloat(width) / CGFloat(bars.count)
        for (i, c) in bars.enumerated() {
            ctx.setFillColor(red: c.0, green: c.1, blue: c.2, alpha: 1)
            ctx.fill(CGRect(x: CGFloat(i) * barWidth, y: 0, width: barWidth, height: CGFloat(height)))
        }
        ctx.setFillColor(red: 0, green: 0, blue: 0, alpha: 1)
        let side = CGFloat(height) / 5
        ctx.fill(CGRect(x: CGFloat((phase * 7) % max(1, width - Int(side))), y: CGFloat(height) / 2, width: side, height: side))
        let image = ctx.makeImage()!
        let data = NSMutableData()
        let dest = CGImageDestinationCreateWithData(data, UTType.jpeg.identifier as CFString, 1, nil)!
        CGImageDestinationAddImage(dest, image, [kCGImageDestinationLossyCompressionQuality: quality] as CFDictionary)
        XCTAssertTrue(CGImageDestinationFinalize(dest))
        return data as Data
    }

    static func assembled(_ jpeg: Data, id: UInt16 = 1, ts: UInt32 = 1000) -> AssembledFrame {
        let now = MonotonicClock.nowNs()
        return AssembledFrame(frameID: id, captureTsMs: ts, jpeg: jpeg, firstChunkAtNs: now, completedAtNs: now)
    }

    /// Collects decoder output from tg.video.decode.
    final class Sink: @unchecked Sendable {
        private let lock = NSLock()
        private var frames: [DecodedFrame] = []
        private var errors: [DecodeError] = []
        private let signal = DispatchSemaphore(value: 0)

        func frame(_ f: DecodedFrame) { lock.withLock { frames.append(f) }; signal.signal() }
        func error(_ e: DecodeError) { lock.withLock { errors.append(e) }; signal.signal() }

        /// Waits for n callbacks of either kind.
        func wait(_ n: Int = 1, timeout: TimeInterval = 5) -> Bool {
            for _ in 0..<n where signal.wait(timeout: .now() + timeout) == .timedOut { return false }
            return true
        }

        var decoded: [DecodedFrame] { lock.withLock { frames } }
        var failures: [DecodeError] { lock.withLock { errors } }
        func dropFrames() { lock.withLock { frames.removeAll() } }
    }

    private func makeDecoder(poolSize: Int = 8) -> (JPEGDecoder, Sink) {
        let sink = Sink()
        let d = JPEGDecoder(poolSize: poolSize, onFrame: { sink.frame($0) }, onError: { sink.error($0) })
        return (d, sink)
    }

    // MARK: Tests

    func testDecodes640x480Into420fWithTheFrameFields() {
        let (decoder, sink) = makeDecoder()
        decoder.submit(Self.assembled(Self.makeJPEG(width: 640, height: 480), id: 7, ts: 123_456),
                       ageProvider: { ts, _ in ts == 123_456 ? 42 : nil })
        XCTAssertTrue(sink.wait())
        let f = try! XCTUnwrap(sink.decoded.first)
        XCTAssertEqual(f.width, 640)
        XCTAssertEqual(f.height, 480)
        XCTAssertEqual(f.frameID, 7)
        XCTAssertEqual(f.captureTsMs, 123_456)
        XCTAssertEqual(f.ageAtDecodeMs, 42)
        XCTAssertGreaterThanOrEqual(f.decodedAtNs, f.completedAtNs)
        XCTAssertEqual(CVPixelBufferGetPixelFormatType(f.pixelBuffer), kCVPixelFormatType_420YpCbCr8BiPlanarFullRange)
        XCTAssertEqual(CVPixelBufferGetWidth(f.pixelBuffer), 640)
        XCTAssertNotNil(CVPixelBufferGetIOSurface(f.pixelBuffer), "the display layer needs IOSurface-backed buffers")
        XCTAssertTrue(sink.failures.isEmpty)
    }

    func testDecodedLumaFollowsThePicture() {
        // The first bar is white and the last is blue: luma near 255 on the left, near 29 on the right (BT.601).
        let (decoder, sink) = makeDecoder()
        decoder.submit(Self.assembled(Self.makeJPEG(width: 320, height: 240, quality: 0.95)), ageProvider: { _, _ in nil })
        XCTAssertTrue(sink.wait())
        let buffer = try! XCTUnwrap(sink.decoded.first).pixelBuffer
        CVPixelBufferLockBaseAddress(buffer, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
        let y = CVPixelBufferGetBaseAddressOfPlane(buffer, 0)!.assumingMemoryBound(to: UInt8.self)
        let stride = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0)
        let row = 40 * stride
        XCTAssertGreaterThan(Int(y[row + 10]), 220)
        XCTAssertLessThan(Int(y[row + 310]), 60)
    }

    func testEverySupportedSizeDecodes() {
        let (decoder, sink) = makeDecoder()
        for (i, size) in [(320, 240), (640, 480), (800, 600)].enumerated() {
            decoder.submit(Self.assembled(Self.makeJPEG(width: size.0, height: size.1), id: UInt16(i + 1)),
                           ageProvider: { _, _ in nil })
            XCTAssertTrue(sink.wait())
            XCTAssertEqual(sink.decoded.last?.width, size.0)
            XCTAssertEqual(sink.decoded.last?.height, size.1)
        }
        XCTAssertTrue(sink.failures.isEmpty)
    }

    func testUnsupportedSizeIsRejected() {
        let (decoder, sink) = makeDecoder()
        decoder.submit(Self.assembled(Self.makeJPEG(width: 400, height: 300)), ageProvider: { _, _ in nil })
        XCTAssertTrue(sink.wait())
        XCTAssertEqual(sink.failures, [.unsupportedSize(width: 400, height: 300)])
        XCTAssertEqual(decoder.snapshot().failed, 1)
    }

    func testDataWithoutAFrameHeaderIsBadHeader() {
        let (decoder, sink) = makeDecoder()
        decoder.submit(Self.assembled(Data([0xFF, 0xD8, 0xFF, 0xD9])), ageProvider: { _, _ in nil })
        XCTAssertTrue(sink.wait())
        XCTAssertEqual(sink.failures, [.badHeader])
    }

    func testPoolLimitIsExact() {
        // Two pooled buffers held by a consumer: the third frame is lost, never a new allocation.
        let (decoder, sink) = makeDecoder(poolSize: 2)
        for i in 1...3 {
            decoder.submit(Self.assembled(Self.makeJPEG(width: 320, height: 240, phase: i), id: UInt16(i)),
                           ageProvider: { _, _ in nil })
            XCTAssertTrue(sink.wait())
        }
        XCTAssertEqual(sink.decoded.count, 2)
        XCTAssertEqual(sink.failures, [.poolExhausted])
        // Releasing the held buffers frees the pool again.
        sink.dropFrames()
        decoder.submit(Self.assembled(Self.makeJPEG(width: 320, height: 240, phase: 4), id: 4), ageProvider: { _, _ in nil })
        XCTAssertTrue(sink.wait())
        XCTAssertEqual(sink.decoded.count, 1)
    }

    func testNewestFrameWinsTheSlot() {
        let (decoder, sink) = makeDecoder(poolSize: 32)            // large enough that no frame is lost to the pool
        let jpeg = Self.makeJPEG(width: 640, height: 480)
        for i in 1...20 { decoder.submit(Self.assembled(jpeg, id: UInt16(i)), ageProvider: { _, _ in nil }) }
        // The last frame submitted can never be replaced, so it is always decoded.
        let deadline = Date().addingTimeInterval(5)
        while Date() < deadline && sink.decoded.last?.frameID != 20 { Thread.sleep(forTimeInterval: 0.01) }
        XCTAssertEqual(sink.decoded.last?.frameID, 20)
        let s = decoder.snapshot()
        XCTAssertEqual(s.decoded + s.replaced, 20, "every frame is either decoded or replaced by a newer one")
        XCTAssertEqual(s.decoded, sink.decoded.count)
    }

    func testFallbackConversionMatchesBT601() throws {
        // The ImageIO path on its own: a mid-grey picture is Y 128, Cb 128, Cr 128.
        let ctx = CGContext(data: nil, width: 320, height: 240, bitsPerComponent: 8, bytesPerRow: 0,
                            space: CGColorSpaceCreateDeviceRGB(), bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue)!
        ctx.setFillColor(red: 128 / 255, green: 128 / 255, blue: 128 / 255, alpha: 1)
        ctx.fill(CGRect(x: 0, y: 0, width: 320, height: 240))
        var buffer: CVPixelBuffer?
        CVPixelBufferCreate(kCFAllocatorDefault, 320, 240, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
                            [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary, &buffer)
        let b = try XCTUnwrap(buffer)
        XCTAssertTrue(JPEGDecoder.convert(ctx.makeImage()!, into: b))
        CVPixelBufferLockBaseAddress(b, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(b, .readOnly) }
        let y = CVPixelBufferGetBaseAddressOfPlane(b, 0)!.assumingMemoryBound(to: UInt8.self)
        let c = CVPixelBufferGetBaseAddressOfPlane(b, 1)!.assumingMemoryBound(to: UInt8.self)
        XCTAssertEqual(Int(y[100]), 128, accuracy: 1)
        XCTAssertEqual(Int(c[100]), 128, accuracy: 1)
        XCTAssertEqual(Int(c[101]), 128, accuracy: 1)
    }

    /// Gate -1 check 6: a mean of 6 ms or less per 640 x 480 frame on the test iPhone. Instruments gives the final
    /// figure; this guards against a regression. Skipped in the simulator, which has no hardware decoder.
    func testDecodeTimeBudget() throws {
        #if targetEnvironment(simulator)
        throw XCTSkip("Decode time is measured on the iPhone only")
        #else
        let (decoder, sink) = makeDecoder()
        let jpegs = (0..<10).map { Self.makeJPEG(width: 640, height: 480, quality: 0.5, phase: $0) }
        for i in 0..<100 {
            decoder.submit(Self.assembled(jpegs[i % jpegs.count], id: UInt16(i + 1)), ageProvider: { _, _ in nil })
            XCTAssertTrue(sink.wait())
            sink.dropFrames()
        }
        let s = decoder.snapshot()
        XCTAssertEqual(s.decoded, 100)
        XCTAssertLessThanOrEqual(s.meanDecodeMs, 6.0, "mean decode \(s.meanDecodeMs) ms, fallback \(s.usingFallback)")
        #endif
    }
}
