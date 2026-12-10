import CoreGraphics
import CoreVideo
import ImageIO
import TopGunKit
import XCTest
@testable import TopGun

/// Reads the recorded clips of `TopGunTests/Fixtures` (see Fixtures/README.md). With no clips the clip tests skip,
/// so the suite stays green on a fresh checkout; Gate -1 needs the clips in place.
enum Fixtures {
    struct TrackerClip: Decodable {
        struct Frame: Decodable { var file: String; var visible: Bool; var box: [Double]? }
        var fps: Double
        var kind: String                        // "person" or "object"
        var occlusion: Bool                     // true: a full occlusion starts at the first frame with visible false
        var select: [Double]?                   // tap point x, y
        var selectBox: [Double]?                // or a dragged box x, y, w, h
        var frames: [Frame]
    }

    struct HandClip: Decodable {
        struct Event: Decodable {
            var gesture: String                 // "openPalm", "fist", "pointUp", "pointDown", "thumbLeft", ...
            var startMs: Double; var endMs: Double
            enum CodingKeys: String, CodingKey { case gesture = "class", startMs, endMs }
        }
        var fps: Double
        var distanceM: Double?
        var activity: Bool                      // true: ordinary activity, no gesture is meant
        var events: [Event]
        var frames: [String]                    // frame i is at i * 1000 / fps ms
    }

    static var root: URL? {
        Bundle(for: JPEGDecoderTests.self).url(forResource: "Fixtures", withExtension: nil)
    }

    /// Every clip folder under Fixtures/<group>, with its manifest.
    static func clips<T: Decodable>(_ group: String, as: T.Type) throws -> [(URL, T)] {
        guard let dir = root?.appendingPathComponent(group, isDirectory: true),
              let names = try? FileManager.default.contentsOfDirectory(atPath: dir.path) else { return [] }
        return try names.sorted().compactMap { name -> (URL, T)? in
            let folder = dir.appendingPathComponent(name, isDirectory: true)
            let manifest = folder.appendingPathComponent("clip.json")
            guard FileManager.default.fileExists(atPath: manifest.path) else { return nil }
            return (folder, try JSONDecoder().decode(T.self, from: Data(contentsOf: manifest)))
        }
    }

    /// Any JPEG to a BGRA buffer, for Vision paths that do not go through the drone decoder.
    static func bgra(_ jpeg: Data) -> CVPixelBuffer? {
        guard let src = CGImageSourceCreateWithData(jpeg as CFData, nil),
              let image = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
        var b: CVPixelBuffer?
        let attrs = [kCVPixelBufferIOSurfacePropertiesKey: [:] as CFDictionary,
                     kCVPixelBufferCGImageCompatibilityKey: true, kCVPixelBufferCGBitmapContextCompatibilityKey: true]
            as CFDictionary
        CVPixelBufferCreate(kCFAllocatorDefault, image.width, image.height, kCVPixelFormatType_32BGRA, attrs, &b)
        guard let buffer = b else { return nil }
        CVPixelBufferLockBaseAddress(buffer, [])
        defer { CVPixelBufferUnlockBaseAddress(buffer, []) }
        guard let ctx = CGContext(data: CVPixelBufferGetBaseAddress(buffer), width: image.width, height: image.height,
                                  bitsPerComponent: 8, bytesPerRow: CVPixelBufferGetBytesPerRow(buffer),
                                  space: CGColorSpaceCreateDeviceRGB(),
                                  bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue
                                      | CGBitmapInfo.byteOrder32Little.rawValue) else { return nil }
        ctx.draw(image, in: CGRect(x: 0, y: 0, width: image.width, height: image.height))
        return buffer
    }

    static func percentile(_ v: [Double], _ p: Double) -> Double {
        guard !v.isEmpty else { return .nan }
        let s = v.sorted()
        return s[min(s.count - 1, max(0, Int((Double(s.count - 1) * p).rounded())))]
    }
}

/// Gate -1 vision checks 1 to 3 (7.2) and the threshold check of 6.6: replays recorded 640 x 480 clips through the
/// production decoder and `ObjectTracker` at the clip's frame rate.
final class ObjectTrackerClipTests: XCTestCase {
    /// What the tracker reported for one clip.
    final class Record: @unchecked Sendable {
        private let lock = NSLock()
        private var observations: [UInt32: TrackObservation] = [:]     // by captureTsMs, which is the frame index
        private var lostAtNs: UInt64?
        func observe(_ o: TrackObservation) { lock.withLock { observations[o.captureTsMs] = o } }
        func lost() { lock.withLock { if lostAtNs == nil { lostAtNs = MonotonicClock.nowNs() } } }
        var byFrame: [UInt32: TrackObservation] { lock.withLock { observations } }
        var lostAt: UInt64? { lock.withLock { lostAtNs } }
    }

    struct Result {
        var clip: Fixtures.TrackerClip
        var observations: [UInt32: TrackObservation]
        var frameShownAtNs: [UInt64]
        var lostAtNs: UInt64?
    }

    /// Decodes every frame first, then feeds the tracker in real time, because loss is timed on the phone clock.
    private func replay(_ folder: URL, _ clip: Fixtures.TrackerClip) throws -> Result {
        let sink = JPEGDecoderTests.Sink()
        let decoder = JPEGDecoder(poolSize: 4, onFrame: { sink.frame($0) }, onError: { sink.error($0) })
        var buffers: [CVPixelBuffer] = []
        for (i, f) in clip.frames.enumerated() {
            let jpeg = try Data(contentsOf: folder.appendingPathComponent(f.file))
            decoder.submit(JPEGDecoderTests.assembled(jpeg, id: UInt16(i + 1), ts: UInt32(i)), ageProvider: { _, _ in 80 })
            XCTAssertTrue(sink.wait(), "decode of \(f.file)")
            XCTAssertTrue(sink.failures.isEmpty, "\(f.file): \(sink.failures)")
            // Copy out of the decoder's small pool so every frame can be held.
            guard let d = sink.decoded.last, let copy = Self.copy(d.pixelBuffer) else { throw XCTSkip("bad frame") }
            buffers.append(copy)
            sink.dropFrames()
        }

        let record = Record()
        let tracker = ObjectTracker(onObservation: { record.observe($0) }, onLost: { record.lost() })
        if let p = clip.select, p.count == 2 {
            tracker.select(atX: p[0], y: p[1])
        } else if let b = clip.selectBox, b.count == 4 {
            tracker.select(box: NormalizedRect(x: b[0], y: b[1], width: b[2], height: b[3]))
        } else {
            XCTFail("clip has neither select nor selectBox")
        }
        let periodNs = UInt64(1e9 / clip.fps)
        let start = MonotonicClock.nowNs()
        var shown: [UInt64] = []
        for (i, b) in buffers.enumerated() {
            let due = start + UInt64(i) * periodNs
            let now = MonotonicClock.nowNs()
            if due > now { Thread.sleep(forTimeInterval: Double(due - now) / 1e9) }
            let at = MonotonicClock.nowNs()
            shown.append(at)
            tracker.consume(DecodedFrame(pixelBuffer: b, frameID: UInt16(i + 1), captureTsMs: UInt32(i),
                                         width: CVPixelBufferGetWidth(b), height: CVPixelBufferGetHeight(b),
                                         completedAtNs: at, decodedAtNs: at, ageAtDecodeMs: 80))
            tracker.queue.sync {}                                     // the frame is processed before the next one
        }
        return Result(clip: clip, observations: record.byFrame, frameShownAtNs: shown, lostAtNs: record.lostAt)
    }

    static func copy(_ src: CVPixelBuffer) -> CVPixelBuffer? {
        var dst: CVPixelBuffer?
        CVPixelBufferCreate(kCFAllocatorDefault, CVPixelBufferGetWidth(src), CVPixelBufferGetHeight(src),
                            CVPixelBufferGetPixelFormatType(src),
                            [kCVPixelBufferIOSurfacePropertiesKey: [:] as CFDictionary] as CFDictionary, &dst)
        guard let dst, JPEGDecoder.copy420(from: src, to: dst) else { return nil }
        return dst
    }

    private func results() throws -> [Result] {
        let clips = try Fixtures.clips("tracker", as: Fixtures.TrackerClip.self)
        if clips.isEmpty { throw XCTSkip("No tracker clips in Fixtures/tracker. See Fixtures/README.md.") }
        return try clips.map { try replay($0.0, $0.1) }
    }

    // MARK: Checks

    /// Check 1: track valid on 95 % of the visible frames or more. Person re-seed keeps the box height within 10 % of
    /// the hand-labelled height.
    func testHoldClips() throws {
        let held = try results().filter { !$0.clip.occlusion }
        if held.isEmpty { throw XCTSkip("No hold clips") }
        for r in held {
            let visible = r.clip.frames.indices.filter { r.clip.frames[$0].visible }
            let valid = visible.filter { (r.observations[UInt32($0)]?.confidence ?? 0) >= 0.3 }
            let share = Double(valid.count) / Double(max(1, visible.count))
            XCTAssertGreaterThanOrEqual(share, 0.95, "track valid on \(Int(share * 100)) % of visible frames")
            if r.clip.kind == "person" {
                let errors: [Double] = visible.compactMap { i in
                    guard let label = r.clip.frames[i].box, label.count == 4, label[3] > 0,
                          let o = r.observations[UInt32(i)] else { return nil }
                    return abs(o.box.height - label[3]) / label[3]
                }
                if !errors.isEmpty {
                    XCTAssertLessThanOrEqual(Fixtures.percentile(errors, 0.5), 0.10, "median box height error")
                }
            }
        }
    }

    /// Check 2: `lost` within 300 ms of the occlusion, and no lock onto something else meanwhile.
    func testOcclusionClips() throws {
        let occluded = try results().filter { $0.clip.occlusion }
        if occluded.isEmpty { throw XCTSkip("No occlusion clips") }
        for r in occluded {
            guard let first = r.clip.frames.firstIndex(where: { !$0.visible }) else {
                XCTFail("occlusion clip without an occluded frame")
                continue
            }
            let lostAt = try XCTUnwrap(r.lostAtNs, "the tracker never reported lost")
            let delayMs = Double(Int64(bitPattern: lostAt &- r.frameShownAtNs[first])) / 1e6
            XCTAssertLessThanOrEqual(delayMs, 300, "lost \(delayMs) ms after the occlusion")
            let confident = (first..<r.clip.frames.count).filter { (r.observations[UInt32($0)]?.confidence ?? 0) >= 0.5 }
            XCTAssertTrue(confident.isEmpty, "confident observations while occluded at frames \(confident)")
        }
    }

    /// Check 3: on these clips, 0.3 and 0.5 separate held and lost targets. If not, the thresholds change before any
    /// flight. The printed percentiles are what the retune starts from.
    func testConfidenceThresholdsSeparateHeldAndLost() throws {
        var held: [Double] = [], lost: [Double] = []
        for r in try results() {
            for (i, f) in r.clip.frames.enumerated() {
                guard let o = r.observations[UInt32(i)] else { continue }
                if f.visible { held.append(o.confidence) } else { lost.append(o.confidence) }
            }
        }
        print("tracker confidence, held: p5 \(Fixtures.percentile(held, 0.05)) p50 \(Fixtures.percentile(held, 0.5)); "
              + "lost: p50 \(Fixtures.percentile(lost, 0.5)) p95 \(Fixtures.percentile(lost, 0.95))")
        XCTAssertFalse(held.isEmpty)
        XCTAssertGreaterThanOrEqual(Fixtures.percentile(held, 0.05), 0.3, "held frames fall below the lost threshold")
        XCTAssertGreaterThanOrEqual(Fixtures.percentile(held, 0.5), 0.5, "held frames rarely reach the green threshold")
        if !lost.isEmpty {
            XCTAssertLessThan(Fixtures.percentile(lost, 0.9), 0.3, "occluded frames stay above the lost threshold")
        }
    }

    /// Runs without clips: the tap mapping of TrackingOverlayView.
    func testTapMappingUsesTheVideoRect() {
        let rect = CGRect(x: 100, y: 0, width: 640, height: 480)
        let p = TrackingOverlayView.normalise(CGPoint(x: 420, y: 120), in: rect)
        XCTAssertEqual(p?.x ?? -1, 0.5, accuracy: 1e-9)
        XCTAssertEqual(p?.y ?? -1, 0.25, accuracy: 1e-9)
        XCTAssertNil(TrackingOverlayView.normalise(CGPoint(x: 50, y: 120), in: rect), "outside the picture")
        let box = TrackingOverlayView.normaliseBox(from: CGPoint(x: 740, y: 480), to: CGPoint(x: 580, y: 240), in: rect)
        XCTAssertEqual(box, NormalizedRect(x: 0.75, y: 0.5, width: 0.25, height: 0.5))
        XCTAssertNil(TrackingOverlayView.normaliseBox(from: CGPoint(x: 200, y: 200), to: CGPoint(x: 205, y: 203), in: rect))
    }
}
