import AVFoundation
import CoreVideo
import TopGunKit
import XCTest
@testable import TopGun

/// Gate -1, suite 6 (7.2): the phone recording. The kill-during-recording check (Gate -1 check 11) needs the whole
/// app and the mock drone, so it stays a manual step; these tests cover the writer itself.
final class LocalRecorderTests: XCTestCase {
    private var dir: URL!

    override func setUpWithError() throws {
        dir = FileManager.default.temporaryDirectory.appendingPathComponent("rec-\(UUID().uuidString)", isDirectory: true)
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        if LocalRecorder.freeMB(at: dir) < LocalRecorder.startFreeMB {
            throw XCTSkip("Less than \(LocalRecorder.startFreeMB) MB free on this device")
        }
    }

    override func tearDownWithError() throws {
        if let dir { try? FileManager.default.removeItem(at: dir) }
    }

    // MARK: Helpers

    /// An IOSurface-backed 420f buffer, like the decoder's, filled with one grey level.
    static func buffer(width: Int, height: Int, luma: UInt8) -> CVPixelBuffer {
        var b: CVPixelBuffer?
        let attrs = [kCVPixelBufferIOSurfacePropertiesKey: [:] as CFDictionary] as CFDictionary
        CVPixelBufferCreate(kCFAllocatorDefault, width, height, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange, attrs, &b)
        let buffer = b!
        CVPixelBufferLockBaseAddress(buffer, [])
        for plane in 0..<2 {
            let base = CVPixelBufferGetBaseAddressOfPlane(buffer, plane)!
            let bytes = CVPixelBufferGetBytesPerRowOfPlane(buffer, plane) * CVPixelBufferGetHeightOfPlane(buffer, plane)
            memset(base, plane == 0 ? Int32(luma) : 128, bytes)
        }
        CVPixelBufferUnlockBaseAddress(buffer, [])
        return buffer
    }

    static func frame(_ b: CVPixelBuffer, id: UInt16, ts: UInt32) -> DecodedFrame {
        let now = MonotonicClock.nowNs()
        return DecodedFrame(pixelBuffer: b, frameID: id, captureTsMs: ts, width: CVPixelBufferGetWidth(b),
                            height: CVPixelBufferGetHeight(b), completedAtNs: now, decodedAtNs: now, ageAtDecodeMs: 60)
    }

    /// Every state the recorder publishes, in order.
    final class StateLog: @unchecked Sendable {
        private let lock = NSLock()
        private var states: [RecorderState] = []
        private var task: Task<Void, Never>?

        init(_ recorder: LocalRecorder) {
            task = Task { [weak self] in
                for await s in recorder.states { self?.lock.withLock { self?.states.append(s) } }
            }
        }

        deinit { task?.cancel() }

        var all: [RecorderState] { lock.withLock { states } }

        /// Polls until a state matches, up to the timeout.
        func wait(timeout: TimeInterval = 10, for match: (RecorderState) -> Bool) async -> RecorderState? {
            let deadline = Date().addingTimeInterval(timeout)
            while Date() < deadline {
                if let s = all.last(where: match) { return s }
                try? await Task.sleep(nanoseconds: 10_000_000)
            }
            return nil
        }
    }

    /// Feeds frames at a pace the recorder's two-frame queue accepts.
    private func feed(_ recorder: LocalRecorder, buffers: [CVPixelBuffer], firstTs: UInt32, stepMs: UInt32,
                      firstID: UInt16 = 1) async {
        for (i, b) in buffers.enumerated() {
            recorder.consume(Self.frame(b, id: firstID &+ UInt16(i), ts: firstTs &+ UInt32(i) * stepMs))
            try? await Task.sleep(nanoseconds: 6_000_000)
        }
    }

    private func sampleCount(_ url: URL) async throws -> Int {
        let asset = AVURLAsset(url: url)
        let tracks = try await asset.loadTracks(withMediaType: .video)
        let track = try XCTUnwrap(tracks.first)
        let reader = try AVAssetReader(asset: asset)
        let output = AVAssetReaderTrackOutput(track: track, outputSettings: nil)
        reader.add(output)
        XCTAssertTrue(reader.startReading())
        var n = 0
        while let sample = output.copyNextSampleBuffer() {
            if CMSampleBufferGetNumSamples(sample) > 0 { n += 1 }
        }
        return n
    }

    /// idle or failed: the recorder has finished.
    static func isEnd(_ s: RecorderState) -> Bool {
        switch s {
        case .idle, .failed: return true
        case .recording, .finishing: return false
        }
    }

    private func recordingFile(_ log: StateLog) async -> URL? {
        guard case .recording(let file, _, _, _)? = await log.wait(for: { if case .recording = $0 { return true }; return false })
        else { return nil }
        return file
    }

    // MARK: Tests

    func testTenSecondsOfFramesGiveAPlayableFileOfTheRightLength() async throws {
        let recorder = LocalRecorder(directory: dir)
        let log = StateLog(recorder)
        recorder.start()
        let started = await recordingFile(log)
        let file = try XCTUnwrap(started)
        let buffers = (0..<8).map { Self.buffer(width: 320, height: 240, luma: UInt8(40 + $0 * 20)) }
        await feed(recorder, buffers: (0..<200).map { buffers[$0 % buffers.count] }, firstTs: 5_000, stepMs: 50)
        recorder.stop()
        let end = await log.wait(for: Self.isEnd)
        XCTAssertEqual(end, .idle)

        XCTAssertTrue(FileManager.default.fileExists(atPath: file.path))
        XCTAssertEqual(file.pathExtension, "mov")
        let asset = AVURLAsset(url: file)
        let duration = try await asset.load(.duration).seconds
        XCTAssertEqual(duration, 9.95, accuracy: 0.10, "200 frames, 50 ms apart: within 1 % of 10 s")
        let tracks = try await asset.loadTracks(withMediaType: .video)
        let track = try XCTUnwrap(tracks.first)
        let size = try await track.load(.naturalSize)
        XCTAssertEqual(size, CGSize(width: 320, height: 240))
        let formats = try await track.load(.formatDescriptions)
        let codec = formats.first.map { CMFormatDescriptionGetMediaSubType($0) }
        XCTAssertTrue(codec == kCMVideoCodecType_HEVC || codec == kCMVideoCodecType_H264)
        let samples = try await sampleCount(file)
        XCTAssertGreaterThanOrEqual(samples, 190, "a few frames may be skipped when the encoder is busy, not more")
    }

    func testStopBeforeTheFirstFrameIsNoFramesAndLeavesNoFile() async throws {
        let recorder = LocalRecorder(directory: dir)
        let log = StateLog(recorder)
        recorder.start()
        let started = await recordingFile(log)
        let file = try XCTUnwrap(started)
        recorder.stop()
        let end = await log.wait(for: Self.isEnd)
        XCTAssertEqual(end, .failed(.noFrames))
        XCTAssertFalse(FileManager.default.fileExists(atPath: file.path))
    }

    func testAProfileChangeContinuesInTheNextPart() async throws {
        let recorder = LocalRecorder(directory: dir)
        let log = StateLog(recorder)
        recorder.start()
        let started = await recordingFile(log)
        let file = try XCTUnwrap(started)
        let small = Self.buffer(width: 320, height: 240, luma: 90)
        let large = Self.buffer(width: 640, height: 480, luma: 150)
        await feed(recorder, buffers: Array(repeating: small, count: 40), firstTs: 0, stepMs: 50)
        await feed(recorder, buffers: Array(repeating: large, count: 40), firstTs: 2_000, stepMs: 50, firstID: 41)
        recorder.stop()
        _ = await log.wait(for: { $0 == .idle })
        let base = file.deletingPathExtension().lastPathComponent
        let part2 = dir.appendingPathComponent(base + "_p2.mov")
        XCTAssertTrue(FileManager.default.fileExists(atPath: file.path))
        XCTAssertTrue(FileManager.default.fileExists(atPath: part2.path))
        let tracks2 = try await AVURLAsset(url: part2).loadTracks(withMediaType: .video)
        let track2 = try XCTUnwrap(tracks2.first)
        let size2 = try await track2.load(.naturalSize)
        XCTAssertEqual(size2, CGSize(width: 640, height: 480))
    }

    func testTimestampsThatDoNotAdvanceAreSkippedAndTheClockWrapIsHandled() async throws {
        let recorder = LocalRecorder(directory: dir)
        let log = StateLog(recorder)
        recorder.start()
        let started = await recordingFile(log)
        let file = try XCTUnwrap(started)
        let b = Self.buffer(width: 320, height: 240, luma: 100)
        // The drone clock wraps between the second and third frame. Frames 4 and 5 do not advance and are skipped.
        let first = UInt32.max - 49
        let stamps: [UInt32] = [first, first &+ 25, first &+ 50, first &+ 50, first &+ 40, first &+ 100, first &+ 150]
        for (i, ts) in stamps.enumerated() {
            recorder.consume(Self.frame(b, id: UInt16(i + 1), ts: ts))
            try await Task.sleep(nanoseconds: 20_000_000)
        }
        recorder.stop()
        _ = await log.wait(for: { $0 == .idle })
        let samples = try await sampleCount(file)
        XCTAssertEqual(samples, 5)
    }

    func testFileBaseAndBitRates() {
        var c = DateComponents()
        c.year = 2026; c.month = 12; c.day = 10; c.hour = 14; c.minute = 30; c.second = 5
        c.timeZone = .current
        let date = Calendar(identifier: .gregorian).date(from: c)!
        XCTAssertEqual(LocalRecorder.fileBase(date), "TG_20261210_143005")
        XCTAssertEqual(LocalRecorder.bitRate(width: 320), 1_500_000)
        XCTAssertEqual(LocalRecorder.bitRate(width: 640), 4_000_000)
        XCTAssertEqual(LocalRecorder.bitRate(width: 800), 6_000_000)
    }

    func testRecordingsListsMoviesNewestFirstAndDeleteTakesTheSidecar() throws {
        let recorder = LocalRecorder(directory: dir)
        let older = dir.appendingPathComponent("TG_20260101_000000.mov")
        let newer = dir.appendingPathComponent("TG_20260102_000000.mov")
        try Data([0]).write(to: older)
        try Data([0]).write(to: newer)
        try FileManager.default.setAttributes([.creationDate: Date(timeIntervalSinceNow: -100)], ofItemAtPath: older.path)
        let sidecar = dir.appendingPathComponent("TG_20260102_000000.json")
        try Data("{}\n".utf8).write(to: sidecar)
        XCTAssertEqual(recorder.recordings().map(\.lastPathComponent), [newer.lastPathComponent, older.lastPathComponent])
        try recorder.delete(newer)
        XCTAssertFalse(FileManager.default.fileExists(atPath: sidecar.path))
        XCTAssertEqual(recorder.recordings().count, 1)
    }
}
