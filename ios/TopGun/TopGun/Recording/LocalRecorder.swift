import AVFoundation
import CoreMedia
import Foundation
import os
import UIKit

enum RecorderError: Error, Equatable, Sendable {
    case storageLow(freeMB: Int)       // under 500 MB at start, or under 200 MB while recording
    case writerSetupFailed(code: Int)
    case writerFailed(code: Int)       // AVAssetWriter.status == .failed
    case noFrames                      // stopped before the first frame. The empty file is deleted.
    case saveToPhotosFailed(code: Int)
}

enum RecorderState: Equatable, Sendable {
    case idle
    case recording(file: URL, seconds: Double, frames: Int, skipped: Int)
    case finishing
    case failed(RecorderError)
}

/// The iPhone recording (D10, 6.4): QuickTime, HEVC (H.264 High when HEVC is refused), 2 s fragments, no audio.
/// All state on the serial queue `tg.record`.
final class LocalRecorder: FrameConsumer, @unchecked Sendable {
    static let startFreeMB = 500, stopFreeMB = 200

    let states: AsyncStream<RecorderState>
    private let statesOut: AsyncStream<RecorderState>.Continuation
    private let queue = DispatchQueue(label: "tg.record", qos: .utility)
    private let directory: URL
    private let waiting = OSAllocatedUnfairLock(initialState: 0)

    // Only on `queue`.
    private var active = false
    private var baseName = ""
    private var part = 1
    private var file: URL?
    private var writer: AVAssetWriter?
    private var input: AVAssetWriterInput?
    private var adaptor: AVAssetWriterInputPixelBufferAdaptor?
    private var size = CGSize.zero
    private var firstTsMs: UInt32?
    private var lastPtsMs: Int64 = -1
    private var frames = 0, skipped = 0
    private var bitRateScale = 1.0
    private var pendingScale = 1.0
    private var lastStateNs: UInt64 = 0
    private var lastSpaceCheckNs: UInt64 = 0
    private var startedAtNs: UInt64 = 0

    init(directory: URL) {
        self.directory = directory
        (states, statesOut) = AsyncStream.makeStream(of: RecorderState.self, bufferingPolicy: .bufferingNewest(4))
    }

    static func defaultDirectory() -> URL {
        let docs = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first
            ?? URL(fileURLWithPath: NSTemporaryDirectory())
        return docs.appendingPathComponent("Recordings", isDirectory: true)
    }

    /// The base name of the current or last recording, for the FlightLog sidecar.
    func currentBaseName() -> String { baseNameCopy.withLock { $0 } }
    private let baseNameCopy = OSAllocatedUnfairLock(initialState: "")

    /// idle or failed -> recording, or failed(.storageLow).
    func start() {
        queue.async { [self] in
            guard !active else { return }
            let free = Self.freeMB(at: directory)
            guard free >= Self.startFreeMB else {
                statesOut.yield(.failed(.storageLow(freeMB: free)))
                return
            }
            try? FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
            baseName = Self.fileBase(Date())
            let name = baseName
            baseNameCopy.withLock { $0 = name }
            part = 1
            bitRateScale = pendingScale
            active = true
            frames = 0
            skipped = 0
            startedAtNs = MonotonicClock.nowNs()
            file = directory.appendingPathComponent(baseName + ".mov")
            publish(force: true)
        }
    }

    /// recording -> finishing -> idle.
    func stop() {
        queue.async { [self] in finish(next: nil) }
    }

    /// Hops to tg.record. Dropped when 2 frames already wait.
    func consume(_ frame: DecodedFrame) {
        let accepted = waiting.withLock { n -> Bool in
            guard n < 2 else { return false }
            n += 1
            return true
        }
        guard accepted else { return }
        queue.async { [self] in
            waiting.withLock { $0 -= 1 }
            append(frame)
        }
    }

    /// 1.0 or 0.5, from DegradePolicy. Applies from the next file.
    func setBitRateScale(_ s: Double) { queue.async { [self] in pendingScale = s } }

    func saveToPhotos(_ file: URL) async throws {
        let target = SaveTarget()
        try await withCheckedThrowingContinuation { (cont: CheckedContinuation<Void, Error>) in
            target.done = { error in
                if let error { cont.resume(throwing: RecorderError.saveToPhotosFailed(code: (error as NSError).code)) }
                else { cont.resume() }
            }
            Task { @MainActor in
                UISaveVideoAtPathToSavedPhotosAlbum(file.path, target,
                                                    #selector(SaveTarget.video(_:didFinishSavingWithError:contextInfo:)), nil)
            }
        }
    }

    /// Newest first.
    func recordings() -> [URL] {
        let keys: [URLResourceKey] = [.creationDateKey]
        let files = (try? FileManager.default.contentsOfDirectory(at: directory, includingPropertiesForKeys: keys)) ?? []
        return files.filter { $0.pathExtension == "mov" }.sorted {
            let a = (try? $0.resourceValues(forKeys: [.creationDateKey]).creationDate) ?? .distantPast
            let b = (try? $1.resourceValues(forKeys: [.creationDateKey]).creationDate) ?? .distantPast
            return a > b
        }
    }

    func delete(_ file: URL) throws {
        try FileManager.default.removeItem(at: file)
        let sidecar = file.deletingPathExtension().appendingPathExtension("json")
        if FileManager.default.fileExists(atPath: sidecar.path) { try FileManager.default.removeItem(at: sidecar) }
    }

    // MARK: Writer

    private func append(_ frame: DecodedFrame) {
        guard active else { return }
        let now = MonotonicClock.nowNs()
        if now - lastSpaceCheckNs > 5_000_000_000 {
            lastSpaceCheckNs = now
            let free = Self.freeMB(at: directory)
            if free < Self.stopFreeMB { finish(next: .failed(.storageLow(freeMB: free))); return }
        }
        let frameSize = CGSize(width: frame.width, height: frame.height)
        if writer != nil && frameSize != size {
            // The drone changed profile: finish this file and continue in the next part.
            finishWriter()
            part += 1
            file = directory.appendingPathComponent("\(baseName)_p\(part).mov")
        }
        if writer == nil {
            if let e = setupWriter(size: frameSize) { finish(next: .failed(e)); return }
        }
        guard let writer, let input, let adaptor else { return }
        if writer.status == .failed {
            finish(next: .failed(.writerFailed(code: (writer.error as NSError?)?.code ?? -1)))
            return
        }
        let first = firstTsMs ?? frame.captureTsMs
        if firstTsMs == nil {
            firstTsMs = first
            writer.startSession(atSourceTime: .zero)
        }
        let pts = Int64(frame.captureTsMs &- first)                  // 32-bit wrap handled by the subtraction
        guard pts > lastPtsMs else { return }                         // not later than the previous one: skipped
        guard input.isReadyForMoreMediaData else {
            skipped += 1
            return
        }
        if adaptor.append(frame.pixelBuffer, withPresentationTime: CMTime(value: pts, timescale: 1000)) {
            lastPtsMs = pts
            frames += 1
        } else if writer.status == .failed {
            finish(next: .failed(.writerFailed(code: (writer.error as NSError?)?.code ?? -1)))
            return
        }
        publish(force: false)
    }

    private func setupWriter(size s: CGSize) -> RecorderError? {
        guard let file else { return .writerSetupFailed(code: -1) }
        let w: AVAssetWriter
        do { w = try AVAssetWriter(outputURL: file, fileType: .mov) } catch {
            return .writerSetupFailed(code: (error as NSError).code)
        }
        w.movieFragmentInterval = CMTime(seconds: 2, preferredTimescale: 600)
        let bits = Self.bitRate(width: Int(s.width)) * bitRateScale
        let compression: [String: Any] = [
            AVVideoAverageBitRateKey: Int(bits),
            AVVideoMaxKeyFrameIntervalDurationKey: 1.0,
            AVVideoExpectedSourceFrameRateKey: 20,
        ]
        var settings: [String: Any] = [
            AVVideoCodecKey: AVVideoCodecType.hevc, AVVideoWidthKey: Int(s.width), AVVideoHeightKey: Int(s.height),
            AVVideoCompressionPropertiesKey: compression,
        ]
        if !w.canApply(outputSettings: settings, forMediaType: .video) {
            var h264 = compression
            h264[AVVideoProfileLevelKey] = AVVideoProfileLevelH264HighAutoLevel
            settings[AVVideoCodecKey] = AVVideoCodecType.h264
            settings[AVVideoCompressionPropertiesKey] = h264
        }
        let i = AVAssetWriterInput(mediaType: .video, outputSettings: settings)
        i.expectsMediaDataInRealTime = true
        guard w.canAdd(i) else { return .writerSetupFailed(code: -2) }
        w.add(i)
        let a = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: i, sourcePixelBufferAttributes: nil)
        guard w.startWriting() else { return .writerSetupFailed(code: (w.error as NSError?)?.code ?? -3) }
        writer = w; input = i; adaptor = a; size = s
        firstTsMs = nil
        lastPtsMs = -1
        return nil
    }

    private func finishWriter() {
        guard let writer, let input else { return }
        input.markAsFinished()
        let done = DispatchSemaphore(value: 0)
        writer.finishWriting { done.signal() }
        done.wait()                                                    // on tg.record only, never on the main thread
        self.writer = nil; self.input = nil; self.adaptor = nil
    }

    private func finish(next: RecorderState?) {
        guard active else { return }
        active = false
        statesOut.yield(.finishing)
        let hadFrames = frames > 0
        if writer != nil { finishWriter() }
        if !hadFrames, let file { try? FileManager.default.removeItem(at: file) }
        statesOut.yield(next ?? (hadFrames ? .idle : .failed(.noFrames)))
    }

    private func publish(force: Bool) {
        let now = MonotonicClock.nowNs()
        guard force || now - lastStateNs >= 1_000_000_000, let file else { return }
        lastStateNs = now
        statesOut.yield(.recording(file: file, seconds: Double(now - startedAtNs) / 1e9, frames: frames, skipped: skipped))
    }

    // MARK: Helpers

    /// 320 x 240: 1.5 Mbit/s. 640 x 480: 4 Mbit/s. 800 x 600: 6 Mbit/s.
    static func bitRate(width: Int) -> Double {
        switch width {
        case ...320: return 1_500_000
        case ...640: return 4_000_000
        default: return 6_000_000
        }
    }

    static func fileBase(_ d: Date) -> String {
        let f = DateFormatter()
        f.locale = Locale(identifier: "en_US_POSIX")
        f.timeZone = .current
        f.dateFormat = "yyyyMMdd_HHmmss"
        return "TG_" + f.string(from: d)
    }

    static func freeMB(at url: URL) -> Int {
        let probe = FileManager.default.fileExists(atPath: url.path) ? url : url.deletingLastPathComponent()
        let v = try? probe.resourceValues(forKeys: [.volumeAvailableCapacityForImportantUsageKey])
        return Int((v?.volumeAvailableCapacityForImportantUsage ?? 0) / 1_048_576)
    }
}

/// Target of UISaveVideoAtPathToSavedPhotosAlbum.
private final class SaveTarget: NSObject, @unchecked Sendable {
    var done: ((Error?) -> Void)?
    private var keepAlive: SaveTarget?
    override init() {
        super.init()
        keepAlive = self
    }
    @objc func video(_ path: String, didFinishSavingWithError error: Error?, contextInfo: UnsafeMutableRawPointer?) {
        done?(error)
        keepAlive = nil
    }
}
