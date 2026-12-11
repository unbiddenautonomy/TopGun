import CoreVideo
import Foundation
import os
import TopGunKit

struct VideoStats: Equatable, Sendable {
    var receiver = VideoReceiverStats(); var decoder = DecoderStats()
    var lastFrameAgeMs: Double?; var staleForVision = 0; var visionDivided = 0
    var width = 0, height = 0
}

/// Owns VideoReceiver and JPEGDecoder and fans decoded frames out to display, recorder, then Vision (6.4).
/// The consumer slots sit under one unfair lock, which is never held while a consumer runs.
final class VideoPipeline: @unchecked Sendable {
    private final class Router: @unchecked Sendable { weak var pipeline: VideoPipeline? }

    private struct Slots: @unchecked Sendable {
        var display: FrameConsumer?, recorder: FrameConsumer?, tracker: FrameConsumer?, droneFeedGestures: FrameConsumer?
        var divider = 1, eligibleCount = 0, staleForVision = 0, visionDivided = 0
        var lastFrameAgeMs: Double?, width = 0, height = 0
        var onStaleFrame: (@Sendable () -> Void)?, onDecodeError: (@Sendable (DecodeError) -> Void)?
        var sessionID: UInt16?
    }

    private let receiver: VideoReceiver
    private let decoder: JPEGDecoder
    private let slots = OSAllocatedUnfairLock(uncheckedState: Slots())

    init(link: DroneLink) {
        let router = Router()
        let decoder = JPEGDecoder(onFrame: { f in router.pipeline?.fanOut(f) },
                                  onError: { e in router.pipeline?.decodeFailed(e) })
        self.decoder = decoder
        receiver = VideoReceiver(onFrame: { [weak link] frame in
            decoder.submit(frame, ageProvider: { ts, now in link?.frameAgeMs(captureTsMs: ts, nowNs: now) })
        })
        router.pipeline = self
    }

    func start() async throws -> UInt16 { try await receiver.start() }

    func setSession(_ sessionID: UInt16?) {
        let changed = slots.withLockUnchecked { s -> Bool in
            defer { s.sessionID = sessionID }
            return s.sessionID != sessionID
        }
        receiver.setSession(sessionID)
        if changed { decoder.reset() }
    }

    func stop() { receiver.stop() }

    func setDisplay(_ c: FrameConsumer?) { slots.withLockUnchecked { $0.display = c } }
    func setRecorder(_ c: FrameConsumer?) { slots.withLockUnchecked { $0.recorder = c } }
    func setTracker(_ c: FrameConsumer?) { slots.withLockUnchecked { $0.tracker = c } }
    func setDroneFeedGestures(_ c: FrameConsumer?) { slots.withLockUnchecked { $0.droneFeedGestures = c } }
    func setVisionDivider(_ n: Int) { slots.withLockUnchecked { $0.divider = n == 2 ? 2 : 1 } }
    func setPoolSize(_ n: Int) { decoder.setPoolSize(n) }

    var onStaleFrame: (@Sendable () -> Void)? {
        get { slots.withLockUnchecked { $0.onStaleFrame } }
        set { slots.withLockUnchecked { $0.onStaleFrame = newValue } }
    }
    var onDecodeError: (@Sendable (DecodeError) -> Void)? {
        get { slots.withLockUnchecked { $0.onDecodeError } }
        set { slots.withLockUnchecked { $0.onDecodeError = newValue } }
    }

    func snapshot() -> VideoStats {
        let s = slots.withLockUnchecked { $0 }
        return VideoStats(receiver: receiver.snapshot(), decoder: decoder.snapshot(), lastFrameAgeMs: s.lastFrameAgeMs,
                          staleForVision: s.staleForVision, visionDivided: s.visionDivided, width: s.width, height: s.height)
    }

    /// On tg.video.decode. Display and recorder get every frame. Vision gets a frame only when its age is known and is
    /// 250 ms or less; with divider 2, every second eligible frame is withheld too.
    private func fanOut(_ frame: DecodedFrame) {
        let plan = slots.withLockUnchecked { s -> (FrameConsumer?, FrameConsumer?, [FrameConsumer], (@Sendable () -> Void)?) in
            s.lastFrameAgeMs = frame.ageAtDecodeMs
            s.width = frame.width
            s.height = frame.height
            var vision: [FrameConsumer] = []
            var stale: (@Sendable () -> Void)?
            if let age = frame.ageAtDecodeMs, age <= Double(Timing.frameAgeMax) {
                s.eligibleCount &+= 1
                if s.divider == 2 && s.eligibleCount % 2 == 0 {
                    s.visionDivided += 1
                } else {
                    vision = [s.tracker, s.droneFeedGestures].compactMap { $0 }
                }
            } else {
                s.staleForVision += 1
                stale = s.onStaleFrame
            }
            return (s.display, s.recorder, vision, stale)
        }
        plan.0?.consume(frame)
        plan.1?.consume(frame)
        for v in plan.2 { v.consume(frame) }
        plan.3?()
    }

    private func decodeFailed(_ e: DecodeError) {
        let handler = slots.withLockUnchecked { $0.onDecodeError }
        handler?(e)
    }
}
