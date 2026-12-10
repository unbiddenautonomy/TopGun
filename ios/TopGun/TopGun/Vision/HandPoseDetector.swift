import CoreVideo
import Foundation
import os
import TopGunKit
import Vision

struct HandStats: Equatable, Sendable { var frames = 0, skipped = 0, visionErrors = 0; var meanVisionMs = 0.0 }

/// VNDetectHumanHandPoseRequest with two hands, so a second hand can veto (6.7). Runs on the hand queue it is given,
/// which is the front camera's `tg.vision.hand`.
final class HandPoseDetector: FrameConsumer, @unchecked Sendable {
    private let queue: DispatchQueue
    private let onFrame: @Sendable (HandFrame) -> Void
    private let request: VNDetectHumanHandPoseRequest = {
        let r = VNDetectHumanHandPoseRequest()
        r.maximumHandCount = 2
        return r
    }()
    private let stats = OSAllocatedUnfairLock(initialState: HandStats())
    private let paused = OSAllocatedUnfairLock(initialState: false)
    private struct Slot: @unchecked Sendable { var frame: DecodedFrame? }
    private let droneSlot = OSAllocatedUnfairLock(uncheckedState: Slot())

    init(queue: DispatchQueue, onFrame: @escaping @Sendable (HandFrame) -> Void) {
        self.queue = queue
        self.onFrame = onFrame
    }

    /// Front camera path, already on tg.vision.hand.
    func analyse(_ buffer: CVPixelBuffer, atNs: UInt64) {
        guard !paused.withLock({ $0 }) else { return }
        run(buffer, camera: .front, atNs: atNs)
    }

    /// Drone-feed path. Depth-1 slot, newest wins.
    func consume(_ frame: DecodedFrame) {
        guard !paused.withLock({ $0 }) else { return }
        let replaced = droneSlot.withLockUnchecked { s -> Bool in
            defer { s.frame = frame }
            return s.frame != nil
        }
        if replaced { stats.withLock { $0.skipped += 1 } }
        queue.async { [weak self] in
            guard let self else { return }
            let next = self.droneSlot.withLockUnchecked { s -> DecodedFrame? in
                defer { s.frame = nil }
                return s.frame
            }
            if let next { self.run(next.pixelBuffer, camera: .droneFeed, atNs: next.decodedAtNs) }
        }
    }

    /// DegradePolicy.
    func setPaused(_ p: Bool) { paused.withLock { $0 = p } }

    func snapshot() -> HandStats { stats.withLock { $0 } }

    private func run(_ buffer: CVPixelBuffer, camera: GestureCamera, atNs: UInt64) {
        let start = MonotonicClock.nowNs()
        let handler = VNImageRequestHandler(cvPixelBuffer: buffer, orientation: .up, options: [:])
        do {
            try handler.perform([request])
        } catch {
            stats.withLock { $0.visionErrors += 1 }
            onFrame(HandFrame(hands: [], camera: camera, atNs: atNs))
            return
        }
        let aspect = Double(CVPixelBufferGetWidth(buffer)) / Double(max(1, CVPixelBufferGetHeight(buffer)))
        let hands = (request.results ?? []).compactMap { Self.pose($0, aspect: aspect) }
        let ms = Double(MonotonicClock.nowNs() - start) / 1_000_000
        stats.withLock { s in
            s.frames += 1
            s.meanVisionMs += (ms - s.meanVisionMs) * 0.05
        }
        onFrame(HandFrame(hands: hands, camera: camera, atNs: atNs))
    }

    private static let jointNames: [VNHumanHandPoseObservation.JointName] = [
        .wrist, .thumbCMC, .thumbMP, .thumbIP, .thumbTip, .indexMCP, .indexPIP, .indexDIP, .indexTip,
        .middleMCP, .middlePIP, .middleDIP, .middleTip, .ringMCP, .ringPIP, .ringDIP, .ringTip,
        .littleMCP, .littlePIP, .littleDIP, .littleTip,
    ]

    /// x = vision.x * width / height, y = 1 - vision.y. A missing joint gets confidence 0, so the classifier rejects it.
    static func pose(_ o: VNHumanHandPoseObservation, aspect: Double) -> HandPose? {
        guard let all = try? o.recognizedPoints(.all) else { return nil }
        var points: [Point2] = []
        var conf: [Double] = []
        for name in jointNames {
            if let p = all[name] {
                points.append(Point2(x: Double(p.location.x) * aspect, y: 1 - Double(p.location.y)))
                conf.append(Double(p.confidence))
            } else {
                points.append(Point2(x: 0, y: 0))
                conf.append(0)
            }
        }
        let chirality: Chirality
        switch o.chirality {
        case .left: chirality = .left
        case .right: chirality = .right
        default: chirality = .unknown
        }
        return HandPose(points: points, confidences: conf, chirality: chirality)
    }
}
