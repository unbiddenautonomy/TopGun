import CoreVideo
import Foundation
import os
import TopGunKit
import Vision

enum TrackerState: Equatable, Sendable {
    case idle
    case seeding                                // a tap arrived, waiting for the next frame
    case tracking(TrackObservation)
    case lost(lastBox: NormalizedRect)          // shown on the HUD until the pilot clears it or taps again
}

struct TrackerStats: Equatable, Sendable { var frames = 0, visionSkipped = 0, reseeds = 0, visionErrors = 0; var meanVisionMs = 0.0 }

/// Tap-to-select tracking with Vision (6.6). All state on the serial queue `tg.vision.track`.
///
/// Camera zoom (I-25): every frame is looked up in the zoom timeline by its capture time. When the zoom differs from
/// the previous frame's, the tracked box is moved into the new view and the Vision request restarts from it (same
/// kind), or the track is lost when the target is no longer in view. Observations carry the zoom, so the planner
/// can convert the box to full-field coordinates.
final class ObjectTracker: FrameConsumer, @unchecked Sendable {
    static let seedHeight = 0.20, reseedMs = 200, lostMs = 250, maxErrors = 3, reseedIoU = 0.5

    let states: AsyncStream<TrackerState>
    private let statesOut: AsyncStream<TrackerState>.Continuation
    let queue = DispatchQueue(label: "tg.vision.track", qos: .userInitiated)
    private let onObservation: @Sendable (TrackObservation) -> Void
    private let onLost: @Sendable () -> Void
    private let zoomAt: @Sendable (UInt32) -> Double
    private struct Slot: @unchecked Sendable { var frame: DecodedFrame? }
    private let slot = OSAllocatedUnfairLock(uncheckedState: Slot())
    private let statsLock = OSAllocatedUnfairLock(initialState: TrackerStats())

    // Only on `queue`.
    private enum Selection { case point(Double, Double), box(NormalizedRect) }
    private var pendingSelection: Selection?
    private var request: VNTrackObjectRequest?
    private var sequence = VNSequenceRequestHandler()
    private var kind: TargetKind = .object
    private var lastBox: NormalizedRect?
    private var lowSinceNs: UInt64?
    private var lastEligibleNs: UInt64?
    private var lastReseedNs: UInt64 = 0
    private var errorsInARow = 0
    private var state: TrackerState = .idle
    private var frameZoom = 1.0                 // zoom of the previous frame

    init(onObservation: @escaping @Sendable (TrackObservation) -> Void, onLost: @escaping @Sendable () -> Void,
         zoomAt: @escaping @Sendable (UInt32) -> Double = { _ in 1 }) {
        self.onObservation = onObservation
        self.onLost = onLost
        self.zoomAt = zoomAt
        (states, statesOut) = AsyncStream.makeStream(of: TrackerState.self, bufferingPolicy: .bufferingNewest(1))
    }

    /// Depth-1 slot, newest wins. A frame that replaces a waiting one counts visionSkipped.
    func consume(_ frame: DecodedFrame) {
        let replaced = slot.withLockUnchecked { s -> Bool in
            defer { s.frame = frame }
            return s.frame != nil
        }
        if replaced { statsLock.withLock { $0.visionSkipped += 1 } }
        queue.async { [weak self] in self?.drain() }
    }

    /// A tap, normalised image point, y down.
    func select(atX x: Double, y: Double) {
        queue.async { [self] in
            pendingSelection = .point(x, y)
            setState(.seeding)
        }
    }

    /// A drag.
    func select(box: NormalizedRect) {
        queue.async { [self] in
            pendingSelection = .box(box.clampedToUnit())
            setState(.seeding)
        }
    }

    func clear() {
        queue.async { [self] in
            endTracking()
            pendingSelection = nil
            setState(.idle)
        }
    }

    /// VideoPipeline.onStaleFrame: no eligible frame for 250 ms ends the track.
    func noteStaleFrame() {
        queue.async { [self] in
            guard case .tracking = state, let last = lastEligibleNs else { return }
            if elapsedMs(last, MonotonicClock.nowNs()) > Double(Self.lostMs) { declareLost() }
        }
    }

    func snapshot() -> TrackerStats { statsLock.withLock { $0 } }

    // MARK: Per frame

    private func drain() {
        let frame = slot.withLockUnchecked { s -> DecodedFrame? in
            defer { s.frame = nil }
            return s.frame
        }
        guard let frame else { return }
        let start = MonotonicClock.nowNs()
        lastEligibleNs = start
        let zoom = zoomAt(frame.captureTsMs)
        if zoom != frameZoom {
            if request != nil, let last = lastBox {
                if let moved = ZoomGeometry.rescale(last, from: frameZoom, to: zoom) {
                    restartRequest(moved)
                    lastBox = moved
                    lastReseedNs = start
                    statsLock.withLock { $0.reseeds += 1 }
                } else {
                    frameZoom = zoom
                    declareLost()
                    return
                }
            }
            frameZoom = zoom
        }
        if let sel = pendingSelection {
            pendingSelection = nil
            seed(sel, frame: frame)
        }
        guard let request else { return }
        do {
            try sequence.perform([request], on: frame.pixelBuffer, orientation: .up)
        } catch {
            visionError()
            return
        }
        guard let result = request.results?.first as? VNDetectedObjectObservation else {
            visionError()
            return
        }
        errorsInARow = 0
        request.inputObservation = result
        var box = NormalizedRect(visionX: Double(result.boundingBox.minX), visionY: Double(result.boundingBox.minY),
                                 width: Double(result.boundingBox.width), height: Double(result.boundingBox.height))
        let now = MonotonicClock.nowNs()
        if kind == .person && elapsedMs(lastReseedNs, now) >= Double(Self.reseedMs) {
            lastReseedNs = now
            if let better = bestPerson(frame.pixelBuffer, near: box) {
                box = better
                restartRequest(box)
                statsLock.withLock { $0.reseeds += 1 }
            }
        }
        lastBox = box
        let confidence = Double(result.confidence)
        let done = MonotonicClock.nowNs()
        let age = (frame.ageAtDecodeMs ?? Double(Timing.frameAgeMax) + 1) + elapsedMs(frame.decodedAtNs, done)
        let obs = TrackObservation(box: box, confidence: confidence, kind: kind, captureTsMs: frame.captureTsMs,
                                   frameAgeMs: age, producedAtNs: done, zoom: zoom)
        statsLock.withLock { s in
            s.frames += 1
            s.meanVisionMs += (elapsedMs(start, done) - s.meanVisionMs) * 0.05
        }
        // A low-confidence observation is still delivered, so the planner clears TRACK_VALID at once.
        onObservation(obs)
        if confidence < 0.3 {
            let since = lowSinceNs ?? done
            lowSinceNs = since
            if elapsedMs(since, done) > Double(Self.lostMs) { declareLost(); return }
        } else {
            lowSinceNs = nil
        }
        setState(.tracking(obs))
    }

    private func seed(_ sel: Selection, frame: DecodedFrame) {
        endTracking()
        let box: NormalizedRect
        switch sel {
        case .box(let b):
            box = b
            kind = .object
        case .point(let x, let y):
            if let person = persons(frame.pixelBuffer).first(where: { $0.contains(x: x, y: y) }) {
                box = person
                kind = .person
            } else {
                let w = CVPixelBufferGetWidth(frame.pixelBuffer), h = CVPixelBufferGetHeight(frame.pixelBuffer)
                let bh = Self.seedHeight
                let bw = bh * Double(h) / Double(max(1, w))            // equally wide in pixels
                let x0 = min(max(x - bw / 2, 0), 1 - bw), y0 = min(max(y - bh / 2, 0), 1 - bh)
                box = NormalizedRect(x: x0, y: y0, width: bw, height: bh)
                kind = .object
            }
        }
        restartRequest(box)
        lastReseedNs = MonotonicClock.nowNs()
        lowSinceNs = nil
        errorsInARow = 0
    }

    private func restartRequest(_ box: NormalizedRect) {
        let visionBox = CGRect(x: box.x, y: 1 - box.y - box.height, width: box.width, height: box.height)
        let r = VNTrackObjectRequest(detectedObjectObservation: VNDetectedObjectObservation(boundingBox: visionBox))
        r.trackingLevel = .accurate
        request = r
        sequence = VNSequenceRequestHandler()
    }

    private func persons(_ buffer: CVPixelBuffer) -> [NormalizedRect] {
        let r = VNDetectHumanRectanglesRequest()
        r.upperBodyOnly = false
        let handler = VNImageRequestHandler(cvPixelBuffer: buffer, orientation: .up, options: [:])
        guard (try? handler.perform([r])) != nil else { return [] }
        return (r.results ?? []).map {
            NormalizedRect(visionX: Double($0.boundingBox.minX), visionY: Double($0.boundingBox.minY),
                           width: Double($0.boundingBox.width), height: Double($0.boundingBox.height))
        }
    }

    private func bestPerson(_ buffer: CVPixelBuffer, near box: NormalizedRect) -> NormalizedRect? {
        let scored = persons(buffer).map { ($0, $0.iou(box)) }
        guard let best = scored.max(by: { $0.1 < $1.1 }), best.1 > Self.reseedIoU else { return nil }
        return best.0
    }

    private func visionError() {
        errorsInARow += 1
        statsLock.withLock { $0.visionErrors += 1 }
        if errorsInARow >= Self.maxErrors { declareLost() }
    }

    private func declareLost() {
        guard request != nil else { return }
        request?.isLastFrame = true
        endTracking()
        setState(.lost(lastBox: lastBox ?? NormalizedRect(x: 0, y: 0, width: 0, height: 0)))
        onLost()
    }

    private func endTracking() {
        request = nil
        lowSinceNs = nil
        errorsInARow = 0
    }

    private func setState(_ s: TrackerState) {
        state = s
        statesOut.yield(s)
    }
}
