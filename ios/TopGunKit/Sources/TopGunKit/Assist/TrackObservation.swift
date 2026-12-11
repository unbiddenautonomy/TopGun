import Foundation

/// Image coordinates 0...1, origin top-left, y down.
public struct NormalizedRect: Equatable, Sendable {
    public var x: Double; public var y: Double; public var width: Double; public var height: Double

    public init(x: Double, y: Double, width: Double, height: Double) {
        self.x = x; self.y = y; self.width = width; self.height = height
    }

    /// Vision's origin is bottom-left: y = 1 - (visionY + height).
    public init(visionX: Double, visionY: Double, width: Double, height: Double) {
        self.init(x: visionX, y: 1 - (visionY + height), width: width, height: height)
    }

    public var cx: Double { x + width / 2 }
    public var cy: Double { y + height / 2 }
    public var maxX: Double { x + width }
    public var maxY: Double { y + height }

    /// Smallest distance from the box to any image edge. Negative when the box sticks out of the image.
    public var edgeMargin: Double { min(x, y, 1 - maxX, 1 - maxY) }

    public func iou(_ other: NormalizedRect) -> Double {
        let ix = max(0, min(maxX, other.maxX) - max(x, other.x))
        let iy = max(0, min(maxY, other.maxY) - max(y, other.y))
        let inter = ix * iy
        let union = width * height + other.width * other.height - inter
        return union > 0 ? inter / union : 0
    }

    /// The part of the box inside the unit square.
    public func clampedToUnit() -> NormalizedRect {
        let x0 = min(max(x, 0), 1), y0 = min(max(y, 0), 1)
        let x1 = min(max(maxX, 0), 1), y1 = min(max(maxY, 0), 1)
        return NormalizedRect(x: x0, y: y0, width: max(0, x1 - x0), height: max(0, y1 - y0))
    }

    public func contains(x px: Double, y py: Double) -> Bool {
        px >= x && px <= maxX && py >= y && py <= maxY
    }
}

public enum TargetKind: Sendable { case person, object }

public struct TrackObservation: Equatable, Sendable {
    public var box: NormalizedRect
    public var confidence: Double              // 0...1 from Vision
    public var kind: TargetKind
    public var captureTsMs: UInt32             // drone clock
    public var frameAgeMs: Double              // age of the frame when Vision finished
    public var producedAtNs: UInt64
    public var zoom: Double                    // camera zoom the frame was captured at (I-25). `box` is in its view.

    public init(box: NormalizedRect, confidence: Double, kind: TargetKind, captureTsMs: UInt32, frameAgeMs: Double,
                producedAtNs: UInt64, zoom: Double = 1) {
        self.box = box; self.confidence = confidence; self.kind = kind; self.captureTsMs = captureTsMs
        self.frameAgeMs = frameAgeMs; self.producedAtNs = producedAtNs; self.zoom = zoom
    }

    /// The box in full-field (1x) coordinates, which the planner works in.
    public var fullFieldBox: NormalizedRect { box.fullField(zoom: zoom) }
}
