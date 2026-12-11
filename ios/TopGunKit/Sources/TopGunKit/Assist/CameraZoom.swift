import Foundation

// I-25 digital zoom. The drone's 2x zoom is a centred crop of half the width and half the height of the field, read
// out at the same output size. For a pinhole camera a point at view coordinate v (0...1) then sits at full-field
// coordinate (v - 0.5) / zoom + 0.5, exactly, so the planner keeps one HFOV and VFOV and works in full-field
// coordinates; using the zoomed pair of ZoomGeometry.fov on view coordinates gives the same angles.

extension NormalizedRect {
    /// View coordinates of a frame captured at `zoom` to full-field (1x) coordinates.
    public func fullField(zoom: Double) -> NormalizedRect {
        guard zoom.isFinite, zoom > 0, zoom != 1 else { return self }
        return NormalizedRect(x: (x - 0.5) / zoom + 0.5, y: (y - 0.5) / zoom + 0.5, width: width / zoom,
                              height: height / zoom)
    }

    /// Full-field coordinates to the view of a frame captured at `zoom`.
    public func view(zoom: Double) -> NormalizedRect {
        guard zoom.isFinite, zoom > 0, zoom != 1 else { return self }
        return NormalizedRect(x: (x - 0.5) * zoom + 0.5, y: (y - 0.5) * zoom + 0.5, width: width * zoom,
                              height: height * zoom)
    }

    public var area: Double { width * height }
}

public enum ZoomGeometry {
    /// The field of view of a centred 1/zoom crop: 2 atan(tan(fov / 2) / zoom). 62 x 48 degrees at 2x: about 33.4 x 25.1.
    public static func fov(_ fullDeg: Double, zoom: Double) -> Double {
        guard zoom.isFinite, zoom > 0 else { return fullDeg }
        return 2 * atan(tan(fullDeg * Double.pi / 360) / zoom) * 180 / Double.pi
    }

    /// A tracked box moved from a frame at one zoom to a frame at another, for re-seeding the tracker on a switch.
    /// Clipped to the view. nil when less than a quarter of the box is still in view.
    public static func rescale(_ box: NormalizedRect, from: Double, to: Double) -> NormalizedRect? {
        let moved = box.fullField(zoom: from).view(zoom: to)
        let clipped = moved.clampedToUnit()
        guard moved.area > 0, clipped.area >= 0.25 * moved.area else { return nil }
        return clipped
    }

    /// A full-field image height (the planner's cyStar) in the view of a frame at `zoom`, for the overlay.
    public static func viewY(fullFieldY y: Double, zoom: Double) -> Double {
        guard zoom.isFinite, zoom > 0 else { return y }
        return (y - 0.5) * zoom + 0.5
    }
}

/// Which zoom each frame was captured at. EVENT CAM_ZOOM gives the zoom in effect (arg0) and the capture time of its
/// first frame (arg1, drone clock); every frame captured at or after that time has that zoom, until the next switch.
/// The drone repeats the event, so recording the same switch twice changes nothing.
public struct ZoomTimeline: Sendable, Equatable {
    public struct Switch: Sendable, Equatable {
        public var fromCaptureTsMs: UInt32
        public var zoom: Double
    }

    public static let maxSwitches = 8
    public private(set) var switches: [Switch] = []
    public private(set) var baseZoom: Double          // before the oldest switch kept

    public init(zoom: Double = 1) { baseZoom = zoom }

    /// The zoom of the newest switch.
    public var current: Double { switches.last?.zoom ?? baseZoom }

    /// Returns false for a repeat of a switch already recorded.
    @discardableResult
    public mutating func record(zoom: Double, fromCaptureTsMs ts: UInt32) -> Bool {
        guard zoom.isFinite, zoom >= 1 else { return false }
        if let i = switches.firstIndex(where: { $0.fromCaptureTsMs == ts }) {
            guard switches[i].zoom != zoom else { return false }
            switches[i].zoom = zoom
            return true
        }
        // Newest last, by capture time across the 32-bit wrap.
        var i = switches.count
        while i > 0 && Self.isNewer(switches[i - 1].fromCaptureTsMs, than: ts) { i -= 1 }
        switches.insert(Switch(fromCaptureTsMs: ts, zoom: zoom), at: i)
        while switches.count > Self.maxSwitches { baseZoom = switches.removeFirst().zoom }
        return true
    }

    /// A new session or a restarted drone: forget every switch.
    public mutating func reset(zoom: Double = 1) {
        switches = []
        baseZoom = zoom
    }

    public func zoom(atCaptureTsMs ts: UInt32) -> Double {
        for s in switches.reversed() where !Self.isNewer(s.fromCaptureTsMs, than: ts) { return s.zoom }
        return baseZoom
    }

    private static func isNewer(_ a: UInt32, than b: UInt32) -> Bool { Int32(bitPattern: a &- b) > 0 }
}
