import Foundation

/// 12 of the last 15 frames activate a class, fewer than 6 release it (6.7). Frames older than 1000 ms leave the window,
/// and 300 ms without a frame releases the active class and empties the window, so a stalled camera needs a fresh run
/// of frames before anything activates again.
public struct GestureDebouncer: Sendable {
    public static let maxFrameAgeMs = 1000
    public static let silenceMs = 300

    private let window: Int, activate: Int, release: Int
    private var frames: [(c: GestureClass, atNs: UInt64)] = []
    private var lastFrameNs: UInt64?
    public private(set) var active: GestureClass = .none
    public private(set) var activeSinceNs: UInt64?

    public init(window: Int = 15, activate: Int = 12, release: Int = 6) {
        self.window = max(1, window); self.activate = activate; self.release = release
    }

    /// The active class after this frame.
    public mutating func push(_ c: GestureClass, atNs: UInt64) -> GestureClass {
        frames.append((c, atNs))
        lastFrameNs = atNs
        trim(nowNs: atNs)
        if active != .none && count(active) < release {
            active = .none
            activeSinceNs = nil
        }
        if active == .none {
            for k in GestureClass.allCases where k != .none && count(k) >= activate {
                active = k
                activeSinceNs = atNs
                break
            }
        }
        return active
    }

    /// Call when no frame arrived. Applies the silence rule and the age limit.
    public mutating func tick(nowNs: UInt64) -> GestureClass {
        if let last = lastFrameNs, elapsedMs(last, nowNs) >= Double(Self.silenceMs) {
            frames.removeAll(keepingCapacity: true)
            active = .none
            activeSinceNs = nil
            return active
        }
        trim(nowNs: nowNs)
        if active != .none && count(active) < release {
            active = .none
            activeSinceNs = nil
        }
        return active
    }

    public mutating func reset() {
        frames.removeAll(keepingCapacity: true)
        lastFrameNs = nil
        active = .none
        activeSinceNs = nil
    }

    private mutating func trim(nowNs: UInt64) {
        if frames.count > window { frames.removeFirst(frames.count - window) }
        frames.removeAll { elapsedMs($0.atNs, nowNs) > Double(Self.maxFrameAgeMs) }
    }

    private func count(_ c: GestureClass) -> Int {
        var n = 0
        for f in frames where f.c == c { n += 1 }
        return n
    }
}
