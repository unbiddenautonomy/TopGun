import Foundation

/// Maps drone time stamps to the phone clock (6.2). An offset sample is the receive time minus the drone time stamp.
/// The estimate is the smallest sample of two 5000 ms buckets, minus half the smoothed RTT.
public struct ClockOffsetEstimator: Sendable {
    private var buckets: [Double?] = [nil, nil]
    private var bucketStartNs: UInt64?
    private var samples = 0
    private var halfRttMs = 0.0
    private var unwrap = WrapUnwrapper()
    private static let bucketNs: UInt64 = 5_000_000_000

    public init() {}

    public mutating func update(droneTimestampMs: UInt32, receivedAtNs: UInt64, smoothedRttMs: Double?) {
        let droneMs = unwrap.unwrap(droneTimestampMs)
        let sample = Double(receivedAtNs) / 1_000_000.0 - droneMs
        if bucketStartNs == nil || receivedAtNs >= bucketStartNs! + ClockOffsetEstimator.bucketNs {
            buckets = [buckets[1], nil]
            bucketStartNs = receivedAtNs
        }
        buckets[1] = min(buckets[1] ?? sample, sample)
        samples += 1
        if let rtt = smoothedRttMs { halfRttMs = rtt / 2 }
    }

    /// Offset in ms such that phoneMs = droneMs + offset. nil until 5 samples exist.
    public var offsetMs: Double? {
        guard samples >= 5 else { return nil }
        let m = buckets.compactMap { $0 }.min()
        return m.map { $0 - halfRttMs }
    }

    /// Age in ms of an event stamped `ofDroneMs` on the drone clock. nil until 5 samples exist.
    public func ageMs(ofDroneMs: UInt32, nowNs: UInt64) -> Double? {
        guard let offset = offsetMs else { return nil }
        let droneMs = unwrap.peek(ofDroneMs)
        return Double(nowNs) / 1_000_000.0 - (droneMs + offset)
    }

    public mutating func reset() {
        buckets = [nil, nil]
        bucketStartNs = nil
        samples = 0
        halfRttMs = 0
        unwrap = WrapUnwrapper()
    }
}

/// Extends a 32-bit millisecond counter that wraps every 49.7 days.
struct WrapUnwrapper: Sendable {
    private var last: UInt32?
    private var epochs: UInt64 = 0

    mutating func unwrap(_ v: UInt32) -> Double {
        if let last, v < last, last - v > 0x8000_0000 { epochs += 1 }
        last = v
        return Double(epochs * 0x1_0000_0000 + UInt64(v))
    }

    /// The unwrapped value of `v` relative to the newest sample, without changing state.
    func peek(_ v: UInt32) -> Double {
        guard let last else { return Double(v) }
        var e = epochs
        if v < last, last - v > 0x8000_0000 { e += 1 }
        if v > last, v - last > 0x8000_0000, e > 0 { e -= 1 }
        return Double(e * 0x1_0000_0000 + UInt64(v))
    }
}
