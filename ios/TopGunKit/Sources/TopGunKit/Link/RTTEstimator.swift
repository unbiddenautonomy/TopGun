import Foundation

/// Round-trip time from heartbeat echoes (3.1.4): now - tx(echo_hb_seq) - echo_hb_hold_ms.
public struct RTTEstimator: Sendable {
    private var sent: [(seq: UInt16, atNs: UInt64)] = []
    public private(set) var smoothedMs: Double?
    public private(set) var lastSampleMs: Double?

    public init() {}

    /// Keeps the last 32 send times.
    public mutating func heartbeatSent(seq: UInt16, atNs: UInt64) {
        sent.append((seq, atNs))
        if sent.count > 32 { sent.removeFirst(sent.count - 32) }
    }

    /// Raw sample in ms. nil when the seq is unknown or the result is negative.
    public mutating func telemetryReceived(echoSeq: UInt16, echoHoldMs: Int, atNs: UInt64) -> Double? {
        guard let tx = sent.last(where: { $0.seq == echoSeq }), atNs >= tx.atNs else { return nil }
        let sample = Double(atNs - tx.atNs) / 1_000_000.0 - Double(echoHoldMs)
        guard sample >= 0 else { return nil }
        lastSampleMs = sample
        if let s = smoothedMs {
            smoothedMs = s + 0.2 * (sample - s)
        } else {
            smoothedMs = sample
        }
        return sample
    }

    public mutating func reset() {
        sent.removeAll(keepingCapacity: true)
        smoothedMs = nil
        lastSampleMs = nil
    }
}
