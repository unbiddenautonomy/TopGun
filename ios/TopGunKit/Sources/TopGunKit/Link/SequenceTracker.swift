import Foundation

/// Step 10 of 3.1.6, one per message type, plus the loss estimate the heartbeat reports.
public struct SequenceTracker: Sendable {
    private var last: UInt16?
    private var history: [(atNs: UInt64, received: Int, lost: Int)] = []
    private static let windowNs: UInt64 = 2_000_000_000

    public init() {}

    /// First call true, then true only when Int16(truncatingIfNeeded: seq &- last) > 0.
    public mutating func accept(_ seq: UInt16, nowNs: UInt64 = 0) -> Bool {
        guard let last else {
            self.last = seq
            record(nowNs, received: 1, lost: 0)
            return true
        }
        let delta = Int16(truncatingIfNeeded: seq &- last)
        guard delta > 0 else { return false }
        self.last = seq
        record(nowNs, received: 1, lost: Int(delta) - 1)
        return true
    }

    public mutating func reset() {
        last = nil
        history.removeAll(keepingCapacity: true)
    }

    /// Gaps over the last 2000 ms, in per mille of the datagrams that should have arrived.
    public func lossPermille(nowNs: UInt64) -> Int {
        var received = 0, lost = 0
        for h in history where nowNs < h.atNs + SequenceTracker.windowNs {
            received += h.received
            lost += h.lost
        }
        let total = received + lost
        return total == 0 ? 0 : min(1000, 1000 * lost / total)
    }

    private mutating func record(_ nowNs: UInt64, received: Int, lost: Int) {
        history.append((nowNs, received, lost))
        if let first = history.first, nowNs >= first.atNs + SequenceTracker.windowNs {
            history.removeAll { nowNs >= $0.atNs + SequenceTracker.windowNs }
        }
    }
}
