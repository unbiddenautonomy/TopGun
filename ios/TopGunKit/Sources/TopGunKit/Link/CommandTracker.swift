import Foundation

/// Retry bookkeeping for one command at a time per CommandID (6.3).
/// A command is sent at begin, then every 50 ms, at most 10 sends in total. It times out 50 ms after the 10th send.
public struct CommandTracker: Sendable {
    public struct Pending: Sendable, Equatable {
        public var message: CommandMessage; public var sends: Int; public var nextSendNs: UInt64
    }
    public enum Outcome: Sendable, Equatable { case acked(CommandAckMessage), timedOut(CommandID) }

    public private(set) var pending: [CommandID: Pending] = [:]
    private var nextSeq: UInt16

    public init(firstSeq: UInt16 = 1) { nextSeq = firstSeq == 0 ? 1 : firstSeq }

    private static let retryNs = UInt64(Timing.commandRetry) * 1_000_000

    /// Assigns the next cmdSeq. A pending command with the same id is replaced; the caller reports it as superseded.
    public mutating func begin(_ id: CommandID, arg0: Int32, arg1: Int32, nowNs: UInt64) -> CommandMessage {
        let m = CommandMessage(id: id, cmdSeq: nextSeq, arg0: arg0, arg1: arg1)
        nextSeq = nextSeq &+ 1
        if nextSeq == 0 { nextSeq = 1 }
        pending[id] = Pending(message: m, sends: 1, nextSendNs: nowNs + CommandTracker.retryNs)
        return m
    }

    /// For a burst: `extraSends` more copies already went out, and the normal retry resumes at `resumeAtNs`.
    public mutating func noteBurst(_ id: CommandID, extraSends: Int, resumeAtNs: UInt64) {
        guard var p = pending[id] else { return }
        p.sends = min(Timing.commandMaxSends, p.sends + extraSends)
        p.nextSendNs = resumeAtNs
        pending[id] = p
    }

    /// Every 50 ms, at most 10 sends in total.
    public mutating func dueResends(nowNs: UInt64) -> [CommandMessage] {
        var out: [CommandMessage] = []
        for id in CommandID.allCases {
            guard var p = pending[id], p.sends < Timing.commandMaxSends, nowNs >= p.nextSendNs else { continue }
            p.sends += 1
            p.nextSendNs = nowNs + CommandTracker.retryNs
            pending[id] = p
            out.append(p.message)
        }
        return out
    }

    /// nil for an unknown cmdSeq.
    public mutating func ackReceived(_ ack: CommandAckMessage) -> Outcome? {
        guard let p = pending[ack.id], p.message.cmdSeq == ack.cmdSeq else { return nil }
        pending[ack.id] = nil
        return .acked(ack)
    }

    /// timedOut after the 10th send plus 50 ms.
    public mutating func expire(nowNs: UInt64) -> [Outcome] {
        var out: [Outcome] = []
        for id in CommandID.allCases {
            guard let p = pending[id], p.sends >= Timing.commandMaxSends, nowNs >= p.nextSendNs else { continue }
            pending[id] = nil
            out.append(.timedOut(id))
        }
        return out
    }

    public mutating func cancel(_ id: CommandID) { pending[id] = nil }

    public mutating func reset() { pending.removeAll() }
}
