import Foundation
import Network
import os
import TopGunKit

/// The only state shared by `tg.link` and `tg.setpoint` (6.3). No lock is held across a call into Network.
final class SetpointChannel: @unchecked Sendable {
    private struct State: @unchecked Sendable {      // NWConnection is only stored here, never used under the lock
        var connection: NWConnection?
        var sessionID: UInt16 = 0
        var nextSeq: UInt16 = 0
        var sent: UInt64 = 0
        var sendErrors: UInt64 = 0
    }
    private let lock = OSAllocatedUnfairLock(uncheckedState: State())

    init() {}

    /// DroneLink, on connect. seq restarts at 0.
    func install(connection: NWConnection, sessionID: UInt16) {
        lock.withLockUnchecked { $0.connection = connection; $0.sessionID = sessionID; $0.nextSeq = 0 }
    }

    /// DroneLink, on loss, refusal, or stop.
    func clear() {
        lock.withLockUnchecked { $0.connection = nil }
    }

    var isOpen: Bool { lock.withLockUnchecked { $0.connection != nil } }

    /// One SETPOINT datagram. false when closed.
    @discardableResult
    func send(_ m: SetpointMessage, nowNs: UInt64) -> Bool {
        let claim: (NWConnection, UInt16, UInt16)? = lock.withLockUnchecked { s in
            guard let c = s.connection else { return nil }
            let seq = s.nextSeq
            s.nextSeq &+= 1
            s.sent += 1
            return (c, s.sessionID, seq)
        }
        guard let claim else { return false }
        let (connection, sessionID, seq) = claim
        let datagram = PacketCodec.encodeSetpoint(m, sessionID: sessionID, seq: seq, timestampMs: MonotonicClock.wireMs(nowNs))
        connection.send(content: datagram, completion: .contentProcessed { [weak self] error in
            if error != nil { self?.lock.withLockUnchecked { $0.sendErrors += 1 } }
        })
        return true
    }

    func counters() -> (sent: UInt64, sendErrors: UInt64) {
        lock.withLockUnchecked { ($0.sent, $0.sendErrors) }
    }
}

struct PumpStats: Equatable, Sendable { var ticks: UInt64; var sent: UInt64; var idle: UInt64; var late: UInt64; var maxJitterUs: Int }

/// 50 Hz setpoint timer on `tg.setpoint` (6.3). A late tick never sends two setpoints to catch up.
final class SetpointPump: @unchecked Sendable {
    typealias Provider = @Sendable (_ nowNs: UInt64) -> SetpointMessage

    private static let periodNs: UInt64 = 20_000_000
    private static let lateNs: UInt64 = 2_000_000

    private let queue = DispatchQueue(label: "tg.setpoint", qos: .userInteractive)
    private let channel: SetpointChannel
    private let provider: Provider
    private var timer: DispatchSourceTimer?                 // only on `queue`
    private var idealNs: UInt64 = 0                         // only on `queue`
    private let stats = OSAllocatedUnfairLock(initialState: PumpStats(ticks: 0, sent: 0, idle: 0, late: 0, maxJitterUs: 0))

    init(channel: SetpointChannel, provider: @escaping Provider) {
        self.channel = channel
        self.provider = provider
    }

    func start() {
        queue.async { [self] in
            guard timer == nil else { return }
            let t = DispatchSource.makeTimerSource(flags: .strict, queue: queue)
            t.schedule(deadline: .now(), repeating: .milliseconds(20), leeway: .milliseconds(1))
            idealNs = MonotonicClock.nowNs()
            t.setEventHandler { [weak self] in self?.tick() }
            timer = t
            t.resume()
        }
    }

    func stop() {
        queue.async { [self] in
            timer?.cancel()
            timer = nil
        }
    }

    func snapshot() -> PumpStats { stats.withLock { $0 } }

    private func tick() {
        let now = MonotonicClock.nowNs()
        let jitterNs = now > idealNs ? now - idealNs : idealNs - now
        let late = now > idealNs && now - idealNs > Self.lateNs
        // The next ideal time follows the clock, so a stall does not cause a burst.
        idealNs = max(idealNs &+ Self.periodNs, now &- Self.lateNs)
        guard channel.isOpen else {
            stats.withLock { s in s.ticks += 1; s.idle += 1; if late { s.late += 1 } }
            return
        }
        let m = provider(now)
        let sent = channel.send(m, nowNs: now)
        stats.withLock { s in
            s.ticks += 1
            if sent { s.sent += 1 } else { s.idle += 1 }
            if late { s.late += 1 }
            s.maxJitterUs = max(s.maxJitterUs, Int(jitterNs / 1000))
        }
    }
}
