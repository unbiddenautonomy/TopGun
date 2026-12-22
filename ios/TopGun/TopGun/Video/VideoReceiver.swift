import Foundation
import Network
import os
import TopGunKit

struct VideoReceiverStats: Equatable, Sendable {
    var datagrams = 0, codecErrors = 0, wrongSession = 0
    var assembler = AssemblerStats()
    var fpsX10 = 0                     // complete frames over the last 2000 ms
    var dropPermille = 0               // 1000 * lost / (complete + lost) over the last 2000 ms. lost includes frame ids never seen.
}

/// The video socket (6.4). All state lives on the serial queue `tg.video.rx`. It sends nothing.
final class VideoReceiver: @unchecked Sendable {
    private static let windowNs: UInt64 = 2_000_000_000

    private let queue = DispatchQueue(label: "tg.video.rx", qos: .userInitiated)
    private let onFrame: @Sendable (AssembledFrame) -> Void
    private var connection: NWConnection?
    private var expiryTimer: DispatchSourceTimer?
    private var sessionID: UInt16?
    private var assembler = FrameAssembler()
    private var stats = VideoReceiverStats()
    private var lastCompletedID: UInt16?
    private var history: [(atNs: UInt64, complete: Int, lost: Int)] = []
    private let published = OSAllocatedUnfairLock(initialState: VideoReceiverStats())

    init(onFrame: @escaping @Sendable (AssembledFrame) -> Void) { self.onFrame = onFrame }

    /// Opens the UDP connection, waits for .ready, returns the local port (the `video_rx_port` of HELLO).
    func start() async throws -> UInt16 {
        try await withCheckedThrowingContinuation { (cont: CheckedContinuation<UInt16, Error>) in
            queue.async { [self] in
                let params = NWParameters.udp
                params.requiredInterfaceType = .wifi
                params.prohibitedInterfaceTypes = [.cellular]
                params.serviceClass = .interactiveVideo
                let endpoint = NWEndpoint.hostPort(host: NWEndpoint.Host(DroneEndpoint.host),
                                                   port: NWEndpoint.Port(rawValue: TGLP.videoPort)!)
                let c = NWConnection(to: endpoint, using: params)
                let resumed = OSAllocatedUnfairLock(initialState: false)
                let first = { @Sendable () -> Bool in resumed.withLock { was in defer { was = true }; return !was } }
                c.stateUpdateHandler = { [weak self, weak c] s in
                    guard let self, let c else { return }
                    switch s {
                    case .ready:
                        guard first() else { return }
                        var port: UInt16 = 0
                        if case .hostPort(_, let p)? = c.currentPath?.localEndpoint { port = p.rawValue }
                        self.receive(on: c)
                        cont.resume(returning: port)
                    case .failed(let e):
                        guard first() else { return }
                        cont.resume(throwing: e)
                    default:
                        break
                    }
                }
                connection = c
                c.start(queue: queue)
                let t = DispatchSource.makeTimerSource(queue: queue)
                t.schedule(deadline: .now() + .milliseconds(50), repeating: .milliseconds(50), leeway: .milliseconds(5))
                t.setEventHandler { [weak self] in self?.expire() }
                expiryTimer = t
                t.resume()
            }
        }
    }

    /// nil drops every datagram. A new id resets the assembler.
    func setSession(_ id: UInt16?) {
        queue.async { [self] in
            if id != sessionID {
                assembler.reset()
                lastCompletedID = nil
            }
            sessionID = id
        }
    }

    func stop() {
        queue.async { [self] in
            connection?.cancel()
            connection = nil
            expiryTimer?.cancel()
            expiryTimer = nil
        }
    }

    func snapshot() -> VideoReceiverStats { published.withLock { $0 } }

    private func receive(on c: NWConnection) {
        c.receiveMessage { [weak self, weak c] data, _, _, error in
            guard let self, let c else { return }
            if let data { self.handle(data, nowNs: MonotonicClock.nowNs()) }
            if error == nil { self.receive(on: c) }
        }
    }

    private func handle(_ datagram: Data, nowNs now: UInt64) {
        stats.datagrams += 1
        guard let decoded = try? PacketCodec.decodeVideoChunk(datagram) else {
            stats.codecErrors += 1
            publish(now)
            return
        }
        guard let sid = sessionID, decoded.header.sessionID == sid else {
            stats.wrongSession += 1
            return
        }
        if let frame = assembler.ingest(chunk: decoded.chunk, data: decoded.data, nowNs: now) {
            var lost = 0
            if let last = lastCompletedID {
                let gap = Int(frame.frameID &- last)
                if gap > 1 && gap < 0x8000 { lost = gap - 1 }
            }
            lastCompletedID = frame.frameID
            history.append((now, 1, lost))
            onFrame(frame)
        }
        assembler.expire(nowNs: now)
        publish(now)
    }

    private func expire() {
        let now = MonotonicClock.nowNs()
        assembler.expire(nowNs: now)
        publish(now)
    }

    private func publish(_ now: UInt64) {
        history.removeAll { now > $0.atNs && now - $0.atNs > Self.windowNs }
        var complete = 0, lost = 0
        for h in history { complete += h.complete; lost += h.lost }
        stats.assembler = assembler.stats
        stats.fpsX10 = complete * 10 / 2            // frames over 2 s, times 10, per second
        stats.dropPermille = complete + lost == 0 ? 0 : 1000 * lost / (complete + lost)
        let s = stats
        published.withLock { $0 = s }
    }
}
