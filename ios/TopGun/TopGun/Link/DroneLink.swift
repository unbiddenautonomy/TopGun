import Foundation
import Network
import os
import TopGunKit

struct FirmwareVersion: Equatable, Sendable { var major: UInt8; var minor: UInt8; var patch: UInt16 }

struct SessionInfo: Equatable, Sendable {
    var sessionID: UInt16; var bootID: UInt32; var targetType: TargetType; var firmware: FirmwareVersion
    var capabilities: Capabilities; var limits: DroneLimits; var videoProfile: UInt8
    var isRebind: Bool                 // true when sessionID and bootID equal those of the previous session of this launch
}

enum LinkError: Error, Equatable, Sendable {
    case wifiUnavailable               // no satisfied Wi-Fi path, or the gateway is not 192.168.4.1
    case localNetworkDenied            // inferred, rule in 6.3
    case connectionFailed(posix: Int32)
    case helloTimeout                  // 15 HELLOs over 3000 ms with no HELLO_ACK
    case telemetryTimeout              // no valid TELEMETRY for 1000 ms
    case stopped                       // stop() was called
}

enum LinkState: Equatable, Sendable {
    case idle
    case waitingForWiFi
    case connecting(attempt: Int)
    case connected(SessionInfo)
    case lost(LinkError, retryInMs: Int)
    case busy                                    // HELLO_ACK BUSY. HELLO repeats every 2000 ms.
    case versionMismatch(droneProto: UInt8)      // HELLO_ACK VERSION. No retry until start() is called again.

    var session: SessionInfo? { if case .connected(let s) = self { return s } else { return nil } }
    var isLost: Bool { if case .lost = self { return true } else { return false } }
}

enum CommandError: Error, Equatable, Sendable {
    case notConnected                  // no session when send was called, or the session ended before the ack
    case timedOut(CommandID)           // 10 sends and no COMMAND_ACK
    case superseded(CommandID)         // a newer command with the same id replaced this one
}

/// The HEARTBEAT fields the link does not measure itself.
struct HeartbeatInputs: Equatable, Sendable {
    var videoFpsX10: UInt16; var videoDropPermille: UInt16; var appFlags: AppFlags; var phoneBattPct: UInt8
}

struct LinkMetrics: Equatable, Sendable {
    var smoothedRttMs: Double?; var lastRttSampleMs: Double?
    var telemetryAgeMs: Double?; var telemetryLossPermille: Int
    var hellosSent: Int; var heartbeatsSent: Int; var commandsSent: Int; var commandRetries: Int; var commandTimeouts: Int
    var reconnects: Int; var datagramsReceived: Int; var wrongSession: Int; var staleSequence: Int
    var codecErrors: [CodecError: Int]

    static let zero = LinkMetrics(smoothedRttMs: nil, lastRttSampleMs: nil, telemetryAgeMs: nil, telemetryLossPermille: 0,
                                  hellosSent: 0, heartbeatsSent: 0, commandsSent: 0, commandRetries: 0, commandTimeouts: 0,
                                  reconnects: 0, datagramsReceived: 0, wrongSession: 0, staleSequence: 0, codecErrors: [:])
}

/// Owns the control socket (6.3). Its executor is the serial queue `tg.link`, so Network callbacks and actor methods
/// share one queue; callbacks enter the actor with `assumeIsolated`, without a hop.
actor DroneLink {
    nonisolated let queue: DispatchSerialQueue
    nonisolated var unownedExecutor: UnownedSerialExecutor { queue.asUnownedSerialExecutor() }
    nonisolated let setpointChannel = SetpointChannel()
    nonisolated let sessionNonce: UInt32

    nonisolated let states: AsyncStream<LinkState>
    nonisolated let telemetry: AsyncStream<TelemetrySample>
    nonisolated let status: AsyncStream<StatusMessage>
    nonisolated let events: AsyncStream<EventMessage>
    nonisolated let metrics: AsyncStream<LinkMetrics>
    private let statesOut: AsyncStream<LinkState>.Continuation
    private let telemetryOut: AsyncStream<TelemetrySample>.Continuation
    private let statusOut: AsyncStream<StatusMessage>.Continuation
    private let eventsOut: AsyncStream<EventMessage>.Continuation
    private let metricsOut: AsyncStream<LinkMetrics>.Continuation

    /// Copies read from any queue by the video and control paths.
    private struct ClockCopy: Sendable {
        var smoothedRttMs: Double?
        var clock = ClockOffsetEstimator()
        var lastTelemetryNs: UInt64?
    }
    private nonisolated let clockCopy = OSAllocatedUnfairLock(initialState: ClockCopy())

    private static let tickMs = 50
    private static let maxHellos = 15
    private static let deniedPosix: Set<Int32> = [EHOSTUNREACH, ENETDOWN, EPERM]

    private let appCaps: AppCaps
    private let appBuild: UInt32
    private let wifi: WiFiMonitor

    private(set) var state: LinkState = .idle
    var session: SessionInfo? { state.session }
    private var previousSession: SessionInfo?

    private var connection: NWConnection?
    private var connectionReady = false
    private var timer: DispatchSourceTimer?
    private var tick = 0
    private var path = WiFiPathState(wifiSatisfied: false, droneGatewayPresent: false, generation: 0)
    private var videoRxPort: UInt16 = 0
    private var videoProfileRequest: UInt8 = 1
    private var heartbeatInputs = HeartbeatInputs(videoFpsX10: 0, videoDropPermille: 0, appFlags: [.appForeground], phoneBattPct: 0xFF)
    private var backoff = ReconnectBackoff()
    private var attempt = 0
    private var hellosThisAttempt = 0
    private var retryAtNs: UInt64?
    private var deniedStreak = 0

    private var helloSeq: UInt16 = 0, heartbeatSeq: UInt16 = 0, commandSeq: UInt16 = 0
    private var trackers: [MessageType: SequenceTracker] = [:]
    private var rtt = RTTEstimator()
    private var clock = ClockOffsetEstimator()
    private var commands = CommandTracker()
    private var waiters: [CommandID: (cmdSeq: UInt16, continuation: CheckedContinuation<CommandAckMessage, Error>)] = [:]
    private var lastTelemetryNs: UInt64?
    private var counters = LinkMetrics.zero

    init(appCaps: AppCaps, appBuild: UInt32, wifi: WiFiMonitor, queue: DispatchSerialQueue) {
        self.queue = queue
        self.appCaps = appCaps
        self.appBuild = appBuild
        self.wifi = wifi
        var rng = SystemRandomNumberGenerator()
        var nonce: UInt32 = 0
        while nonce == 0 { nonce = rng.next() }
        sessionNonce = nonce
        (states, statesOut) = AsyncStream.makeStream(of: LinkState.self, bufferingPolicy: .bufferingNewest(8))
        (telemetry, telemetryOut) = AsyncStream.makeStream(of: TelemetrySample.self, bufferingPolicy: .bufferingNewest(1))
        (status, statusOut) = AsyncStream.makeStream(of: StatusMessage.self, bufferingPolicy: .bufferingNewest(1))
        (events, eventsOut) = AsyncStream.makeStream(of: EventMessage.self, bufferingPolicy: .bufferingNewest(64))
        (metrics, metricsOut) = AsyncStream.makeStream(of: LinkMetrics.self, bufferingPolicy: .bufferingNewest(1))
    }

    /// The queue `tg.link`, created by the composition root so that `WiFiMonitor` can share it.
    static func makeQueue() -> DispatchSerialQueue {
        DispatchSerialQueue(label: "tg.link", qos: .userInitiated)
    }

    // MARK: Lifecycle

    func start(videoRxPort: UInt16, videoProfileRequest: UInt8) {
        self.videoRxPort = videoRxPort
        self.videoProfileRequest = videoProfileRequest
        if case .idle = state {} else if case .versionMismatch = state {} else { return }
        wifi.start { [weak self] p in
            guard let self else { return }
            self.assumeIsolated { $0.pathChanged(p) }
        }
        startTimer()
        setState(path.isGood ? .connecting(attempt: 1) : .waitingForWiFi)
        if path.isGood { openConnection(attempt: 1) }
    }

    func stop() {
        wifi.stop()
        timer?.cancel()
        timer = nil
        closeConnection()
        failWaiters(.notConnected)
        commands.reset()
        setState(.idle)
    }

    /// connected: send HELLO again, so the drone re-binds this address and port. lost: retry at once.
    func appDidBecomeActive() {
        switch state {
        case .connected:
            sendHello()
        case .lost:
            openConnection(attempt: attempt + 1)
        default:
            break
        }
    }

    func setHeartbeatInputs(_ h: HeartbeatInputs) { heartbeatInputs = h }

    // MARK: Commands

    /// Reliable command. Returns the ack whatever its result code. Throws CommandError only.
    func send(_ id: CommandID, arg0: Int32 = 0, arg1: Int32 = 0) async throws -> CommandAckMessage {
        try await sendBurst(id, count: 1, spacingMs: 0, arg0: arg0, arg1: arg1)
    }

    /// One cmdSeq sent `count` times, `spacingMs` apart, then the normal 50 ms retry until the ack.
    func sendBurst(_ id: CommandID, count: Int, spacingMs: Int, arg0: Int32 = 0, arg1: Int32 = 0) async throws -> CommandAckMessage {
        guard case .connected = state, connection != nil else { throw CommandError.notConnected }
        if let old = waiters.removeValue(forKey: id) {
            old.continuation.resume(throwing: CommandError.superseded(id))
        }
        let now = MonotonicClock.nowNs()
        let m = commands.begin(id, arg0: arg0, arg1: arg1, nowNs: now)
        sendCommandDatagram(m)
        let extra = max(0, min(count, Timing.commandMaxSends) - 1)
        if extra > 0 {
            let spacing = max(1, spacingMs)
            commands.noteBurst(id, extraSends: extra,
                               resumeAtNs: now &+ UInt64(extra * spacing + Timing.commandRetry) * 1_000_000)
            for k in 1...extra {
                queue.asyncAfter(deadline: .now() + .milliseconds(k * spacing)) { [weak self] in
                    guard let self else { return }
                    self.assumeIsolated { link in
                        // Only while the same command is still waiting for its ack.
                        guard link.commands.pending[id]?.message.cmdSeq == m.cmdSeq else { return }
                        link.sendCommandDatagram(m)
                        link.counters.commandRetries += 1
                    }
                }
            }
        }
        return try await withCheckedThrowingContinuation { continuation in
            waiters[id] = (m.cmdSeq, continuation)
        }
    }

    private func failWaiters(_ e: CommandError) {
        let all = waiters
        waiters.removeAll()
        for (_, w) in all { w.continuation.resume(throwing: e) }
    }

    // MARK: Clock services, any queue

    nonisolated func frameAgeMs(captureTsMs: UInt32, nowNs: UInt64) -> Double? {
        clockCopy.withLock { $0.clock.ageMs(ofDroneMs: captureTsMs, nowNs: nowNs) }
    }

    nonisolated func smoothedRttMs() -> Double? { clockCopy.withLock { $0.smoothedRttMs } }

    nonisolated func telemetryAgeMs(nowNs: UInt64) -> Double? {
        clockCopy.withLock { c in c.lastTelemetryNs.map { nowNs >= $0 ? Double(nowNs - $0) / 1_000_000 : 0 } }
    }

    // MARK: State machine

    private func setState(_ s: LinkState) {
        state = s
        statesOut.yield(s)
    }

    private func pathChanged(_ p: WiFiPathState) {
        let newGeneration = p.generation != path.generation
        path = p
        switch state {
        case .waitingForWiFi:
            if p.isGood { openConnection(attempt: 1) }
        case .connecting, .busy:
            if !p.isGood { closeConnection(); setState(.waitingForWiFi) }
        case .lost:
            if !p.isGood { closeConnection(); setState(.waitingForWiFi) }
            else if newGeneration { openConnection(attempt: attempt + 1) }
        case .idle, .connected, .versionMismatch:
            break
        }
    }

    private func openConnection(attempt: Int) {
        closeConnection()
        self.attempt = attempt
        if attempt > 1 { counters.reconnects += 1 }
        hellosThisAttempt = 0
        helloSeq = 0
        retryAtNs = nil
        setState(.connecting(attempt: attempt))

        let params = NWParameters.udp
        params.requiredInterfaceType = .wifi
        params.prohibitedInterfaceTypes = [.cellular]
        params.serviceClass = .interactiveVoice
        let endpoint = NWEndpoint.hostPort(host: NWEndpoint.Host(DroneEndpoint.host),
                                           port: NWEndpoint.Port(rawValue: TGLP.controlPort)!)
        let c = NWConnection(to: endpoint, using: params)
        connection = c
        connectionReady = false
        c.stateUpdateHandler = { [weak self, weak c] s in
            guard let self, let c else { return }
            self.assumeIsolated { $0.connectionStateChanged(c, s) }
        }
        c.start(queue: queue)
    }

    private func closeConnection() {
        connection?.stateUpdateHandler = nil
        connection?.cancel()
        connection = nil
        connectionReady = false
        setpointChannel.clear()
    }

    private func connectionStateChanged(_ c: NWConnection, _ s: NWConnection.State) {
        guard c === connection else { return }
        switch s {
        case .ready:
            connectionReady = true
            receive(on: c)
            if case .connecting = state { sendHello() }
        case .failed(let error):
            connectionFailed(error)
        case .waiting(let error):
            if case .connecting = state { connectionFailed(error) }
        default:
            break
        }
    }

    private func connectionFailed(_ error: NWError) {
        var posix: Int32 = 0
        if case .posix(let code) = error { posix = code.rawValue }
        if Self.deniedPosix.contains(posix) && path.droneGatewayPresent { deniedStreak += 1 } else { deniedStreak = 0 }
        let e: LinkError = deniedStreak >= 3 ? .localNetworkDenied : .connectionFailed(posix: posix)
        goLost(e)
    }

    private func goLost(_ e: LinkError) {
        closeConnection()
        failWaiters(.notConnected)
        commands.reset()
        if let s = state.session { previousSession = s }
        let delay = e == .localNetworkDenied ? 2000 : backoff.nextDelayMs()
        retryAtNs = MonotonicClock.nowNs() &+ UInt64(delay) * 1_000_000
        setState(.lost(e, retryInMs: delay))
    }

    // MARK: Timer

    private func startTimer() {
        guard timer == nil else { return }
        let t = DispatchSource.makeTimerSource(flags: [], queue: queue)
        t.schedule(deadline: .now(), repeating: .milliseconds(Self.tickMs), leeway: .milliseconds(2))
        t.setEventHandler { [weak self] in
            guard let self else { return }
            self.assumeIsolated { $0.timerTick() }
        }
        timer = t
        t.resume()
    }

    private func timerTick() {
        tick &+= 1
        let now = MonotonicClock.nowNs()

        // 1. Command retries and timeouts.
        for m in commands.dueResends(nowNs: now) {
            sendCommandDatagram(m)
            counters.commandRetries += 1
        }
        for outcome in commands.expire(nowNs: now) {
            if case .timedOut(let id) = outcome, let w = waiters.removeValue(forKey: id) {
                counters.commandTimeouts += 1
                w.continuation.resume(throwing: CommandError.timedOut(id))
            }
        }

        switch state {
        case .connected:
            // 2. Heartbeat at 10 Hz.
            if tick % 2 == 0 { sendHeartbeat(now) }
            // 3. Telemetry timeout.
            if let last = lastTelemetryNs, now > last, now - last > UInt64(Timing.telemetryLost) * 1_000_000 {
                goLost(.telemetryTimeout)
            }
        case .connecting:
            // 4. HELLO every 200 ms once the socket is ready, 15 at most.
            if connectionReady && tick % 4 == 0 {
                if hellosThisAttempt >= Self.maxHellos { goLost(.helloTimeout) } else { sendHello() }
            }
        case .busy:
            if tick % 40 == 0 { sendHello() }
        case .lost:
            if let at = retryAtNs, now >= at {
                if path.isGood { openConnection(attempt: attempt + 1) } else { setState(.waitingForWiFi) }
            }
        case .idle, .waitingForWiFi, .versionMismatch:
            break
        }
    }

    // MARK: Send

    private func sendDatagram(_ d: Data) {
        connection?.send(content: d, completion: .idempotent)
    }

    private func sendHello() {
        let m = HelloMessage(protoMin: 1, protoMax: 1, appCaps: appCaps, sessionNonce: sessionNonce, videoRxPort: videoRxPort,
                             videoProfileReq: videoProfileRequest, appBuild: appBuild)
        sendDatagram(PacketCodec.encodeHello(m, seq: helloSeq, timestampMs: MonotonicClock.wireMs(MonotonicClock.nowNs())))
        helloSeq &+= 1
        hellosThisAttempt += 1
        counters.hellosSent += 1
    }

    private func sendHeartbeat(_ now: UInt64) {
        guard let s = state.session else { return }
        let rttField = rtt.smoothedMs.map { UInt16(min(65534, max(0, $0.rounded()))) } ?? 0xFFFF
        let loss = trackers[.telemetry]?.lossPermille(nowNs: now) ?? 0
        let m = HeartbeatMessage(rttMs: rttField, telemLossPermille: UInt16(loss), videoFpsX10: heartbeatInputs.videoFpsX10,
                                 videoDropPermille: heartbeatInputs.videoDropPermille, appFlags: heartbeatInputs.appFlags,
                                 phoneBattPct: heartbeatInputs.phoneBattPct)
        sendDatagram(PacketCodec.encodeHeartbeat(m, sessionID: s.sessionID, seq: heartbeatSeq, timestampMs: MonotonicClock.wireMs(now)))
        rtt.heartbeatSent(seq: heartbeatSeq, atNs: now)
        heartbeatSeq &+= 1
        counters.heartbeatsSent += 1
        var snapshot = counters
        snapshot.smoothedRttMs = rtt.smoothedMs
        snapshot.lastRttSampleMs = rtt.lastSampleMs
        snapshot.telemetryAgeMs = lastTelemetryNs.map { now >= $0 ? Double(now - $0) / 1_000_000 : 0 }
        snapshot.telemetryLossPermille = loss
        metricsOut.yield(snapshot)
    }

    private func sendCommandDatagram(_ m: CommandMessage) {
        guard let s = state.session else { return }
        let now = MonotonicClock.nowNs()
        sendDatagram(PacketCodec.encodeCommand(m, sessionID: s.sessionID, seq: commandSeq, timestampMs: MonotonicClock.wireMs(now)))
        commandSeq &+= 1
        counters.commandsSent += 1
    }

    // MARK: Receive

    private func receive(on c: NWConnection) {
        c.receiveMessage { [weak self, weak c] data, _, _, error in
            guard let self, let c else { return }
            self.assumeIsolated { link in
                guard c === link.connection else { return }
                if let data, !data.isEmpty { link.handleDatagram(data, nowNs: MonotonicClock.nowNs()) }
                if error == nil { link.receive(on: c) }
            }
        }
    }

    private func handleDatagram(_ data: Data, nowNs now: UInt64) {
        counters.datagramsReceived += 1
        let header: PacketHeader, payload: Data
        do {
            (header, payload) = try PacketCodec.decodeHeader(data)
        } catch let e as CodecError {
            counters.codecErrors[e, default: 0] += 1
            return
        } catch {
            return
        }

        if header.type == .helloAck {
            do { try handleHelloAck(try PacketCodec.decodeHelloAck(payload), nowNs: now) } catch let e as CodecError {
                counters.codecErrors[e, default: 0] += 1
            } catch {}
            return
        }
        guard let s = state.session, header.sessionID == s.sessionID else {
            counters.wrongSession += 1
            return
        }
        guard trackers[header.type, default: SequenceTracker()].accept(header.seq, nowNs: now) else {
            counters.staleSequence += 1
            return
        }
        do {
            switch header.type {
            case .telemetry:
                let m = try PacketCodec.decodeTelemetry(payload)
                let sample = TelemetrySample(m, header: header, receivedAtNs: now)
                _ = rtt.telemetryReceived(echoSeq: m.echoHbSeq, echoHoldMs: Int(m.echoHbHoldMs), atNs: now)
                clock.update(droneTimestampMs: header.timestampMs, receivedAtNs: now, smoothedRttMs: rtt.smoothedMs)
                lastTelemetryNs = now
                publishClock()
                telemetryOut.yield(sample)
            case .status:
                statusOut.yield(try PacketCodec.decodeStatus(payload))
            case .event:
                eventsOut.yield(try PacketCodec.decodeEvent(payload))
            case .commandAck:
                let ack = try PacketCodec.decodeCommandAck(payload)
                if case .acked(let a)? = commands.ackReceived(ack), let w = waiters[a.id], w.cmdSeq == a.cmdSeq {
                    waiters[a.id] = nil
                    w.continuation.resume(returning: a)
                }
            default:
                break
            }
        } catch let e as CodecError {
            counters.codecErrors[e, default: 0] += 1
        } catch {}
    }

    private func handleHelloAck(_ ack: HelloAckMessage, nowNs now: UInt64) throws {
        guard ack.sessionNonceEcho == sessionNonce else { return }
        switch ack.result {
        case .version:
            guard isHandshaking || state.session != nil else { return }
            closeConnection()
            failWaiters(.notConnected)
            timer?.cancel()
            timer = nil
            setState(.versionMismatch(droneProto: ack.protoVersion))
        case .busy:
            if case .connecting = state { setState(.busy) }
        case .ok:
            guard ack.protoVersion == TGLP.version else {
                closeConnection()
                setState(.versionMismatch(droneProto: ack.protoVersion))
                return
            }
            let reference = state.session ?? previousSession
            let rebind = reference?.sessionID == ack.sessionID && reference?.bootID == ack.bootID
            let info = SessionInfo(sessionID: ack.sessionID, bootID: ack.bootID, targetType: ack.targetType,
                                   firmware: FirmwareVersion(major: ack.fwMajor, minor: ack.fwMinor, patch: ack.fwPatch),
                                   capabilities: ack.capabilities, limits: DroneLimits(ack), videoProfile: ack.videoProfile,
                                   isRebind: rebind)
            if let current = state.session, current.sessionID == info.sessionID, current.bootID == info.bootID {
                // Re-bind after appDidBecomeActive: the drone cleared its trackers, so the app clears its own.
                resetTrackers(now)
                setState(.connected(info))
                return
            }
            guard isHandshaking else { return }
            failWaiters(.notConnected)
            commands.reset()
            resetTrackers(now)
            if let c = connection { setpointChannel.install(connection: c, sessionID: info.sessionID) }
            backoff.reset()
            deniedStreak = 0
            previousSession = info
            setState(.connected(info))
        }
    }

    private var isHandshaking: Bool {
        switch state {
        case .connecting, .busy: return true
        default: return false
        }
    }

    private func resetTrackers(_ now: UInt64) {
        trackers.removeAll()
        rtt.reset()
        clock.reset()
        heartbeatSeq = 0
        commandSeq = 0
        lastTelemetryNs = now          // the 1000 ms telemetry rule counts from the handshake
        publishClock()
    }

    private func publishClock() {
        let copy = ClockCopy(smoothedRttMs: rtt.smoothedMs, clock: clock, lastTelemetryNs: lastTelemetryNs)
        clockCopy.withLock { $0 = copy }
    }
}
