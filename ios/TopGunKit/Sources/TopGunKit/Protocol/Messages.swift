import Foundation

// Wire structs of 3.1.4. Field names are those of the blueprint in lower camel case, holding wire-scaled integers.

public struct PacketHeader: Equatable, Sendable {
    public var type: MessageType; public var sessionID: UInt16; public var seq: UInt16
    public var timestampMs: UInt32; public var payloadLength: UInt16
    public init(type: MessageType, sessionID: UInt16, seq: UInt16, timestampMs: UInt32, payloadLength: UInt16) {
        self.type = type; self.sessionID = sessionID; self.seq = seq; self.timestampMs = timestampMs; self.payloadLength = payloadLength
    }
}

public struct HelloMessage: Equatable, Sendable {
    public var protoMin: UInt8; public var protoMax: UInt8; public var appCaps: AppCaps
    public var sessionNonce: UInt32; public var videoRxPort: UInt16; public var videoProfileReq: UInt8
    public var appBuild: UInt32
    public init(protoMin: UInt8 = 1, protoMax: UInt8 = 1, appCaps: AppCaps, sessionNonce: UInt32, videoRxPort: UInt16,
                videoProfileReq: UInt8, appBuild: UInt32) {
        self.protoMin = protoMin; self.protoMax = protoMax; self.appCaps = appCaps; self.sessionNonce = sessionNonce
        self.videoRxPort = videoRxPort; self.videoProfileReq = videoProfileReq; self.appBuild = appBuild
    }
}

public struct HelloAckMessage: Equatable, Sendable {
    public var result: HelloResult; public var protoVersion: UInt8; public var targetType: TargetType
    public var videoProfile: UInt8; public var sessionID: UInt16
    public var fwMajor: UInt8; public var fwMinor: UInt8; public var fwPatch: UInt16
    public var tiltMaxManual: UInt16; public var tiltMaxAssist: UInt16
    public var yawRateMaxManual: UInt16; public var yawRateMaxAssist: UInt16
    public var thrRelUp: UInt16; public var thrRelDown: UInt16
    public var sessionNonceEcho: UInt32; public var capabilities: Capabilities; public var bootID: UInt32
    public init(result: HelloResult, protoVersion: UInt8 = 1, targetType: TargetType, videoProfile: UInt8, sessionID: UInt16,
                fwMajor: UInt8, fwMinor: UInt8, fwPatch: UInt16, tiltMaxManual: UInt16 = 2000, tiltMaxAssist: UInt16 = 800,
                yawRateMaxManual: UInt16 = 1500, yawRateMaxAssist: UInt16 = 450, thrRelUp: UInt16 = 2000,
                thrRelDown: UInt16 = 1000, sessionNonceEcho: UInt32, capabilities: Capabilities, bootID: UInt32) {
        self.result = result; self.protoVersion = protoVersion; self.targetType = targetType; self.videoProfile = videoProfile
        self.sessionID = sessionID; self.fwMajor = fwMajor; self.fwMinor = fwMinor; self.fwPatch = fwPatch
        self.tiltMaxManual = tiltMaxManual; self.tiltMaxAssist = tiltMaxAssist; self.yawRateMaxManual = yawRateMaxManual
        self.yawRateMaxAssist = yawRateMaxAssist; self.thrRelUp = thrRelUp; self.thrRelDown = thrRelDown
        self.sessionNonceEcho = sessionNonceEcho; self.capabilities = capabilities; self.bootID = bootID
    }
}

public struct HeartbeatMessage: Equatable, Sendable {
    public var rttMs: UInt16; public var telemLossPermille: UInt16; public var videoFpsX10: UInt16
    public var videoDropPermille: UInt16; public var appFlags: AppFlags; public var phoneBattPct: UInt8
    public init(rttMs: UInt16, telemLossPermille: UInt16, videoFpsX10: UInt16, videoDropPermille: UInt16,
                appFlags: AppFlags, phoneBattPct: UInt8) {
        self.rttMs = rttMs; self.telemLossPermille = telemLossPermille; self.videoFpsX10 = videoFpsX10
        self.videoDropPermille = videoDropPermille; self.appFlags = appFlags; self.phoneBattPct = phoneBattPct
    }
}

public struct SetpointMessage: Equatable, Sendable {
    public var rollCmd: Int16; public var pitchCmd: Int16; public var yawRateCmd: Int16
    public var throttleCmd: Int16; public var source: SetpointSource; public var flags: SetpointFlags
    public var trackAgeMs: UInt16; public var trackQuality: UInt8; public var assistSubmode: AssistSubmode
    public init(rollCmd: Int16 = 0, pitchCmd: Int16 = 0, yawRateCmd: Int16 = 0, throttleCmd: Int16 = 0,
                source: SetpointSource = .touch, flags: SetpointFlags = [.thrRelative], trackAgeMs: UInt16 = 0xFFFF,
                trackQuality: UInt8 = 0, assistSubmode: AssistSubmode = .none) {
        self.rollCmd = rollCmd; self.pitchCmd = pitchCmd; self.yawRateCmd = yawRateCmd; self.throttleCmd = throttleCmd
        self.source = source; self.flags = flags; self.trackAgeMs = trackAgeMs; self.trackQuality = trackQuality
        self.assistSubmode = assistSubmode
    }
}

public struct CommandMessage: Equatable, Sendable {
    public var id: CommandID; public var cmdSeq: UInt16; public var arg0: Int32; public var arg1: Int32
    public init(id: CommandID, cmdSeq: UInt16, arg0: Int32 = 0, arg1: Int32 = 0) {
        self.id = id; self.cmdSeq = cmdSeq; self.arg0 = arg0; self.arg1 = arg1
    }
}

public struct CommandAckMessage: Equatable, Sendable {
    public var id: CommandID; public var result: CommandResult; public var cmdSeq: UInt16
    public var value: Int32; public var stateAfter: FlightState; public var prearmFailMask: PrearmFlags
    public init(id: CommandID, result: CommandResult, cmdSeq: UInt16, value: Int32, stateAfter: FlightState,
                prearmFailMask: PrearmFlags) {
        self.id = id; self.result = result; self.cmdSeq = cmdSeq; self.value = value; self.stateAfter = stateAfter
        self.prearmFailMask = prearmFailMask
    }
}

public struct TelemetryMessage: Equatable, Sendable {
    public var state: FlightState; public var lastReason: Reason; public var statusFlags: StatusFlags
    public var roll: Int16; public var pitch: Int16; public var yaw: Int16; public var yawRate: Int16
    public var vbatMv: UInt16; public var vbatCompMv: UInt16; public var currentCa: UInt16; public var mahUsed: UInt16
    public var throttleOut: UInt16; public var hoverThr: UInt16
    public var echoHbSeq: UInt16; public var echoHbHoldMs: UInt16
    public var lastSpSeq: UInt16; public var spAgeMs: UInt16; public var spLossPermille: UInt16
    public var rssiDbm: Int8; public var thrCeilingPct: UInt8
    public var prearmFailMask: PrearmFlags; public var altCm: Int16
    public init(state: FlightState, lastReason: Reason = .none, statusFlags: StatusFlags = [], roll: Int16 = 0, pitch: Int16 = 0,
                yaw: Int16 = 0, yawRate: Int16 = 0, vbatMv: UInt16 = 0, vbatCompMv: UInt16 = 0, currentCa: UInt16 = 0,
                mahUsed: UInt16 = 0, throttleOut: UInt16 = 0, hoverThr: UInt16 = 0, echoHbSeq: UInt16 = 0,
                echoHbHoldMs: UInt16 = 0, lastSpSeq: UInt16 = 0, spAgeMs: UInt16 = 0xFFFF, spLossPermille: UInt16 = 0,
                rssiDbm: Int8 = 0, thrCeilingPct: UInt8 = 100, prearmFailMask: PrearmFlags = [], altCm: Int16 = 0x7FFF) {
        self.state = state; self.lastReason = lastReason; self.statusFlags = statusFlags; self.roll = roll; self.pitch = pitch
        self.yaw = yaw; self.yawRate = yawRate; self.vbatMv = vbatMv; self.vbatCompMv = vbatCompMv; self.currentCa = currentCa
        self.mahUsed = mahUsed; self.throttleOut = throttleOut; self.hoverThr = hoverThr; self.echoHbSeq = echoHbSeq
        self.echoHbHoldMs = echoHbHoldMs; self.lastSpSeq = lastSpSeq; self.spAgeMs = spAgeMs
        self.spLossPermille = spLossPermille; self.rssiDbm = rssiDbm; self.thrCeilingPct = thrCeilingPct
        self.prearmFailMask = prearmFailMask; self.altCm = altCm
    }
}

public struct StatusMessage: Equatable, Sendable {
    public var uptimeS: UInt32; public var heapFreeKb: UInt16; public var heapMinKb: UInt16
    public var psramFreeKb: UInt16; public var heapLargestKb: UInt16
    public var cpu0Pct: UInt8; public var cpu1Pct: UInt8; public var loopMaxUs: UInt16
    public var camFpsX10: UInt16; public var txFpsX10: UInt16; public var framesDropped: UInt16
    public var videoProfile: UInt8; public var jpegQuality: UInt8; public var sdState: SDState
    public var degradeLevel: UInt8; public var tempC: Int8; public var resetReason: UInt8
    public var faultFlags: FaultFlags; public var fcModeCode: UInt8; public var wifiChannel: UInt8
    public init(uptimeS: UInt32 = 0, heapFreeKb: UInt16 = 0, heapMinKb: UInt16 = 0, psramFreeKb: UInt16 = 0,
                heapLargestKb: UInt16 = 0, cpu0Pct: UInt8 = 0, cpu1Pct: UInt8 = 0, loopMaxUs: UInt16 = 0,
                camFpsX10: UInt16 = 0, txFpsX10: UInt16 = 0, framesDropped: UInt16 = 0, videoProfile: UInt8 = 1,
                jpegQuality: UInt8 = 12, sdState: SDState = .noSlot, degradeLevel: UInt8 = 0, tempC: Int8 = 0,
                resetReason: UInt8 = 1, faultFlags: FaultFlags = [], fcModeCode: UInt8 = 0, wifiChannel: UInt8 = 1) {
        self.uptimeS = uptimeS; self.heapFreeKb = heapFreeKb; self.heapMinKb = heapMinKb; self.psramFreeKb = psramFreeKb
        self.heapLargestKb = heapLargestKb; self.cpu0Pct = cpu0Pct; self.cpu1Pct = cpu1Pct; self.loopMaxUs = loopMaxUs
        self.camFpsX10 = camFpsX10; self.txFpsX10 = txFpsX10; self.framesDropped = framesDropped
        self.videoProfile = videoProfile; self.jpegQuality = jpegQuality; self.sdState = sdState
        self.degradeLevel = degradeLevel; self.tempC = tempC; self.resetReason = resetReason; self.faultFlags = faultFlags
        self.fcModeCode = fcModeCode; self.wifiChannel = wifiChannel
    }
}

public struct EventMessage: Equatable, Sendable {
    public var code: EventCode; public var severity: UInt8; public var argCount: UInt8
    public var arg0: Int32; public var arg1: Int32; public var arg2: Int32
    public init(code: EventCode, severity: UInt8, argCount: UInt8, arg0: Int32 = 0, arg1: Int32 = 0, arg2: Int32 = 0) {
        self.code = code; self.severity = severity; self.argCount = argCount; self.arg0 = arg0; self.arg1 = arg1; self.arg2 = arg2
    }
}

public struct VideoChunkHeader: Equatable, Sendable {
    public var frameID: UInt16; public var chunkIndex: UInt8; public var chunkCount: UInt8
    public var frameLength: UInt32; public var captureTsMs: UInt32
    public init(frameID: UInt16, chunkIndex: UInt8, chunkCount: UInt8, frameLength: UInt32, captureTsMs: UInt32) {
        self.frameID = frameID; self.chunkIndex = chunkIndex; self.chunkCount = chunkCount
        self.frameLength = frameLength; self.captureTsMs = captureTsMs
    }
}

// Models in engineering units.

/// TELEMETRY in engineering units. nil means the sentinel of 3.1.4.
public struct TelemetrySample: Equatable, Sendable {
    public var receivedAtNs: UInt64
    public var droneTimestampMs: UInt32
    public var state: FlightState; public var lastReason: Reason; public var statusFlags: StatusFlags; public var prearm: PrearmFlags
    public var rollDeg: Double; public var pitchDeg: Double; public var yawDeg: Double; public var yawRateDps: Double?
    public var vbatV: Double; public var vbatCompV: Double; public var currentA: Double?; public var mahUsed: Int?
    public var throttleOut: Double; public var hoverThrottle: Double; public var throttleCeiling: Double      // 0...1
    public var setpointAgeMs: Int; public var setpointLossPermille: Int; public var rssiDbm: Int?; public var altitudeM: Double?

    public init(_ m: TelemetryMessage, header: PacketHeader, receivedAtNs: UInt64) {
        self.receivedAtNs = receivedAtNs
        droneTimestampMs = header.timestampMs
        state = m.state; lastReason = m.lastReason; statusFlags = m.statusFlags; prearm = m.prearmFailMask
        rollDeg = Double(m.roll) / 100; pitchDeg = Double(m.pitch) / 100; yawDeg = Double(m.yaw) / 100
        yawRateDps = m.yawRate == 0x7FFF ? nil : Double(m.yawRate) / 10
        vbatV = Double(m.vbatMv) / 1000; vbatCompV = Double(m.vbatCompMv) / 1000
        // Without a current sensor the drone reports 0 current and 0 mAh (5.5); 0 is shown as unknown.
        currentA = m.currentCa == 0 && m.mahUsed == 0 ? nil : Double(m.currentCa) / 100
        mahUsed = m.currentCa == 0 && m.mahUsed == 0 ? nil : Int(m.mahUsed)
        throttleOut = Double(m.throttleOut) / 10000; hoverThrottle = Double(m.hoverThr) / 10000
        throttleCeiling = Double(m.thrCeilingPct) / 100
        setpointAgeMs = Int(m.spAgeMs); setpointLossPermille = Int(m.spLossPermille)
        rssiDbm = m.rssiDbm == 0 ? nil : Int(m.rssiDbm)
        altitudeM = m.altCm == 0x7FFF ? nil : Double(m.altCm) / 100
    }
}

/// The limits of HELLO_ACK in engineering units.
public struct DroneLimits: Equatable, Sendable {
    public var tiltMaxManualDeg: Double; public var tiltMaxAssistDeg: Double
    public var yawRateMaxManualDps: Double; public var yawRateMaxAssistDps: Double
    public var thrRelUp: Double; public var thrRelDown: Double

    public init(_ ack: HelloAckMessage) {
        tiltMaxManualDeg = Double(ack.tiltMaxManual) / 100; tiltMaxAssistDeg = Double(ack.tiltMaxAssist) / 100
        yawRateMaxManualDps = Double(ack.yawRateMaxManual) / 10; yawRateMaxAssistDps = Double(ack.yawRateMaxAssist) / 10
        thrRelUp = Double(ack.thrRelUp) / 10000; thrRelDown = Double(ack.thrRelDown) / 10000
    }

    public init(tiltMaxManualDeg: Double = 20, tiltMaxAssistDeg: Double = 8, yawRateMaxManualDps: Double = 150,
                yawRateMaxAssistDps: Double = 45, thrRelUp: Double = 0.2, thrRelDown: Double = 0.1) {
        self.tiltMaxManualDeg = tiltMaxManualDeg; self.tiltMaxAssistDeg = tiltMaxAssistDeg
        self.yawRateMaxManualDps = yawRateMaxManualDps; self.yawRateMaxAssistDps = yawRateMaxAssistDps
        self.thrRelUp = thrRelUp; self.thrRelDown = thrRelDown
    }
}
