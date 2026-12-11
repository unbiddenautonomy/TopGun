import Foundation

/// Every case is a drop counter of 3.1.6. `value` is an enum field holding a value the app does not know.
public enum CodecError: Error, Equatable, Hashable, Sendable { case short, magic, version, type, length, crc, reserved, value }

/// TGLP v1 encoders and decoders (3.1.2 to 3.1.6). Pure functions over Data.
public enum PacketCodec {
    public static let droneToAppTypes: Set<MessageType> = [.helloAck, .telemetry, .status, .commandAck, .event]
    public static let appToDroneTypes: Set<MessageType> = [.hello, .heartbeat, .setpoint, .command]

    public static func crc16(_ bytes: Data, initial: UInt16 = 0xFFFF) -> UInt16 {
        CRC16.ccittFalse(bytes, initial: initial)
    }

    // MARK: Header

    /// Steps 1 to 6 of 3.1.6 for a control datagram of type 0x81 to 0x85.
    public static func decodeHeader(_ datagram: Data) throws -> (header: PacketHeader, payload: Data) {
        try decodeHeader(datagram, accepting: droneToAppTypes)
    }

    /// Steps 1 to 6 for any set of control types. The drone direction (0x01 to 0x04) is used by tests and the mock drone.
    public static func decodeHeader(_ datagram: Data, accepting: Set<MessageType>) throws -> (header: PacketHeader, payload: Data) {
        let b = [UInt8](datagram)
        guard b.count >= TGLP.headerLength + TGLP.crcLength, b.count <= TGLP.maxDatagram else { throw CodecError.short }
        guard b[0] == TGLP.magic0, b[1] == TGLP.magic1 else { throw CodecError.magic }
        guard b[2] == TGLP.version else { throw CodecError.version }
        guard let type = MessageType(rawValue: b[3]), accepting.contains(type), let fixed = TGLP.payloadLength(type) else {
            throw CodecError.type
        }
        var r = ByteReader(b, offset: 4)
        let sessionID = r.u16(), seq = r.u16(), ts = r.u32(), payloadLength = r.u16()
        guard Int(payloadLength) == fixed, b.count == TGLP.headerLength + fixed + TGLP.crcLength else { throw CodecError.length }
        let crcOffset = TGLP.headerLength + fixed
        let crc = UInt16(b[crcOffset]) | (UInt16(b[crcOffset + 1]) << 8)
        guard CRC16.ccittFalse(b[0..<crcOffset]) == crc else { throw CodecError.crc }
        let header = PacketHeader(type: type, sessionID: sessionID, seq: seq, timestampMs: ts, payloadLength: payloadLength)
        return (header, Data(b[TGLP.headerLength..<crcOffset]))
    }

    private static func frame(_ type: MessageType, sessionID: UInt16, seq: UInt16, timestampMs: UInt32, payload: [UInt8]) -> Data {
        var w = ByteWriter(capacity: TGLP.headerLength + payload.count + TGLP.crcLength)
        w.u8(TGLP.magic0); w.u8(TGLP.magic1); w.u8(TGLP.version); w.u8(type.rawValue)
        w.u16(sessionID); w.u16(seq); w.u32(timestampMs); w.u16(UInt16(payload.count))
        w.append(payload)
        let crc = CRC16.ccittFalse(w.bytes)
        w.u16(crc)
        return Data(w.bytes)
    }

    private static func reader(_ payload: Data, _ type: MessageType) throws -> ByteReader {
        let b = [UInt8](payload)
        guard let n = TGLP.payloadLength(type), b.count == n else { throw CodecError.length }
        return ByteReader(b)
    }

    private static func enumValue<E: RawRepresentable>(_ raw: E.RawValue, _ type: E.Type) throws -> E {
        guard let v = E(rawValue: raw) else { throw CodecError.value }
        return v
    }

    // MARK: App to drone

    public static func encodeHello(_ m: HelloMessage, seq: UInt16, timestampMs: UInt32) -> Data {
        var w = ByteWriter()
        w.u8(m.protoMin); w.u8(m.protoMax); w.u16(m.appCaps.rawValue); w.u32(m.sessionNonce); w.u16(m.videoRxPort)
        w.u8(m.videoProfileReq); w.u8(0); w.u32(m.appBuild)
        return frame(.hello, sessionID: 0, seq: seq, timestampMs: timestampMs, payload: w.bytes)
    }

    public static func encodeHeartbeat(_ m: HeartbeatMessage, sessionID: UInt16, seq: UInt16, timestampMs: UInt32) -> Data {
        var w = ByteWriter()
        w.u16(m.rttMs); w.u16(m.telemLossPermille); w.u16(m.videoFpsX10); w.u16(m.videoDropPermille)
        w.u16(m.appFlags.rawValue); w.u8(m.phoneBattPct); w.u8(0)
        return frame(.heartbeat, sessionID: sessionID, seq: seq, timestampMs: timestampMs, payload: w.bytes)
    }

    public static func encodeSetpoint(_ m: SetpointMessage, sessionID: UInt16, seq: UInt16, timestampMs: UInt32) -> Data {
        var w = ByteWriter()
        w.i16(m.rollCmd); w.i16(m.pitchCmd); w.i16(m.yawRateCmd); w.i16(m.throttleCmd)
        w.u8(m.source.rawValue); w.u8(m.flags.rawValue); w.u16(m.trackAgeMs); w.u8(m.trackQuality)
        w.u8(m.assistSubmode.rawValue); w.u16(0)
        return frame(.setpoint, sessionID: sessionID, seq: seq, timestampMs: timestampMs, payload: w.bytes)
    }

    public static func encodeCommand(_ m: CommandMessage, sessionID: UInt16, seq: UInt16, timestampMs: UInt32) -> Data {
        var w = ByteWriter()
        w.u8(m.id.rawValue); w.u8(0); w.u16(m.cmdSeq); w.i32(m.arg0); w.i32(m.arg1)
        return frame(.command, sessionID: sessionID, seq: seq, timestampMs: timestampMs, payload: w.bytes)
    }

    public static func decodeHello(_ payload: Data) throws -> HelloMessage {
        var r = try reader(payload, .hello)
        let pmin = r.u8(), pmax = r.u8(), caps = r.u16(), nonce = r.u32(), port = r.u16(), profile = r.u8(), reserved = r.u8()
        let build = r.u32()
        guard reserved == 0, caps & AppCaps.reservedMask == 0 else { throw CodecError.reserved }
        return HelloMessage(protoMin: pmin, protoMax: pmax, appCaps: AppCaps(rawValue: caps), sessionNonce: nonce,
                            videoRxPort: port, videoProfileReq: profile, appBuild: build)
    }

    public static func decodeHeartbeat(_ payload: Data) throws -> HeartbeatMessage {
        var r = try reader(payload, .heartbeat)
        let rtt = r.u16(), loss = r.u16(), fps = r.u16(), drop = r.u16(), flags = r.u16(), batt = r.u8(), reserved = r.u8()
        guard reserved == 0, flags & AppFlags.reservedMask == 0 else { throw CodecError.reserved }
        return HeartbeatMessage(rttMs: rtt, telemLossPermille: loss, videoFpsX10: fps, videoDropPermille: drop,
                                appFlags: AppFlags(rawValue: flags), phoneBattPct: batt)
    }

    public static func decodeSetpoint(_ payload: Data) throws -> SetpointMessage {
        var r = try reader(payload, .setpoint)
        let roll = r.i16(), pitch = r.i16(), yaw = r.i16(), thr = r.i16()
        let source = r.u8(), flags = r.u8(), age = r.u16(), quality = r.u8(), submode = r.u8(), reserved = r.u16()
        guard reserved == 0, flags & SetpointFlags.reservedMask == 0 else { throw CodecError.reserved }
        return SetpointMessage(rollCmd: roll, pitchCmd: pitch, yawRateCmd: yaw, throttleCmd: thr,
                               source: try enumValue(source, SetpointSource.self), flags: SetpointFlags(rawValue: flags),
                               trackAgeMs: age, trackQuality: quality, assistSubmode: try enumValue(submode, AssistSubmode.self))
    }

    public static func decodeCommand(_ payload: Data) throws -> CommandMessage {
        var r = try reader(payload, .command)
        let id = r.u8(), cmdFlags = r.u8(), seq = r.u16(), a0 = r.i32(), a1 = r.i32()
        guard cmdFlags == 0 else { throw CodecError.reserved }
        return CommandMessage(id: try enumValue(id, CommandID.self), cmdSeq: seq, arg0: a0, arg1: a1)
    }

    // MARK: Drone to app

    public static func encodeHelloAck(_ m: HelloAckMessage, sessionID: UInt16, seq: UInt16, timestampMs: UInt32) -> Data {
        var w = ByteWriter()
        w.u8(m.result.rawValue); w.u8(m.protoVersion); w.u8(m.targetType.rawValue); w.u8(m.videoProfile)
        w.u16(m.sessionID); w.u8(m.fwMajor); w.u8(m.fwMinor); w.u16(m.fwPatch)
        w.u16(m.tiltMaxManual); w.u16(m.tiltMaxAssist); w.u16(m.yawRateMaxManual); w.u16(m.yawRateMaxAssist)
        w.u16(m.thrRelUp); w.u16(m.thrRelDown); w.u16(0)
        w.u32(m.sessionNonceEcho); w.u32(m.capabilities.rawValue); w.u32(m.bootID)
        return frame(.helloAck, sessionID: sessionID, seq: seq, timestampMs: timestampMs, payload: w.bytes)
    }

    public static func decodeHelloAck(_ payload: Data) throws -> HelloAckMessage {
        var r = try reader(payload, .helloAck)
        let result = r.u8(), proto = r.u8(), target = r.u8(), profile = r.u8(), sid = r.u16()
        let major = r.u8(), minor = r.u8(), patch = r.u16()
        let tm = r.u16(), ta = r.u16(), ym = r.u16(), ya = r.u16(), up = r.u16(), down = r.u16(), reserved = r.u16()
        let nonce = r.u32(), caps = r.u32(), boot = r.u32()
        guard reserved == 0 else { throw CodecError.reserved }
        return HelloAckMessage(result: try enumValue(result, HelloResult.self), protoVersion: proto,
                               targetType: try enumValue(target, TargetType.self), videoProfile: profile, sessionID: sid,
                               fwMajor: major, fwMinor: minor, fwPatch: patch, tiltMaxManual: tm, tiltMaxAssist: ta,
                               yawRateMaxManual: ym, yawRateMaxAssist: ya, thrRelUp: up, thrRelDown: down,
                               sessionNonceEcho: nonce, capabilities: Capabilities(rawValue: caps), bootID: boot)
    }

    public static func encodeTelemetry(_ m: TelemetryMessage, sessionID: UInt16, seq: UInt16, timestampMs: UInt32) -> Data {
        var w = ByteWriter()
        w.u8(m.state.rawValue); w.u8(m.lastReason.rawValue); w.u16(m.statusFlags.rawValue)
        w.i16(m.roll); w.i16(m.pitch); w.i16(m.yaw); w.i16(m.yawRate)
        w.u16(m.vbatMv); w.u16(m.vbatCompMv); w.u16(m.currentCa); w.u16(m.mahUsed); w.u16(m.throttleOut); w.u16(m.hoverThr)
        w.u16(m.echoHbSeq); w.u16(m.echoHbHoldMs); w.u16(m.lastSpSeq); w.u16(m.spAgeMs); w.u16(m.spLossPermille)
        w.i8(m.rssiDbm); w.u8(m.thrCeilingPct); w.u16(m.prearmFailMask.rawValue); w.i16(m.altCm)
        return frame(.telemetry, sessionID: sessionID, seq: seq, timestampMs: timestampMs, payload: w.bytes)
    }

    public static func decodeTelemetry(_ payload: Data) throws -> TelemetryMessage {
        var r = try reader(payload, .telemetry)
        let state = r.u8(), reason = r.u8(), flags = r.u16()
        let roll = r.i16(), pitch = r.i16(), yaw = r.i16(), yawRate = r.i16()
        let vbat = r.u16(), comp = r.u16(), cur = r.u16(), mah = r.u16(), thr = r.u16(), hover = r.u16()
        let hbSeq = r.u16(), hbHold = r.u16(), spSeq = r.u16(), spAge = r.u16(), spLoss = r.u16()
        let rssi = r.i8(), ceil = r.u8(), prearm = r.u16(), alt = r.i16()
        return TelemetryMessage(state: try enumValue(state, FlightState.self), lastReason: try enumValue(reason, Reason.self),
                                statusFlags: StatusFlags(rawValue: flags), roll: roll, pitch: pitch, yaw: yaw, yawRate: yawRate,
                                vbatMv: vbat, vbatCompMv: comp, currentCa: cur, mahUsed: mah, throttleOut: thr, hoverThr: hover,
                                echoHbSeq: hbSeq, echoHbHoldMs: hbHold, lastSpSeq: spSeq, spAgeMs: spAge,
                                spLossPermille: spLoss, rssiDbm: rssi, thrCeilingPct: ceil,
                                prearmFailMask: PrearmFlags(rawValue: prearm), altCm: alt)
    }

    public static func encodeStatus(_ m: StatusMessage, sessionID: UInt16, seq: UInt16, timestampMs: UInt32) -> Data {
        var w = ByteWriter()
        w.u32(m.uptimeS); w.u16(m.heapFreeKb); w.u16(m.heapMinKb); w.u16(m.psramFreeKb); w.u16(m.heapLargestKb)
        w.u8(m.cpu0Pct); w.u8(m.cpu1Pct); w.u16(m.loopMaxUs); w.u16(m.camFpsX10); w.u16(m.txFpsX10); w.u16(m.framesDropped)
        w.u8(m.videoProfile); w.u8(m.jpegQuality); w.u8(m.sdState.rawValue); w.u8(m.degradeLevel); w.i8(m.tempC)
        w.u8(m.resetReason); w.u16(m.faultFlags.rawValue); w.u8(m.fcModeCode); w.u8(m.wifiChannel)
        return frame(.status, sessionID: sessionID, seq: seq, timestampMs: timestampMs, payload: w.bytes)
    }

    public static func decodeStatus(_ payload: Data) throws -> StatusMessage {
        var r = try reader(payload, .status)
        let up = r.u32(), hf = r.u16(), hm = r.u16(), ps = r.u16(), hl = r.u16(), c0 = r.u8(), c1 = r.u8(), loop = r.u16()
        let cam = r.u16(), tx = r.u16(), dropped = r.u16(), profile = r.u8(), quality = r.u8(), sd = r.u8(), level = r.u8()
        let temp = r.i8(), reset = r.u8(), faults = r.u16(), fc = r.u8(), channel = r.u8()
        return StatusMessage(uptimeS: up, heapFreeKb: hf, heapMinKb: hm, psramFreeKb: ps, heapLargestKb: hl, cpu0Pct: c0,
                             cpu1Pct: c1, loopMaxUs: loop, camFpsX10: cam, txFpsX10: tx, framesDropped: dropped,
                             videoProfile: profile, jpegQuality: quality, sdState: try enumValue(sd, SDState.self),
                             degradeLevel: level, tempC: temp, resetReason: reset, faultFlags: FaultFlags(rawValue: faults),
                             fcModeCode: fc, wifiChannel: channel)
    }

    public static func encodeCommandAck(_ m: CommandAckMessage, sessionID: UInt16, seq: UInt16, timestampMs: UInt32) -> Data {
        var w = ByteWriter()
        w.u8(m.id.rawValue); w.u8(m.result.rawValue); w.u16(m.cmdSeq); w.i32(m.value); w.u8(m.stateAfter.rawValue); w.u8(0)
        w.u16(m.prearmFailMask.rawValue)
        return frame(.commandAck, sessionID: sessionID, seq: seq, timestampMs: timestampMs, payload: w.bytes)
    }

    public static func decodeCommandAck(_ payload: Data) throws -> CommandAckMessage {
        var r = try reader(payload, .commandAck)
        let id = r.u8(), result = r.u8(), seq = r.u16(), value = r.i32(), state = r.u8(), reserved = r.u8(), mask = r.u16()
        guard reserved == 0 else { throw CodecError.reserved }
        return CommandAckMessage(id: try enumValue(id, CommandID.self), result: try enumValue(result, CommandResult.self),
                                 cmdSeq: seq, value: value, stateAfter: try enumValue(state, FlightState.self),
                                 prearmFailMask: PrearmFlags(rawValue: mask))
    }

    public static func encodeEvent(_ m: EventMessage, sessionID: UInt16, seq: UInt16, timestampMs: UInt32) -> Data {
        var w = ByteWriter()
        w.u16(m.code.rawValue); w.u8(m.severity); w.u8(m.argCount); w.i32(m.arg0); w.i32(m.arg1); w.i32(m.arg2)
        return frame(.event, sessionID: sessionID, seq: seq, timestampMs: timestampMs, payload: w.bytes)
    }

    public static func decodeEvent(_ payload: Data) throws -> EventMessage {
        var r = try reader(payload, .event)
        let code = r.u16(), severity = r.u8(), count = r.u8(), a0 = r.i32(), a1 = r.i32(), a2 = r.i32()
        return EventMessage(code: try enumValue(code, EventCode.self), severity: severity, argCount: count,
                            arg0: a0, arg1: a1, arg2: a2)
    }

    // MARK: Video

    public static func encodeVideoChunk(_ h: VideoChunkHeader, data: Data, sessionID: UInt16, seq: UInt16,
                                        timestampMs: UInt32) -> Data {
        var w = ByteWriter(capacity: 28 + data.count)
        w.u8(TGLP.magic0); w.u8(TGLP.magic1); w.u8(TGLP.version); w.u8(MessageType.videoChunk.rawValue)
        w.u16(sessionID); w.u16(seq); w.u32(timestampMs); w.u16(UInt16(TGLP.videoSubHeaderLength + data.count))
        w.u16(h.frameID); w.u8(h.chunkIndex); w.u8(h.chunkCount); w.u32(h.frameLength); w.u32(h.captureTsMs)
        let crc = CRC16.ccittFalse(w.bytes)      // the CRC covers bytes 0 to 25 only
        w.append([UInt8](data))
        w.u16(crc)
        return Data(w.bytes)
    }

    /// Header, sub-header, data, and the CRC of bytes 0 to 25, with the extra checks of 3.1.6.
    public static func decodeVideoChunk(_ datagram: Data) throws -> (header: PacketHeader, chunk: VideoChunkHeader, data: Data) {
        let b = [UInt8](datagram)
        let headTotal = TGLP.headerLength + TGLP.videoSubHeaderLength
        guard b.count >= headTotal + 1 + TGLP.crcLength,
              b.count <= headTotal + TGLP.videoChunkDataMax + TGLP.crcLength else { throw CodecError.short }
        guard b[0] == TGLP.magic0, b[1] == TGLP.magic1 else { throw CodecError.magic }
        guard b[2] == TGLP.version else { throw CodecError.version }
        guard b[3] == MessageType.videoChunk.rawValue else { throw CodecError.type }
        var r = ByteReader(b, offset: 4)
        let sid = r.u16(), seq = r.u16(), ts = r.u32(), payloadLength = r.u16()
        guard Int(payloadLength) + TGLP.headerLength + TGLP.crcLength == b.count else { throw CodecError.length }
        let crc = UInt16(b[b.count - 2]) | (UInt16(b[b.count - 1]) << 8)
        guard CRC16.ccittFalse(b[0..<headTotal]) == crc else { throw CodecError.crc }
        let frameID = r.u16(), idx = r.u8(), count = r.u8(), frameLength = r.u32(), capture = r.u32()
        let dataLength = Int(payloadLength) - TGLP.videoSubHeaderLength
        guard frameLength > 0, frameLength <= UInt32(TGLP.maxFrameLength) else { throw CodecError.length }
        let expected = (Int(frameLength) + TGLP.videoChunkDataMax - 1) / TGLP.videoChunkDataMax
        guard count > 0, Int(count) == expected, idx < count else { throw CodecError.length }
        let expectedLength = Int(idx) + 1 < Int(count) ? TGLP.videoChunkDataMax
                                                       : Int(frameLength) - Int(idx) * TGLP.videoChunkDataMax
        guard dataLength == expectedLength else { throw CodecError.length }
        let header = PacketHeader(type: .videoChunk, sessionID: sid, seq: seq, timestampMs: ts, payloadLength: payloadLength)
        let chunk = VideoChunkHeader(frameID: frameID, chunkIndex: idx, chunkCount: count, frameLength: frameLength,
                                     captureTsMs: capture)
        return (header, chunk, Data(b[headTotal..<(b.count - TGLP.crcLength)]))
    }
}
