import XCTest
@testable import TopGunKit

/// The golden vectors of 3.1.7, encoded and decoded, plus the receiver checks of 3.1.6.
final class PacketCodecTests: XCTestCase {
    private func bytes(_ d: Data) -> [UInt8] { [UInt8](d) }

    func testCRCCheckValue() {
        XCTAssertEqual(CRC16.ccittFalse(GoldenVectors.crcCheckInput), GoldenVectors.crc16Check)
        XCTAssertEqual(PacketCodec.crc16(Data(GoldenVectors.crcCheckInput)), 0x29B1)
    }

    func testHelloVector() throws {
        let m = HelloMessage(protoMin: 1, protoMax: 1, appCaps: AppCaps(rawValue: 0x000B), sessionNonce: 0xC0FF_EE01,
                             videoRxPort: 50123, videoProfileReq: 1, appBuild: 100)
        let d = PacketCodec.encodeHello(m, seq: 0, timestampMs: 1000)
        XCTAssertEqual(bytes(d), GoldenVectors.hello)
        let (h, p) = try PacketCodec.decodeHeader(d, accepting: PacketCodec.appToDroneTypes)
        XCTAssertEqual(h.type, .hello)
        XCTAssertEqual(h.sessionID, 0)
        XCTAssertEqual(h.timestampMs, 1000)
        XCTAssertEqual(try PacketCodec.decodeHello(p), m)
    }

    func testHeartbeatVector() throws {
        let m = HeartbeatMessage(rttMs: 18, telemLossPermille: 0, videoFpsX10: 198, videoDropPermille: 12,
                                 appFlags: AppFlags(rawValue: 0x0081), phoneBattPct: 87)
        let d = PacketCodec.encodeHeartbeat(m, sessionID: 0x1A2B, seq: 7, timestampMs: 123_400)
        XCTAssertEqual(bytes(d), GoldenVectors.heartbeat)
        let (_, p) = try PacketCodec.decodeHeader(d, accepting: PacketCodec.appToDroneTypes)
        XCTAssertEqual(try PacketCodec.decodeHeartbeat(p), m)
    }

    func testSetpointVector() throws {
        let m = SetpointMessage(rollCmd: 500, pitchCmd: -250, yawRateCmd: 300, throttleCmd: 1500, source: .touch,
                                flags: SetpointFlags(rawValue: 0x05), trackAgeMs: 0xFFFF, trackQuality: 0, assistSubmode: .none)
        let d = PacketCodec.encodeSetpoint(m, sessionID: 0x1A2B, seq: 258, timestampMs: 123_456)
        XCTAssertEqual(bytes(d), GoldenVectors.setpoint)
        let (h, p) = try PacketCodec.decodeHeader(d, accepting: PacketCodec.appToDroneTypes)
        XCTAssertEqual(h.seq, 258)
        XCTAssertEqual(try PacketCodec.decodeSetpoint(p), m)
    }

    func testCommandVector() throws {
        let m = CommandMessage(id: .arm, cmdSeq: 42, arg0: TGLP.armToken, arg1: 0)
        let d = PacketCodec.encodeCommand(m, sessionID: 0x1A2B, seq: 3, timestampMs: 123_000)
        XCTAssertEqual(bytes(d), GoldenVectors.command)
        let (_, p) = try PacketCodec.decodeHeader(d, accepting: PacketCodec.appToDroneTypes)
        XCTAssertEqual(try PacketCodec.decodeCommand(p), m)
    }

    func testCommandAckVector() throws {
        let m = CommandAckMessage(id: .arm, result: .ok, cmdSeq: 42, value: 0, stateAfter: .armedIdle, prearmFailMask: [])
        XCTAssertEqual(bytes(PacketCodec.encodeCommandAck(m, sessionID: 0x1A2B, seq: 5, timestampMs: 5000)),
                       GoldenVectors.commandAck)
        let (h, p) = try PacketCodec.decodeHeader(Data(GoldenVectors.commandAck))
        XCTAssertEqual(h.type, .commandAck)
        XCTAssertEqual(try PacketCodec.decodeCommandAck(p), m)
    }

    func testEventVector() throws {
        let m = EventMessage(code: .stateChange, severity: 1, argCount: 3, arg0: 2, arg1: 3, arg2: 4)
        XCTAssertEqual(bytes(PacketCodec.encodeEvent(m, sessionID: 0x1A2B, seq: 9, timestampMs: 5001)), GoldenVectors.event)
        let (_, p) = try PacketCodec.decodeHeader(Data(GoldenVectors.event))
        XCTAssertEqual(try PacketCodec.decodeEvent(p), m)
    }

    func testVideoChunkVector() throws {
        let header = VideoChunkHeader(frameID: 0x0042, chunkIndex: 0, chunkCount: 15, frameLength: 20480, captureTsMs: 987_654)
        let d = PacketCodec.encodeVideoChunk(header, data: Data(count: 1400), sessionID: 0x1A2B, seq: 900, timestampMs: 987_700)
        let b = bytes(d)
        XCTAssertEqual(b.count, 26 + 1400 + 2)
        XCTAssertEqual(Array(b[0..<26]), GoldenVectors.videoHeader)
        XCTAssertEqual(UInt16(b[b.count - 2]) | UInt16(b[b.count - 1]) << 8, GoldenVectors.videoCRC)
        let decoded = try PacketCodec.decodeVideoChunk(d)
        XCTAssertEqual(decoded.chunk, header)
        XCTAssertEqual(decoded.header.sessionID, 0x1A2B)
        XCTAssertEqual(decoded.data.count, 1400)
    }

    func testVideoChunkChecks() {
        // chunk_count must be ceil(frame_len / 1400).
        let bad = VideoChunkHeader(frameID: 1, chunkIndex: 0, chunkCount: 2, frameLength: 1000, captureTsMs: 0)
        let d1 = PacketCodec.encodeVideoChunk(bad, data: Data(count: 1000), sessionID: 1, seq: 1, timestampMs: 0)
        XCTAssertThrowsError(try PacketCodec.decodeVideoChunk(d1)) { XCTAssertEqual($0 as? CodecError, .length) }
        // Every chunk but the last carries exactly 1400 bytes.
        let short = VideoChunkHeader(frameID: 1, chunkIndex: 0, chunkCount: 2, frameLength: 2000, captureTsMs: 0)
        let d2 = PacketCodec.encodeVideoChunk(short, data: Data(count: 600), sessionID: 1, seq: 1, timestampMs: 0)
        XCTAssertThrowsError(try PacketCodec.decodeVideoChunk(d2)) { XCTAssertEqual($0 as? CodecError, .length) }
        // A corrupted sub-header fails the CRC.
        let good = VideoChunkHeader(frameID: 1, chunkIndex: 0, chunkCount: 1, frameLength: 10, captureTsMs: 0)
        var b = bytes(PacketCodec.encodeVideoChunk(good, data: Data(count: 10), sessionID: 1, seq: 1, timestampMs: 0))
        b[16] ^= 0x01
        XCTAssertThrowsError(try PacketCodec.decodeVideoChunk(Data(b))) { XCTAssertEqual($0 as? CodecError, .crc) }
    }

    func testHeaderRejections() {
        var b = GoldenVectors.commandAck
        b[0] = 0x00
        XCTAssertThrowsError(try PacketCodec.decodeHeader(Data(b))) { XCTAssertEqual($0 as? CodecError, .magic) }
        b = GoldenVectors.commandAck
        b[2] = 2
        XCTAssertThrowsError(try PacketCodec.decodeHeader(Data(b))) { XCTAssertEqual($0 as? CodecError, .version) }
        b = GoldenVectors.commandAck
        b[b.count - 1] ^= 0xFF
        XCTAssertThrowsError(try PacketCodec.decodeHeader(Data(b))) { XCTAssertEqual($0 as? CodecError, .crc) }
        XCTAssertThrowsError(try PacketCodec.decodeHeader(Data(GoldenVectors.commandAck.prefix(10)))) {
            XCTAssertEqual($0 as? CodecError, .short)
        }
        // An app-to-drone type on the app's control socket is refused.
        XCTAssertThrowsError(try PacketCodec.decodeHeader(Data(GoldenVectors.setpoint))) {
            XCTAssertEqual($0 as? CodecError, .type)
        }
    }

    func testUnknownEnumValueIsRejected() throws {
        // COMMAND_ACK with result 0xEE.
        var b = GoldenVectors.commandAck
        b[15] = 0xEE
        let (_, p) = try PacketCodec.decodeHeader(fixCRC(b))
        XCTAssertThrowsError(try PacketCodec.decodeCommandAck(p)) { XCTAssertEqual($0 as? CodecError, .value) }
    }

    func testSequenceWrapRule() {
        var t = SequenceTracker()
        XCTAssertTrue(t.accept(0xFFFE))
        XCTAssertTrue(t.accept(0xFFFF))
        XCTAssertTrue(t.accept(0x0000))      // wraps forward
        XCTAssertFalse(t.accept(0xFFFF))     // older
        XCTAssertFalse(t.accept(0x0000))     // duplicate
        XCTAssertTrue(t.accept(0x0005))
    }

    /// Recomputes the trailing CRC after a test edits a control datagram.
    private func fixCRC(_ b: [UInt8]) -> Data {
        var out = Array(b.dropLast(2))
        let crc = CRC16.ccittFalse(out)
        out.append(UInt8(crc & 0xFF)); out.append(UInt8(crc >> 8))
        return Data(out)
    }
}
