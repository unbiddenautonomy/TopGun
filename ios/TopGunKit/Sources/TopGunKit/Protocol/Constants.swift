import Foundation

/// Wire constants of TGLP v1 (blueprint 3.1).
public enum TGLP {
    public static let magic0: UInt8 = 0x54, magic1: UInt8 = 0x47, version: UInt8 = 1
    public static let headerLength = 14, crcLength = 2, videoSubHeaderLength = 12
    public static let videoChunkDataMax = 1400, maxFrameLength = 357_000
    public static let maxDatagram = 256
    public static let droneAddress = "192.168.4.1"
    public static let controlPort: UInt16 = 47800, videoPort: UInt16 = 47801
    public static let armToken: Int32 = 0x41524D21, rebootToken: Int32 = 0x52424F54

    /// Payload length of each fixed-size control message (3.1.4).
    public static func payloadLength(_ type: MessageType) -> Int? {
        switch type {
        case .hello: return 16
        case .heartbeat: return 12
        case .setpoint: return 16
        case .command: return 12
        case .helloAck: return 36
        case .telemetry: return 40
        case .status: return 32
        case .commandAck: return 12
        case .event: return 16
        case .videoChunk: return nil
        }
    }
}

/// Timer constants of 3.2 that the app uses, in milliseconds.
public enum Timing {
    public static let setpointPeriod = 20, heartbeatPeriod = 100, helloRetry = 200
    public static let commandRetry = 50, commandMaxSends = 10, estopHold = 250
    public static let plannerOutputValid = 150, trackAgeMax = 250, frameAgeMax = 250
    public static let telemetryStale = 300, telemetryLost = 1000, partialFrameTimeout = 100
}

func nsToMs(_ ns: UInt64) -> Double { Double(ns) / 1_000_000.0 }
func msToNs(_ ms: Int) -> UInt64 { UInt64(max(0, ms)) * 1_000_000 }
func msDoubleToNs(_ ms: Double) -> UInt64 { ms <= 0 ? 0 : UInt64(ms * 1_000_000.0) }

/// Elapsed milliseconds from `earlierNs` to `laterNs`, 0 when the clock went backwards.
func elapsedMs(_ earlierNs: UInt64, _ laterNs: UInt64) -> Double {
    laterNs >= earlierNs ? Double(laterNs - earlierNs) / 1_000_000.0 : 0
}
