import Foundation
import TopGunKit

struct LoggedEvent: Identifiable, Equatable, Sendable, Codable {
    let id: Int; let wallClock: Date; let uptimeNs: UInt64
    let origin: String                         // "drone", "policy", "command", "assist", "gesture", "link", "recorder"
    let severity: Int                          // 0 info, 1 warning, 2 error
    let text: String
}

/// The per-flight sidecar log (6.8): `<baseName>.json` as JSON Lines beside the recording. Events are always kept in
/// memory for the HUD; lines are written only between begin and end.
actor FlightLog {
    private let directory: URL
    private var baseName: String?
    private var lines: [String] = []
    private var recentEvents: [LoggedEvent] = []
    private var nextID = 0
    private var lastSampleNs: UInt64 = 0
    private let iso = ISO8601DateFormatter()

    init(directory: URL) { self.directory = directory }

    func begin(session: SessionInfo, baseName: String) {
        self.baseName = baseName
        lines = []
        lastSampleNs = 0
        line(["kind": "begin", "session_id": Int(session.sessionID), "boot_id": Int(session.bootID),
              "target": Int(session.targetType.rawValue),
              "firmware": "\(session.firmware.major).\(session.firmware.minor).\(session.firmware.patch)",
              "capabilities": Int(session.capabilities.rawValue), "video_profile": Int(session.videoProfile)])
    }

    func append(_ e: EventMessage, atNs: UInt64) {
        let args = [e.arg0, e.arg1, e.arg2].prefix(Int(min(3, e.argCount))).map { String($0) }.joined(separator: ", ")
        let text = "\(Self.name(e.code))(\(args))"
        record(origin: "drone", severity: e.severity >= 3 ? 2 : (e.severity == 2 ? 1 : 0), text: text, atNs: atNs)
    }

    func append(origin: String, severity: Int, text: String, atNs: UInt64) {
        record(origin: origin, severity: severity, text: text, atNs: atNs)
    }

    /// Kept at 5 Hz.
    func sample(_ t: TelemetrySample) {
        guard baseName != nil, t.receivedAtNs >= lastSampleNs &+ 200_000_000 || lastSampleNs == 0 else { return }
        lastSampleNs = t.receivedAtNs
        var l: [String: Any] = ["kind": "telemetry", "t_ns": t.receivedAtNs, "drone_ms": Int(t.droneTimestampMs),
                                "state": Int(t.state.rawValue), "reason": Int(t.lastReason.rawValue),
                                "roll": t.rollDeg, "pitch": t.pitchDeg, "yaw": t.yawDeg, "vbat": t.vbatV,
                                "vbat_comp": t.vbatCompV, "thr": t.throttleOut, "hover": t.hoverThrottle,
                                "sp_age_ms": t.setpointAgeMs, "sp_loss": t.setpointLossPermille]
        if let a = t.altitudeM { l["alt_m"] = a }
        if let r = t.rssiDbm { l["rssi"] = r }
        line(l)
    }

    /// Writes <baseName>.json as JSON Lines.
    func end() -> URL? {
        guard let baseName else { return nil }
        line(["kind": "end"])
        self.baseName = nil
        let url = directory.appendingPathComponent(baseName + ".json")
        do {
            try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
            try (lines.joined(separator: "\n") + "\n").data(using: .utf8)?.write(to: url, options: .atomic)
        } catch {
            return nil
        }
        lines = []
        return url
    }

    func recent(_ n: Int) -> [LoggedEvent] { Array(recentEvents.suffix(n).reversed()) }

    private func record(origin: String, severity: Int, text: String, atNs: UInt64) {
        let e = LoggedEvent(id: nextID, wallClock: Date(), uptimeNs: atNs, origin: origin, severity: severity, text: text)
        nextID += 1
        recentEvents.append(e)
        if recentEvents.count > 200 { recentEvents.removeFirst(recentEvents.count - 200) }
        if baseName != nil {
            line(["kind": "event", "t_ns": atNs, "wall": iso.string(from: e.wallClock), "origin": origin,
                  "severity": severity, "text": text])
        }
    }

    private func line(_ dict: [String: Any]) {
        guard let data = try? JSONSerialization.data(withJSONObject: dict, options: [.sortedKeys]),
              let s = String(data: data, encoding: .utf8) else { return }
        lines.append(s)
    }

    static func name(_ c: EventCode) -> String {
        switch c {
        case .stateChange: return "STATE_CHANGE"
        case .degradeChange: return "DEGRADE_CHANGE"
        case .faultRaised: return "FAULT_RAISED"
        case .faultCleared: return "FAULT_CLEARED"
        case .sdState: return "SD_STATE"
        case .videoProfile: return "VIDEO_PROFILE"
        case .session: return "SESSION"
        case .prearmFail: return "PREARM_FAIL"
        case .fcArmRefused: return "FC_ARM_REFUSED"
        case .calResult: return "CAL_RESULT"
        case .paramChanged: return "PARAM_CHANGED"
        case .battery: return "BATTERY"
        case .bootInfo: return "BOOT_INFO"
        case .ctrlOverrun: return "CTRL_OVERRUN"
        case .thrCeiling: return "THR_CEILING"
        case .camZoom: return "CAM_ZOOM"
        case .standoff: return "STANDOFF"
        }
    }
}
