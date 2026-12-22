import SwiftUI
import TopGunKit
import UIKit

/// The top strip (6.8): flight state, compensated battery, throttle ceiling when active, flight time, RSSI, round-trip
/// time, link indicator, frame rate and frame age, altitude when the drone reports it, recording, microSD, phone battery.
/// The drone sends altitude only once barometer frames arrive (I-7), which can be after HELLO_ACK told the app its
/// capabilities, so the strip goes by the telemetry field and not by the BARO bit. Height turns orange from 25 m and
/// red at the 30 m ceiling. With a forward rangefinder (I-9) the strip names the stand-off limit while one applies.
struct TelemetryStripView: View {
    @EnvironmentObject private var session: FlightSession
    @EnvironmentObject private var sdCard: SDCardRemote

    var body: some View {
        TimelineView(.periodic(from: .now, by: 1)) { _ in
            HStack(spacing: 14) {
                item(Self.stateText(session.flightState), color: stateColor)
                if let t = session.telemetry {
                    item(String(format: "%.2f V", t.vbatCompV), system: "battery.75", color: batteryColor(t))
                    if t.statusFlags.contains(.thrCeilingActive) {
                        item(String(format: "Ceiling %.0f %%", t.throttleCeiling * 100), color: .orange)
                    }
                    if let rssi = t.rssiDbm { item("\(rssi) dBm", system: "wifi") }
                    if let alt = t.altitudeM {
                        item(String(format: "%.1f m", alt), system: "arrow.up.and.down", color: heightColor)
                    }
                }
                if let text = Self.standoffText(session.standoff) {
                    item(text, system: "arrow.forward.to.line", color: session.standoff == .backOff ? .red : .orange)
                }
                if let start = session.flightStartedAtNs {
                    item(Self.duration(Double(MonotonicClock.nowNs() &- start) / 1e9), system: "timer")
                }
                item(rttText, system: "antenna.radiowaves.left.and.right", color: linkColor)
                item(videoText, system: "video", color: videoColor)
                if let seconds = recordingSeconds {
                    HStack(spacing: 4) {
                        Circle().fill(Color.red).frame(width: 8, height: 8)
                        Text(Self.duration(seconds)).font(.caption.monospacedDigit())
                    }
                }
                if sdCard.available { item(Self.sdText(sdCard.state), system: "sdcard") }
                item(phoneBattery, system: "iphone")
                Spacer(minLength: 0)
            }
        }
        .foregroundStyle(.white)
        .padding(.horizontal, 10).padding(.vertical, 5)
        .background(.black.opacity(0.55), in: RoundedRectangle(cornerRadius: 8))
    }

    private var recordingSeconds: Double? {
        if case .recording(_, let seconds, _, _) = session.recorderState { return seconds } else { return nil }
    }

    private func item(_ text: String, system: String? = nil, color: Color = .white) -> some View {
        HStack(spacing: 3) {
            if let system { Image(systemName: system).font(.caption2) }
            Text(text).font(.caption.monospacedDigit())
        }
        .foregroundStyle(color)
    }

    private var stateColor: Color {
        switch session.flightState {
        case .manualFlight?, .assistedTracking?: return .green
        case .armedIdle?: return .yellow
        case .failsafeHoldOrDescend?, .emergencyDisarmed?: return .red
        default: return .white
        }
    }

    static func standoffText(_ level: StandoffLevel?) -> String? {
        switch level {
        case .hold?: return "Obstacle ahead"
        case .backOff?: return "Backing off"
        case .fault?: return "Range sensor fault"
        case .clear?, nil: return nil
        }
    }

    private var heightColor: Color {
        switch session.heightBand {
        case .above?: return .red
        case .near?: return .orange
        case .normal?, nil: return .white
        }
    }

    private func batteryColor(_ t: TelemetrySample) -> Color {
        if t.statusFlags.contains(.battLand) { return .red }
        if t.statusFlags.contains(.battWarn) { return .orange }
        return .white
    }

    private var rttText: String {
        guard session.session != nil else { return Self.linkText(session.linkState) }
        if let rtt = session.linkMetrics?.smoothedRttMs { return String(format: "%.0f ms", rtt) }
        return "-- ms"
    }

    private var linkColor: Color {
        switch session.degrade.linkIndicator {
        case .green: return .green
        case .amber: return .yellow
        case .poor: return .orange
        case .lost: return .red
        }
    }

    private var videoText: String {
        let fps = Double(session.videoStats.receiver.fpsX10) / 10
        guard let age = session.videoStats.lastFrameAgeMs else { return String(format: "%.0f fps", fps) }
        return String(format: "%.0f fps %.0f ms", fps, age)
    }

    private var videoColor: Color {
        guard let age = session.videoStats.lastFrameAgeMs else { return .white }
        return age > Double(Timing.frameAgeMax) ? .orange : .white
    }

    private var phoneBattery: String {
        let level = UIDevice.current.batteryLevel
        return level < 0 ? "--" : String(format: "%.0f %%", level * 100)
    }

    static func stateText(_ s: FlightState?) -> String {
        switch s {
        case nil: return "NO LINK"
        case .boot?: return "BOOT"
        case .calibrating?: return "CALIBRATING"
        case .disarmedSafe?: return "DISARMED"
        case .armedIdle?: return "ARMED"
        case .manualFlight?: return "MANUAL"
        case .assistedTracking?: return "ASSIST"
        case .failsafeHoldOrDescend?: return "FAILSAFE"
        case .emergencyDisarmed?: return "EMERGENCY"
        }
    }

    static func linkText(_ s: LinkState) -> String {
        switch s {
        case .idle: return "Idle"
        case .waitingForWiFi: return "Join the drone Wi-Fi"
        case .connecting(let n): return "Connecting (\(n))"
        case .connected: return "Connected"
        case .lost(_, let ms): return "Lost, retry in \(ms / 1000) s"
        case .busy: return "Drone busy"
        case .versionMismatch(let p): return "Update needed (drone protocol \(p))"
        }
    }

    static func sdText(_ s: SDState) -> String {
        switch s {
        case .noSlot: return "No slot"
        case .noCard: return "No card"
        case .idle: return "SD ready"
        case .recording: return "SD rec"
        case .pausedOverload: return "SD paused"
        case .error: return "SD error"
        }
    }

    static func duration(_ seconds: Double) -> String {
        let s = max(0, Int(seconds))
        return String(format: "%ld:%02ld", s / 60, s % 60)
    }
}
