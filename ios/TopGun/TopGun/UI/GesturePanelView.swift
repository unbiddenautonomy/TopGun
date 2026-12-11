import SwiftUI
import TopGunKit

/// Enable switch, camera picker, hand count, raw and active class, window countdown, land countdown, and the
/// disabled reason (6.7, 6.8). Gestures are off at every launch.
struct GesturePanelView: View {
    @EnvironmentObject private var session: FlightSession

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Toggle("Hand gestures", isOn: $session.gesturesEnabled)
                .font(.callout.weight(.semibold))
            Picker("Camera", selection: $session.gestureCamera) {
                Text("Phone camera").tag(GestureCamera.front)
                Text("Drone camera").tag(GestureCamera.droneFeed)
            }
            .pickerStyle(.segmented)
            if let s = session.gestureStatus, session.gesturesEnabled {
                if let reason = s.disabled {
                    Text(Self.reasonText(reason)).font(.caption).foregroundStyle(.orange)
                }
                HStack {
                    Text("Hands \(s.handCount)")
                    Text("Seen \(Self.className(s.rawClass))")
                    Text("Active \(Self.className(s.activeClass))").foregroundStyle(s.activeClass == .none ? .white : .green)
                }
                .font(.caption.monospacedDigit())
                if s.holding { Text("Holding (open palm)").font(.caption).foregroundStyle(.green) }
                if s.windowOpen {
                    Text(String(format: "Command window %.1f s", Double(s.windowRemainingMs) / 1000))
                        .font(.caption.monospacedDigit()).foregroundStyle(.cyan)
                }
                if let p = s.landProgress {
                    ProgressView(value: p) { Text("Fist: landing").font(.caption) }.tint(.orange)
                }
            } else if session.gesturesEnabled {
                Text("Starting…").font(.caption)
            }
        }
        .padding(10)
        .foregroundStyle(.white)
        .background(.black.opacity(0.55), in: RoundedRectangle(cornerRadius: 12))
    }

    static func className(_ c: GestureClass) -> String {
        switch c {
        case .none: return "none"
        case .openPalm: return "palm"
        case .fist: return "fist"
        case .pointUp: return "up"
        case .pointDown: return "down"
        case .thumbLeft: return "thumb L"
        case .thumbRight: return "thumb R"
        case .victory: return "victory"
        }
    }

    static func reasonText(_ r: GestureDisabledReason) -> String {
        switch r {
        case .switchOff: return "Gestures are off."
        case .cameraPermission: return "Camera access is off. Allow it in Settings, TopGun, Camera."
        case .cameraError(let e): return "Camera unavailable (\(e))."
        case .touchPriority: return "Sticks in use: gestures paused for 1 s."
        case .linkPoor: return "Link too weak for gestures."
        case .policy: return "Phone is busy or hot: gestures paused."
        case .noSession: return "Connect to the drone first."
        }
    }
}
