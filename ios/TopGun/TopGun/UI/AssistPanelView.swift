import SwiftUI
import TopGunKit

/// Engage button with its blockers as text. When engaged: submode, Frame Person, Zoom closer and wider, Relocate left
/// and right with an angle picker, Orbit left and right, Stop move, Disengage (6.6, 6.8). The camera's 1x and 2x
/// toggle (I-25) shows whenever the drone reports a camera with a 2x window, engaged or not.
struct AssistPanelView: View {
    static let relocateAngles: [Double] = [15, 30, 45, 90, 180]

    @Binding var selectingTarget: Bool
    @EnvironmentObject private var session: FlightSession
    @State private var relocateAngle: Double = 30

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Button { selectingTarget.toggle() } label: {
                    Label(selectingTarget ? "Cancel" : "Target", systemImage: "scope")
                }
                .buttonStyle(.bordered).tint(selectingTarget ? .yellow : .white)
                if hasTarget {
                    Button { session.clearTarget() } label: { Label("Clear", systemImage: "xmark") }
                        .buttonStyle(.bordered).tint(.white)
                }
                if session.zoomAvailable {
                    let zoomed = session.cameraZoom == 2
                    Button {
                        Task { await session.setCameraZoom(zoomed ? 1 : 2) }
                    } label: {
                        Label(zoomed ? "2x" : "1x", systemImage: "camera.viewfinder")
                    }
                    .buttonStyle(.bordered).tint(zoomed ? .cyan : .white)
                    .disabled(session.pendingCommands.contains(.setParam))
                    .accessibilityLabel(zoomed ? "Camera zoom 2x. Tap for 1x." : "Camera zoom 1x. Tap for 2x.")
                }
            }
            switch session.assistPhase {
            case .off, .ended:
                if let reason = endedReason {
                    Text("Assist ended: \(Self.reasonText(reason))").font(.caption).foregroundStyle(.orange)
                }
                if hasTarget || session.flightState == .manualFlight {
                    Button { session.engageAssist() } label: {
                        Text("Engage assist").frame(maxWidth: .infinity)
                    }
                    .buttonStyle(.borderedProminent).tint(.green)
                    .disabled(!session.engageBlockers.isEmpty)
                    if !session.engageBlockers.isEmpty {
                        Text(session.engageBlockers.text).font(.caption).foregroundStyle(.orange)
                    }
                }
            case .preRoll, .requested:
                HStack {
                    ProgressView().tint(.white)
                    Text(session.assistPhase == .preRoll ? "Locking on" : "Asking the drone").font(.callout)
                }
                disengageButton
            case .engaged:
                engagedControls
            }
        }
        .padding(10)
        .foregroundStyle(.white)
        .background(.black.opacity(0.55), in: RoundedRectangle(cornerRadius: 12))
    }

    private var endedReason: AssistEndReason? {
        if case .ended(let r) = session.assistPhase { return r } else { return nil }
    }

    private var hasTarget: Bool {
        switch session.trackerState {
        case .tracking, .lost, .seeding: return true
        case .idle: return false
        }
    }

    @ViewBuilder private var engagedControls: some View {
        let out = session.plannerOutput
        HStack {
            Text("Assist: \(Self.submodeText(out?.submode ?? .follow))").font(.callout.weight(.semibold))
            if out?.gainsHalved == true { Text("slow link").font(.caption).foregroundStyle(.orange) }
        }
        HStack {
            Button("Frame person") { session.assistRequest(.zoom(hStar: 0.35)) }
            Button { session.assistRequest(.zoomStep(lnUnits: 0.2)) } label: { Image(systemName: "plus.magnifyingglass") }
                .accessibilityLabel("Zoom closer")
            Button { session.assistRequest(.zoomStep(lnUnits: -0.2)) } label: { Image(systemName: "minus.magnifyingglass") }
                .accessibilityLabel("Zoom wider")
        }
        .buttonStyle(.bordered).tint(.white)
        HStack {
            Button { session.assistRequest(.relocate(dir: -1, angleDeg: relocateAngle)) } label: {
                Image(systemName: "arrow.counterclockwise")
            }
            .accessibilityLabel("Relocate left")
            Picker("Angle", selection: $relocateAngle) {
                ForEach(Self.relocateAngles, id: \.self) { a in Text("\(Int(a))°").tag(a) }
            }
            .pickerStyle(.menu)
            Button { session.assistRequest(.relocate(dir: 1, angleDeg: relocateAngle)) } label: {
                Image(systemName: "arrow.clockwise")
            }
            .accessibilityLabel("Relocate right")
        }
        .buttonStyle(.bordered).tint(.white)
        HStack {
            Button("Orbit L") { session.assistRequest(.orbit(dir: -1)) }
            Button("Orbit R") { session.assistRequest(.orbit(dir: 1)) }
            if out.map({ $0.submode == .relocate || $0.submode == .orbit }) == true {
                Button("Stop move") { session.assistRequest(.follow) }.tint(.yellow)
            }
        }
        .buttonStyle(.bordered).tint(.white)
        disengageButton
    }

    private var disengageButton: some View {
        Button { session.disengageAssist() } label: { Text("Disengage").frame(maxWidth: .infinity) }
            .buttonStyle(.borderedProminent).tint(.red)
    }

    static func submodeText(_ m: AssistSubmode) -> String {
        switch m {
        case .none: return "Hold"
        case .follow: return "Follow"
        case .zoom: return "Zoom"
        case .relocate: return "Relocate"
        case .orbit: return "Orbit"
        }
    }

    static func reasonText(_ r: AssistEndReason) -> String {
        switch r {
        case .pilot: return "by the pilot"
        case .pilotOverride: return "sticks moved"
        case .targetLost: return "target lost"
        case .policy(let rule): return rule
        case .droneCancelled(let reason): return "drone (\(reason))"
        case .refused(let value):
            return CommandText.stateBits(id: .setMode, value: value)
        case .commandFailed(let e): return CommandText.error(e)
        }
    }
}
