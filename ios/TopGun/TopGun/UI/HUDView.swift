import SwiftUI
import TopGunKit

/// Root view (6.8). Full-screen drone video with every other view layered on it. The banner sits at the top. The
/// ESTOP button is the top layer in states 1 to 6.
struct HUDView: View {
    @EnvironmentObject private var session: FlightSession
    @EnvironmentObject private var touch: TouchStickSource
    @EnvironmentObject private var geometry: VideoGeometry
    @EnvironmentObject private var sdCard: SDCardRemote

    private enum Sheet: String, Identifiable { case preflight, diagnostics, settings; var id: String { rawValue } }
    @State private var sheet: Sheet?
    @State private var selectingTarget = false
    @State private var showGestures = false
    @State private var emergencySince: Date?

    var body: some View {
        ZStack {
            DroneVideoView(pipeline: session.env.pipeline, geometry: geometry)
                .ignoresSafeArea()

            // The sticks take the two halves of the screen, under every control.
            HStack(spacing: 0) {
                StickView(side: .left)
                StickView(side: .right)
            }
            .ignoresSafeArea()

            // Display-only, unless the pilot asked to pick a target.
            TrackingOverlayView(selecting: $selectingTarget)
                .ignoresSafeArea()

            VStack(spacing: 6) {
                TelemetryStripView()
                if let banner = session.banner { BannerView(banner: banner) }
                Spacer(minLength: 0)
            }
            .padding(.horizontal, 8)

            HStack(alignment: .top) {
                toolColumn
                Spacer()
                VStack(alignment: .trailing, spacing: 10) {
                    Spacer().frame(height: 72)                    // below the ESTOP button
                    if showGestures { GesturePanelView().frame(width: 260) }
                    AssistPanelView(selectingTarget: $selectingTarget).frame(width: 260)
                }
            }
            .padding(.horizontal, 12)
            .padding(.top, 44)

            VStack {
                Spacer()
                flightButtons
                    .padding(.bottom, 12)
            }

            if showsEstop {
                VStack {
                    HStack {
                        Spacer()
                        EstopButton(progress: session.estopHoldProgress,
                                    pressed: { session.estopPressed() }, released: { session.estopReleased() })
                    }
                    Spacer()
                }
                .padding(.top, 44)
                .padding(.trailing, 12)
            }
        }
        .background(Color.black)
        .onChange(of: session.flightState) { _, state in
            emergencySince = state == .emergencyDisarmed ? (emergencySince ?? Date()) : nil
        }
        .onChange(of: sheet) { _, s in
            if s != nil { touch.releaseAll() }               // the HUD is hidden: both sticks centre
        }
        .sheet(item: $sheet) { s in
            NavigationStack {
                Group {
                    switch s {
                    case .preflight: PreflightView()
                    case .diagnostics: DiagnosticsView()
                    case .settings: SettingsView()
                    }
                }
                .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done") { sheet = nil } } }
            }
            .environmentObject(session)
            .environmentObject(touch)
            .environmentObject(sdCard)
        }
    }

    /// Failsafe descend phase with a resumable reason.
    private var canResume: Bool {
        if case .failsafe(_, let resumable)? = session.banner { return resumable } else { return false }
    }

    private var showsEstop: Bool {
        guard let s = session.flightState else { return false }
        return s != .boot && s != .emergencyDisarmed
    }

    private var toolColumn: some View {
        VStack(alignment: .leading, spacing: 10) {
            Spacer().frame(height: 40)
            HUDIconButton(system: "checklist", label: "Preflight", tint: session.preflight.canArm ? .green : .orange) {
                sheet = .preflight
            }
            HUDIconButton(system: session.isRecording ? "record.circle.fill" : "record.circle",
                          label: session.isRecording ? "Stop recording" : "Record",
                          tint: session.isRecording ? .red : .white) { session.toggleRecording() }
            HUDIconButton(system: "hand.raised", label: "Gestures", tint: session.gesturesEnabled ? .green : .white) {
                showGestures.toggle()
            }
            HUDIconButton(system: "gauge.with.dots.needle.33percent", label: "Diagnostics", tint: .white) {
                sheet = .diagnostics
            }
            HUDIconButton(system: "gearshape", label: "Settings", tint: .white) { sheet = .settings }
        }
    }

    @ViewBuilder private var flightButtons: some View {
        switch session.flightState {
        case .disarmedSafe?, .armedIdle?:
            ArmSliderView()
        case .manualFlight?, .assistedTracking?:
            HStack(spacing: 16) {
                CommandButton(title: "Land", tint: .orange, pending: session.pendingCommands.contains(.land)) {
                    Task { await session.land() }
                }
                ArmSliderView.DisarmButton()
            }
        case .failsafeHoldOrDescend?:
            HStack(spacing: 16) {
                CommandButton(title: "Land now", tint: .orange, pending: session.pendingCommands.contains(.land)) {
                    Task { await session.land() }
                }
                if canResume {
                    CommandButton(title: "Resume", tint: .green, pending: session.pendingCommands.contains(.resume)) {
                        Task { await session.resume() }
                    }
                }
            }
        case .emergencyDisarmed?:
            TimelineView(.periodic(from: .now, by: 0.5)) { context in
                if let since = emergencySince, context.date.timeIntervalSince(since) >= 2 {
                    CommandButton(title: "Clear emergency", tint: .yellow,
                                  pending: session.pendingCommands.contains(.clearEmergency)) {
                        Task { await session.clearEmergency() }
                    }
                } else {
                    Text("Emergency stop").font(.headline).foregroundStyle(.red)
                        .padding(10).background(.black.opacity(0.6), in: Capsule())
                }
            }
        case .boot?, .calibrating?, nil:
            EmptyView()
        }
    }
}

/// The pilot-facing banner, one at a time, first applicable case (6.8).
struct BannerView: View {
    let banner: Banner

    var body: some View {
        Text(Self.text(banner))
            .font(.callout.weight(.semibold))
            .multilineTextAlignment(.center)
            .padding(.horizontal, 14).padding(.vertical, 6)
            .background(Self.color(banner).opacity(0.85), in: Capsule())
            .foregroundStyle(.white)
            .accessibilityAddTraits(.isStaticText)
    }

    static func text(_ b: Banner) -> String {
        switch b {
        case .emergency(let r): return "EMERGENCY STOP (\(r)). Motors are off."
        case .linkLost: return "Link lost. The drone holds, then lands by itself."
        case .failsafe(let descending, let canResume):
            if descending { return canResume ? "Failsafe: descending. Touch a stick and press Resume." : "Failsafe: descending." }
            return "Failsafe: holding position."
        case .batteryLand: return "Battery low: landing."
        case .telemetryLost: return "No telemetry from the drone."
        case .droneRestarted: return "The drone restarted."
        case .rcOverride: return "Physical controller has control."
        case .targetLost: return "Target lost. Assist ended."
        case .linkPoor: return "Link poor. Stay close to the drone."
        case .batteryWarn: return "Battery getting low."
        case .heightCeiling: return "Above the 30 m height limit. Come down."
        case .thermal(let t): return t == .critical ? "Phone too hot. Land now." : "Phone is hot. Video analysis slowed."
        case .controllerLost: return "Controller disconnected."
        case .recordingStopped(let s): return s
        case .droneFault(let f):
            let names = FaultFlags.named.filter { f.contains($0.0) }.map(\.1).joined(separator: ", ")
            return "Drone fault: \(names)"
        case .info(let s): return s
        }
    }

    static func color(_ b: Banner) -> Color {
        switch b {
        case .emergency, .linkLost, .batteryLand, .droneFault: return .red
        case .failsafe, .telemetryLost, .targetLost, .linkPoor, .batteryWarn, .heightCeiling, .thermal,
             .controllerLost, .recordingStopped, .rcOverride: return .orange
        case .droneRestarted, .info: return .gray
        }
    }
}

/// ESTOP: red, 64 pt, with a ring that fills during the 250 ms hold.
struct EstopButton: View {
    let progress: Double?
    let pressed: () -> Void
    let released: () -> Void
    @State private var down = false

    var body: some View {
        ZStack {
            Circle().fill(Color.red)
            Circle().trim(from: 0, to: progress ?? 0)
                .stroke(Color.white, style: StrokeStyle(lineWidth: 5, lineCap: .round))
                .rotationEffect(.degrees(-90))
                .padding(3)
            Text("STOP").font(.system(size: 15, weight: .heavy)).foregroundStyle(.white)
        }
        .frame(width: 64, height: 64)
        .contentShape(Circle())
        .gesture(DragGesture(minimumDistance: 0)
            .onChanged { _ in
                if !down { down = true; pressed() }
            }
            .onEnded { _ in
                down = false
                released()
            })
        .accessibilityLabel("Emergency stop. Hold to stop the motors.")
        .accessibilityAddTraits(.isButton)
    }
}

struct HUDIconButton: View {
    let system: String
    let label: String
    let tint: Color
    let action: () -> Void

    var body: some View {
        Button(action: action) {
            Image(systemName: system)
                .font(.system(size: 20, weight: .semibold))
                .foregroundStyle(tint)
                .frame(width: 44, height: 44)
                .background(.black.opacity(0.55), in: Circle())
        }
        .accessibilityLabel(label)
    }
}

struct CommandButton: View {
    let title: String
    let tint: Color
    var pending = false
    var enabled = true
    let action: () -> Void

    var body: some View {
        Button(action: action) {
            HStack(spacing: 6) {
                if pending { ProgressView().tint(.white) }
                Text(title).font(.headline)
            }
            .padding(.horizontal, 18).padding(.vertical, 10)
            .background(tint.opacity(enabled ? 0.9 : 0.3), in: Capsule())
            .foregroundStyle(.white)
        }
        .disabled(!enabled || pending)
    }
}
