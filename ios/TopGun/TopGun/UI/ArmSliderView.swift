import SwiftUI
import TopGunKit

/// Drag-to-arm (6.8). Unlocked only when `preflight.canArm`, `degrade.armAllowed`, and the left stick is held fully
/// down, so arming takes both thumbs. Under it: the first failing prearm bit with its remedy. In ARMED_IDLE: the
/// 5000 ms idle countdown and the Disarm button.
struct ArmSliderView: View {
    static let trackWidth: CGFloat = 260, knobSize: CGFloat = 52, idleTimeoutS = 5.0

    @EnvironmentObject private var session: FlightSession
    @EnvironmentObject private var touch: TouchStickSource
    @State private var drag: CGFloat = 0
    @State private var armedAt: Date?

    private var unlocked: Bool {
        session.flightState == .disarmedSafe && session.preflight.canArm && session.degrade.armAllowed
            && touch.leftFullyDown && !session.pendingCommands.contains(.arm)
    }

    var body: some View {
        VStack(spacing: 6) {
            if session.flightState == .armedIdle {
                HStack(spacing: 14) {
                    TimelineView(.periodic(from: .now, by: 0.1)) { context in
                        let left = max(0, Self.idleTimeoutS - context.date.timeIntervalSince(armedAt ?? context.date))
                        Text(String(format: "Take off within %.1f s", left))
                            .font(.callout.monospacedDigit()).foregroundStyle(.white)
                    }
                    DisarmButton()
                }
            } else {
                slider
                if let hint = hint {
                    Text(hint).font(.caption).foregroundStyle(.orange)
                        .multilineTextAlignment(.center).frame(maxWidth: 360)
                        .padding(6).background(.black.opacity(0.6), in: RoundedRectangle(cornerRadius: 8))
                }
            }
        }
        .onChange(of: session.flightState) { _, s in
            armedAt = s == .armedIdle ? (armedAt ?? Date()) : nil
            drag = 0
        }
        .onAppear { if session.flightState == .armedIdle { armedAt = Date() } }
    }

    private var slider: some View {
        let maxX = Self.trackWidth - Self.knobSize
        return ZStack(alignment: .leading) {
            Capsule().fill(Color.black.opacity(0.6))
            Capsule().fill(Color.green.opacity(unlocked ? 0.35 : 0.08))
                .frame(width: Self.knobSize + drag)
            Text(unlocked ? "Slide to arm" : "Arm locked")
                .font(.callout.weight(.semibold))
                .foregroundStyle(.white.opacity(unlocked ? 0.9 : 0.5))
                .frame(maxWidth: .infinity)
            Circle()
                .fill(unlocked ? Color.green : Color.gray)
                .overlay(Image(systemName: unlocked ? "lock.open.fill" : "lock.fill").foregroundStyle(.white))
                .frame(width: Self.knobSize, height: Self.knobSize)
                .offset(x: drag)
                .gesture(DragGesture(minimumDistance: 0)
                    .onChanged { v in
                        guard unlocked else { drag = 0; return }
                        drag = min(max(0, v.translation.width), maxX)
                    }
                    .onEnded { _ in
                        let complete = unlocked && drag >= maxX * 0.92
                        withAnimation(.easeOut(duration: 0.2)) { drag = 0 }
                        if complete { Task { await session.arm() } }
                    })
        }
        .frame(width: Self.trackWidth, height: Self.knobSize)
        .accessibilityLabel(unlocked ? "Slide to arm" : "Arming locked")
    }

    /// Why the slider is locked, most useful first.
    private var hint: String? {
        if session.flightState != .disarmedSafe { return nil }
        if let first = PrearmFlags.named.first(where: { session.prearm.contains($0.0) }) {
            return "\(first.1): \(PreflightChecklist.remedy(for: first.0))"
        }
        if !session.preflight.canArm, let item = session.preflight.firstBlocker {
            switch session.preflight.items[item] {
            case .fail(let text)?: return text
            case .needsConfirmation?: return "Open Preflight and confirm: \(PreflightView.title(item))"
            default: return "Open Preflight: \(PreflightView.title(item))"
            }
        }
        if !session.degrade.armAllowed { return "Phone battery below 5 %. Charge the phone." }
        if !touch.leftFullyDown { return "Hold the left stick fully down, then slide to arm." }
        if let f = session.lastCommandFailure, f.id == .arm { return f.text }
        return nil
    }

    /// Enabled in ARMED_IDLE, and in flight with the left stick fully down.
    struct DisarmButton: View {
        @EnvironmentObject private var session: FlightSession
        @EnvironmentObject private var touch: TouchStickSource

        private var enabled: Bool {
            switch session.flightState {
            case .armedIdle?: return true
            case .manualFlight?, .assistedTracking?: return touch.leftFullyDown
            default: return false
            }
        }

        var body: some View {
            CommandButton(title: "Disarm", tint: .gray, pending: session.pendingCommands.contains(.disarm),
                          enabled: enabled) {
                Task { await session.disarm() }
            }
        }
    }
}
