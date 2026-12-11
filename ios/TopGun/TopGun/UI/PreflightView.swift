import SwiftUI
import TopGunKit

/// Every `PreflightItem` with its status, the confirmation buttons, and the mass entry (4.8, 6.8).
struct PreflightView: View {
    @EnvironmentObject private var session: FlightSession
    @State private var massText = ""

    var body: some View {
        Form {
            Section {
                ForEach(PreflightItem.allCases, id: \.self) { item in
                    row(item, status: session.preflight.items[item] ?? .needsConfirmation)
                }
            } header: {
                Text(session.preflight.canArm ? "Ready to arm" : "Not ready to arm")
            }
            Section("Flight") {
                Toggle("Flying outdoors", isOn: $session.outdoorFlight)
                Text("Outdoors, arming needs the airspace check for today: green zone on Digital Sky, line of sight, daylight, 30 m ceiling.")
                    .font(.caption).foregroundStyle(.secondary)
            }
            Section("Airframe mass") {
                HStack {
                    TextField("Grams on a scale", text: $massText)
                        .keyboardType(.decimalPad)
                    Button("Log") {
                        if let g = Double(massText.replacingOccurrences(of: ",", with: ".")) { session.logMass(grams: g) }
                        massText = ""
                    }
                    .disabled(Double(massText.replacingOccurrences(of: ",", with: ".")) == nil)
                }
                if let g = session.loggedMassGrams {
                    Text(String(format: "Logged: %.1f g", g)).font(.caption)
                }
                Text("Weigh the drone with battery, props, ducts, and camera. 250 g or more blocks arming.")
                    .font(.caption).foregroundStyle(.secondary)
            }
        }
        .navigationTitle("Preflight")
    }

    @ViewBuilder private func row(_ item: PreflightItem, status: ItemStatus) -> some View {
        HStack(alignment: .firstTextBaseline) {
            Image(systemName: Self.icon(status)).foregroundStyle(Self.colour(status))
            VStack(alignment: .leading, spacing: 2) {
                Text(Self.title(item))
                switch status {
                case .warn(let text), .fail(let text):
                    Text(text).font(.caption).foregroundStyle(Self.colour(status))
                case .needsConfirmation:
                    Text(Self.confirmText(item)).font(.caption).foregroundStyle(.secondary)
                case .pass:
                    EmptyView()
                }
            }
            Spacer()
            if status == .needsConfirmation && Self.confirmable.contains(item) {
                Button("Confirm") { session.confirm(item) }.buttonStyle(.borderedProminent)
            }
        }
    }

    static let confirmable: Set<PreflightItem> = [.propsAndDucts, .areaClear, .airspace]

    static func title(_ i: PreflightItem) -> String {
        switch i {
        case .link: return "Link to the drone"
        case .firmware: return "Firmware and protocol"
        case .telemetry: return "Telemetry"
        case .prearm: return "Drone prearm checks"
        case .droneBattery: return "Drone battery"
        case .phoneBattery: return "Phone battery"
        case .video: return "Video"
        case .storage: return "Phone storage"
        case .thermal: return "Phone temperature"
        case .massLogged: return "Airframe mass logged"
        case .propsAndDucts: return "Props and ducts"
        case .areaClear: return "Flight area"
        case .airspace: return "Airspace"
        }
    }

    static func confirmText(_ i: PreflightItem) -> String {
        switch i {
        case .propsAndDucts: return "All four props are tight and undamaged, and the ducts are on."
        case .areaClear: return "The area is clear: no people, animals, or loose objects in the flight space."
        case .airspace: return PreflightChecklist.airspaceText
        case .massLogged: return "Log the mass below."
        default: return "Waiting for the drone."
        }
    }

    static func icon(_ s: ItemStatus) -> String {
        switch s {
        case .pass: return "checkmark.circle.fill"
        case .warn: return "exclamationmark.triangle.fill"
        case .fail: return "xmark.octagon.fill"
        case .needsConfirmation: return "questionmark.circle"
        }
    }

    static func colour(_ s: ItemStatus) -> Color {
        switch s {
        case .pass: return .green
        case .warn: return .orange
        case .fail: return .red
        case .needsConfirmation: return .secondary
        }
    }
}
