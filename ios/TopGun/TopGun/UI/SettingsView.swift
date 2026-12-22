import SwiftUI
import TopGunKit

/// Stick limits, video profile, auto-record, microSD toggle, gesture camera, Orbit settings, parameter editor,
/// calibration, reboot, and the recordings on the phone (6.8). Parameter writes are offered only in the states that
/// 3.1.5 allows.
struct SettingsView: View {
    @EnvironmentObject private var session: FlightSession
    @EnvironmentObject private var touch: TouchStickSource
    @EnvironmentObject private var sdCard: SDCardRemote
    @State private var profile: UInt8 = 1
    @State private var fpsCap: Double = 0
    @State private var confirmReboot = false
    @State private var recordings: [URL] = []

    var body: some View {
        Form {
            sticksSection
            videoSection
            assistSection
            droneSection
            Section("Parameters") {
                NavigationLink("Parameter editor") { ParamEditorView() }
                Text("Values marked GATE are starting points until the hardware gate that measures them has passed.")
                    .font(.caption).foregroundStyle(.secondary)
            }
            recordingsSection
        }
        .navigationTitle("Settings")
        .onAppear {
            profile = session.status?.videoProfile ?? session.session?.videoProfile ?? 1
            recordings = session.recordings()
        }
        .confirmationDialog("Reboot the drone?", isPresented: $confirmReboot, titleVisibility: .visible) {
            Button("Reboot", role: .destructive) { Task { await session.reboot() } }
        } message: {
            Text("The link drops and comes back after the drone restarts.")
        }
    }

    // MARK: Sections

    private var sticksSection: some View {
        Section("Sticks") {
            LabeledSlider(title: "Tilt limit", value: Binding(
                get: { touch.settings.tiltMaxAppDeg },
                set: { touch.settings = StickSettings(tiltMaxAppDeg: $0, yawMaxAppDps: touch.settings.yawMaxAppDps) }),
                range: StickSettings.tiltRange, step: 1, format: "%.0f°")
            LabeledSlider(title: "Yaw rate limit", value: Binding(
                get: { touch.settings.yawMaxAppDps },
                set: { touch.settings = StickSettings(tiltMaxAppDeg: touch.settings.tiltMaxAppDeg, yawMaxAppDps: $0) }),
                range: StickSettings.yawRange, step: 5, format: "%.0f°/s")
            if let limits = session.session?.limits {
                Text(String(format: "The drone caps these at %.0f° and %.0f°/s.", limits.tiltMaxManualDeg,
                            limits.yawRateMaxManualDps))
                    .font(.caption).foregroundStyle(.secondary)
            }
        }
    }

    private var videoSection: some View {
        Section("Video and recording") {
            Picker("Video profile", selection: $profile) {
                Text("0: 320 x 240").tag(UInt8(0))
                Text("1: default").tag(UInt8(1))
                Text("2: high").tag(UInt8(2))
            }
            LabeledSlider(title: "Frame cap", value: $fpsCap, range: 0...30, step: 5,
                          format: fpsCap == 0 ? "profile default" : "%.0f fps")
            Button("Apply video profile") {
                let cap = fpsCap < 5 ? UInt8(0) : UInt8(fpsCap)
                Task { await session.setVideoProfile(profile, fpsCap: cap) }
            }
            .disabled(session.session == nil || session.pendingCommands.contains(.setVideoProfile))
            Toggle("Record on the phone at takeoff", isOn: $session.autoRecord)
            if sdCard.available {
                Toggle("Record on the drone's microSD", isOn: Binding(
                    get: { sdCard.state == .recording },
                    set: { on in Task { await sdCard.setRecording(on) } }))
                    .disabled(!sdCard.cardMounted)
                if let e = sdCard.lastError { Text("microSD: \(String(describing: e))").font(.caption).foregroundStyle(.orange) }
                if let mb = sdCard.freeMB { Text("\(mb) MB free on the card").font(.caption) }
            }
        }
    }

    private var assistSection: some View {
        Section("Assist and gestures") {
            Picker("Gesture camera", selection: $session.gestureCamera) {
                Text("Phone camera").tag(GestureCamera.front)
                Text("Drone camera").tag(GestureCamera.droneFeed)
            }
            LabeledSlider(title: "Orbit speed", value: $session.omegaStarDps, range: 5...20, step: 1, format: "%.0f°/s")
            LabeledSlider(title: "Orbit lean", value: $session.thetaOrbitDeg, range: 2...6, step: 0.5, format: "%.1f°")
        }
    }

    private var droneSection: some View {
        Section("Drone") {
            Button("Calibrate gyro") { Task { await session.calibrate(kind: 1) } }
                .disabled(session.flightState != .disarmedSafe)
            Button("Calibrate level (accelerometer)") { Task { await session.calibrate(kind: 2) } }
                .disabled(session.flightState != .disarmedSafe || session.session?.targetType == .splitFC)
            if session.session?.targetType == .splitFC {
                Text("On the split build, level the accelerometer in Betaflight Configurator.")
                    .font(.caption).foregroundStyle(.secondary)
            }
            Button("Reboot drone", role: .destructive) { confirmReboot = true }
                .disabled(!Self.rebootAllowed(session.flightState))
        }
    }

    private var recordingsSection: some View {
        Section("Recordings on this phone") {
            if recordings.isEmpty { Text("No recordings yet").foregroundStyle(.secondary) }
            ForEach(recordings, id: \.self) { url in
                HStack {
                    Text(url.deletingPathExtension().lastPathComponent).font(.callout)
                    Spacer()
                    ShareLink(item: url) { Image(systemName: "square.and.arrow.up") }
                        .buttonStyle(.borderless)
                    Button { Task { await session.saveToPhotos(url) } } label: { Image(systemName: "photo.badge.plus") }
                        .buttonStyle(.borderless)
                        .accessibilityLabel("Save to Photos")
                }
            }
            .onDelete { idx in
                for i in idx { session.deleteRecording(recordings[i]) }
                recordings = session.recordings()
            }
        }
    }

    /// REBOOT: states 1, 2, 7 (3.1.5).
    static func rebootAllowed(_ s: FlightState?) -> Bool {
        s == .calibrating || s == .disarmedSafe || s == .emergencyDisarmed
    }
}

/// One firmware parameter (4.x parameter table). Ranges match `firmware/src/core/param_store.cpp`.
struct ParamDef: Identifiable, Sendable {
    let id: UInt16
    let name: String
    let min: Int32
    let max: Int32
    let live: Bool                  // writable in every state except 0
    let rebootNeeded: Bool          // read at boot only
    let onlyOn: TargetType?         // nil: both targets

    /// Rows whose default awaits a hardware gate (docs/hardware_gated_values.md).
    static let gated: Set<UInt16> = [8, 13, 17, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 36, 38]
    var isGated: Bool { Self.gated.contains(id) }
    static let camZoomID: UInt16 = 41      // I-25, 1 or 2

    static let all: [ParamDef] = [
        ParamDef(id: 1, name: "TILT_MAX_MANUAL", min: 500, max: 3500, live: true, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 2, name: "TILT_MAX_ASSIST", min: 200, max: 1200, live: true, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 3, name: "YAW_RATE_MAX_MANUAL", min: 300, max: 2000, live: true, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 4, name: "YAW_RATE_MAX_ASSIST", min: 100, max: 600, live: true, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 5, name: "THR_CEIL", min: 4000, max: 10000, live: true, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 6, name: "THR_REL_UP", min: 500, max: 3000, live: true, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 7, name: "THR_REL_DOWN", min: 500, max: 2000, live: true, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 8, name: "HOVER_THR_DEFAULT", min: 1000, max: 6000, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 9, name: "VBAT_WARN_MV", min: 6600, max: 7600, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 10, name: "VBAT_LAND_MV", min: 6200, max: 7200, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 11, name: "VBAT_CRIT_MV", min: 5600, max: 6600, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 12, name: "VBAT_ARM_MIN_MV", min: 7000, max: 8000, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 13, name: "BATT_R_COMP_MOHM", min: 0, max: 200, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 14, name: "WIFI_CHANNEL", min: 0, max: 13, live: false, rebootNeeded: true, onlyOn: nil),
        ParamDef(id: 15, name: "WIFI_TX_POWER_QDBM", min: 8, max: 80, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 16, name: "VIDEO_PROFILE_DEFAULT", min: 0, max: 2, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 17, name: "CAM_XCLK_KHZ", min: 10000, max: 20000, live: false, rebootNeeded: true, onlyOn: nil),
        ParamDef(id: 18, name: "CAM_VFLIP", min: 0, max: 1, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 19, name: "CAM_HMIRROR", min: 0, max: 1, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 20, name: "FS_DESCEND_FACTOR", min: 8000, max: 9800, live: true, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 21, name: "VBAT_ADC_SCALE_PPM", min: 900000, max: 1100000, live: false, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 22, name: "VBAT_ADC_OFFSET_MV", min: -300, max: 300, live: false, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 23, name: "RATE_ROLL_KP", min: 0, max: 200000, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 24, name: "RATE_ROLL_KI", min: 0, max: 1000000, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 25, name: "RATE_ROLL_KD", min: 0, max: 5000, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 26, name: "RATE_PITCH_KP", min: 0, max: 200000, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 27, name: "RATE_PITCH_KI", min: 0, max: 1000000, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 28, name: "RATE_PITCH_KD", min: 0, max: 5000, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 29, name: "RATE_YAW_KP", min: 0, max: 200000, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 30, name: "RATE_YAW_KI", min: 0, max: 1000000, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 31, name: "RATE_YAW_KD", min: 0, max: 5000, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 32, name: "ANGLE_KP", min: 1000, max: 12000, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 33, name: "GYRO_LPF_HZ", min: 40, max: 250, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 34, name: "DTERM_LPF_HZ", min: 20, max: 150, live: true, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 35, name: "BENCH_STA_MODE", min: 0, max: 1, live: false, rebootNeeded: true, onlyOn: nil),
        ParamDef(id: 36, name: "IMU_ALIGN", min: 0, max: 7, live: false, rebootNeeded: true, onlyOn: .singleESP32),
        ParamDef(id: 37, name: "FS_DESCEND_HOLD_MS", min: 1000, max: 15000, live: false, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 38, name: "FC_ATT_SIGNS", min: 0, max: 7, live: false, rebootNeeded: false, onlyOn: .splitFC),
        ParamDef(id: 39, name: "LEVEL_TRIM_ROLL", min: -500, max: 500, live: false, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 40, name: "LEVEL_TRIM_PITCH", min: -500, max: 500, live: false, rebootNeeded: false, onlyOn: .singleESP32),
        ParamDef(id: 41, name: "CAM_ZOOM", min: 1, max: 2, live: true, rebootNeeded: false, onlyOn: nil),
        ParamDef(id: 42, name: "FC_MSP_STATUS", min: 0, max: 1, live: true, rebootNeeded: false, onlyOn: .splitFC),   // I-22
        ParamDef(id: 43, name: "TOF_STANDOFF", min: 0, max: 1, live: true, rebootNeeded: false, onlyOn: .splitFC),    // I-9
    ]
}

/// GET_PARAM on appear, SET_PARAM per row, SAVE_PARAMS in states 2 and 7.
struct ParamEditorView: View {
    @EnvironmentObject private var session: FlightSession
    @State private var values: [UInt16: Int32] = [:]
    @State private var edits: [UInt16: String] = [:]
    @State private var results: [UInt16: String] = [:]
    @State private var loading = false

    private var params: [ParamDef] {
        let target = session.session?.targetType
        return ParamDef.all.filter { $0.onlyOn == nil || $0.onlyOn == target }
    }

    var body: some View {
        List {
            Section {
                Button(loading ? "Reading…" : "Read all from the drone") { Task { await readAll() } }
                    .disabled(loading || session.session == nil)
                Button("Save to the drone's flash") { Task { await session.saveParams() } }
                    .disabled(!(session.flightState == .disarmedSafe || session.flightState == .emergencyDisarmed))
            } footer: {
                Text("Writes change RAM only until saved. Boot-time parameters take effect after a reboot.")
            }
            ForEach(params) { p in
                VStack(alignment: .leading, spacing: 4) {
                    HStack {
                        Text("\(p.id) \(p.name)").font(.callout.monospaced())
                        if p.isGated { Text("GATE").font(.caption2.bold()).foregroundStyle(.orange) }
                        if p.rebootNeeded { Text("BOOT").font(.caption2).foregroundStyle(.secondary) }
                        Spacer()
                        Text(values[p.id].map { "\($0)" } ?? "?").font(.callout.monospacedDigit())
                    }
                    HStack {
                        TextField("\(p.min) to \(p.max)", text: Binding(
                            get: { edits[p.id] ?? "" }, set: { edits[p.id] = $0 }))
                            .keyboardType(.numbersAndPunctuation)
                            .textFieldStyle(.roundedBorder)
                        Button("Set") { Task { await write(p) } }
                            .disabled(!session.canWriteParam(live: p.live) || Int32(edits[p.id] ?? "") == nil)
                    }
                    if let r = results[p.id] { Text(r).font(.caption).foregroundStyle(.secondary) }
                }
            }
        }
        .navigationTitle("Parameters")
        .task { await readAll() }
    }

    private func readAll() async {
        guard session.session != nil else { return }
        loading = true
        defer { loading = false }
        for p in params {
            if let v = await session.getParam(id: p.id) { values[p.id] = v }
        }
    }

    private func write(_ p: ParamDef) async {
        guard let v = Int32(edits[p.id] ?? "") else { return }
        guard let ack = await session.setParam(id: p.id, value: v) else {
            results[p.id] = "No answer"
            return
        }
        values[p.id] = ack.result == .ok ? v : ack.value
        results[p.id] = ack.result == .ok ? "Set (not saved yet)" : CommandText.ack(ack)
        edits[p.id] = nil
    }
}

/// A slider with its title and value.
struct LabeledSlider: View {
    let title: String
    @Binding var value: Double
    let range: ClosedRange<Double>
    let step: Double
    let format: String

    var body: some View {
        VStack(alignment: .leading, spacing: 2) {
            HStack {
                Text(title)
                Spacer()
                Text(format.contains("%") ? String(format: format, value) : format)
                    .font(.callout.monospacedDigit()).foregroundStyle(.secondary)
            }
            Slider(value: $value, in: range, step: step)
        }
    }
}
