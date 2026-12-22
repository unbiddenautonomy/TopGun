import SwiftUI
import TopGunKit

/// LinkMetrics, PumpStats, VideoStats, TrackerStats, HandStats, ControlSnapshot, PlannerDebug, the whole
/// StatusMessage, and the event log (6.8). Shares the flight log files.
struct DiagnosticsView: View {
    @EnvironmentObject private var session: FlightSession

    var body: some View {
        TimelineView(.periodic(from: .now, by: 0.5)) { _ in
            List {
                linkSection
                droneSection
                videoSection
                visionSection
                controlSection
                plannerSection
                logSection
                filesSection
            }
        }
        .navigationTitle("Diagnostics")
    }

    // MARK: Sections

    private var linkSection: some View {
        Section("Link") {
            row("State", TelemetryStripView.linkText(session.linkState))
            if let s = session.session {
                row("Session", "\(s.sessionID), boot \(String(s.bootID, radix: 16))")
                row("Target", s.targetType == .splitFC ? "Split FC" : "Single ESP32")
                row("Firmware", "\(s.firmware.major).\(s.firmware.minor).\(s.firmware.patch)")
                row("Capabilities", String(s.capabilities.rawValue, radix: 16))
            }
            if session.standoff != nil || session.session?.capabilities.contains(.tofForward) == true {
                row("Forward range", TelemetryStripView.standoffText(session.standoff) ?? "clear")   // I-9
            }
            if let m = session.linkMetrics {
                row("RTT", m.smoothedRttMs.map { String(format: "%.1f ms (last %.1f)", $0, m.lastRttSampleMs ?? 0) } ?? "--")
                row("Telemetry age", m.telemetryAgeMs.map { String(format: "%.0f ms", $0) } ?? "--")
                row("Telemetry loss", "\(m.telemetryLossPermille) ‰")
                row("Sent", "hello \(m.hellosSent), heartbeat \(m.heartbeatsSent), command \(m.commandsSent)")
                row("Commands", "retries \(m.commandRetries), timeouts \(m.commandTimeouts)")
                row("Received", "\(m.datagramsReceived), wrong session \(m.wrongSession), stale \(m.staleSequence)")
                row("Reconnects", "\(m.reconnects)")
                if !m.codecErrors.isEmpty {
                    row("Codec errors", m.codecErrors.map { "\($0.key): \($0.value)" }.sorted().joined(separator: ", "))
                }
            }
            if let p = session.pumpStats {
                row("Setpoints", "ticks \(p.ticks), sent \(p.sent), idle \(p.idle), late \(p.late)")
                row("Pump jitter", "\(p.maxJitterUs) µs max")
            }
        }
    }

    private var droneSection: some View {
        Section("Drone") {
            if let s = session.status {
                row("Uptime", "\(s.uptimeS) s")
                row("Heap", "free \(s.heapFreeKb) kB, min \(s.heapMinKb) kB, largest \(s.heapLargestKb) kB")
                row("PSRAM", "\(s.psramFreeKb) kB free")
                row("CPU", "core 0 \(s.cpu0Pct) %, core 1 \(s.cpu1Pct) %")
                row("Loop", "\(s.loopMaxUs) µs max")
                row("Camera", String(format: "%.1f fps, sent %.1f fps, dropped %ld", Double(s.camFpsX10) / 10,
                                     Double(s.txFpsX10) / 10, Int(s.framesDropped)))
                row("Video", "profile \(s.videoProfile), JPEG quality \(s.jpegQuality)")
                row("microSD", TelemetryStripView.sdText(s.sdState))
                row("Degrade level", "\(s.degradeLevel)")
                row("Temperature", "\(s.tempC) °C")
                row("Reset reason", "\(s.resetReason)")
                row("Faults", Self.faultText(s.faultFlags))
                row("FC mode", "\(s.fcModeCode)")
                row("Wi-Fi channel", "\(s.wifiChannel)")
            } else {
                Text("No STATUS yet").foregroundStyle(.secondary)
            }
            if let t = session.telemetry {
                row("State", "\(TelemetryStripView.stateText(t.state)), reason \(t.lastReason)")
                row("Attitude", String(format: "roll %.1f°, pitch %.1f°, yaw %.1f°", t.rollDeg, t.pitchDeg, t.yawDeg))
                row("Battery", String(format: "%.2f V, compensated %.2f V", t.vbatV, t.vbatCompV))
                row("Throttle", String(format: "out %.2f, hover %.2f, ceiling %.2f", t.throttleOut, t.hoverThrottle,
                                       t.throttleCeiling))
                row("Setpoint", "age \(t.setpointAgeMs) ms, loss \(t.setpointLossPermille) ‰")
                row("Prearm", PrearmFlags.named.filter { t.prearm.contains($0.0) }.map(\.1).joined(separator: ", "))
            }
        }
    }

    private var videoSection: some View {
        let v = session.videoStats
        return Section("Video") {
            row("Picture", "\(v.width) x \(v.height)")
            row("Rate", String(format: "%.1f fps, drop %ld ‰", Double(v.receiver.fpsX10) / 10, v.receiver.dropPermille))
            row("Frame age", v.lastFrameAgeMs.map { String(format: "%.0f ms", $0) } ?? "unknown")
            row("Datagrams", "\(v.receiver.datagrams), codec errors \(v.receiver.codecErrors), wrong session \(v.receiver.wrongSession)")
            row("Decoder", String(format: "%ld decoded, %ld failed, %ld replaced, %.1f ms mean%@", v.decoder.decoded,
                                  v.decoder.failed, v.decoder.replaced, v.decoder.meanDecodeMs,
                                  v.decoder.usingFallback ? ", fallback" : ""))
            row("Vision", "stale \(v.staleForVision), divided \(v.visionDivided)")
        }
    }

    private var visionSection: some View {
        let t = session.env.tracker.snapshot()
        let h = session.env.handPose.snapshot()
        return Section("Vision") {
            row("Tracker", String(format: "%ld frames, %ld skipped, %ld reseeds, %ld errors, %.1f ms", t.frames,
                                  t.visionSkipped, t.reseeds, t.visionErrors, t.meanVisionMs))
            row("Hand pose", String(format: "%ld frames, %ld skipped, %ld errors, %.1f ms", h.frames, h.skipped,
                                    h.visionErrors, h.meanVisionMs))
            row("Phone policy", Self.degradeText(session.degrade))
        }
    }

    private var controlSection: some View {
        Section("Control") {
            if let c = session.controlSnapshot {
                let i = c.arbiter.intent, m = c.governor.message
                row("Source", "\(i.source)\(c.arbiter.gesturesSuppressed ? ", gestures suppressed" : "")")
                row("Intent", String(format: "roll %.1f, pitch %.1f, yaw %.0f, thr %.2f", i.rollDeg, i.pitchDeg,
                                     i.yawRateDps, i.throttle))
                row("Wire", "roll \(m.rollCmd), pitch \(m.pitchCmd), yaw \(m.yawRateCmd), thr \(m.throttleCmd)")
                row("Flags", String(m.flags.rawValue, radix: 2))
                row("Governor", "\(c.governor.clamped ? "clamped " : "")\(c.governor.sanitised ? "sanitised" : "")")
            } else {
                Text("No setpoint yet").foregroundStyle(.secondary)
            }
        }
    }

    private var plannerSection: some View {
        Section("Planner") {
            if let o = session.plannerOutput {
                let d = o.debug
                row("Mode", "\(AssistPanelView.submodeText(o.submode)), valid \(o.trackValid)")
                row("Targets", String(format: "h* %.2f, cy* %.2f, arc %.0f°", o.hStar, o.cyStar, o.arcDeg))
                row("Errors", String(format: "ex %.3f, beta %.1f°, ey %.3f, es %.3f", d.ex, d.betaDeg, d.ey, d.es))
                row("Rates", String(format: "dEy %.3f, dEs %.3f, omega %.1f°/s", d.dEy, d.dEs, d.omegaMeasDps))
                row("Orbit", String(format: "theta %.1f°, yaw I %.2f, dt %.3f", d.thetaUsedDeg, d.yawIntegral, d.dt))
            } else {
                Text("Assist not running").foregroundStyle(.secondary)
            }
        }
    }

    private var logSection: some View {
        Section("Events") {
            ForEach(session.events) { e in
                VStack(alignment: .leading, spacing: 2) {
                    Text(e.text).foregroundStyle(e.severity >= 2 ? .red : (e.severity == 1 ? .orange : .primary))
                    Text("\(e.origin) · \(e.wallClock.formatted(date: .omitted, time: .standard))")
                        .font(.caption2).foregroundStyle(.secondary)
                }
            }
        }
    }

    private var filesSection: some View {
        Section("Flight logs") {
            let files = session.flightLogFiles()
            if files.isEmpty { Text("No flight logs yet").foregroundStyle(.secondary) }
            ForEach(files, id: \.self) { url in
                ShareLink(item: url) { Label(url.lastPathComponent, systemImage: "square.and.arrow.up") }
            }
        }
    }

    // MARK: Helpers

    private func row(_ title: String, _ value: String) -> some View {
        HStack(alignment: .firstTextBaseline) {
            Text(title)
            Spacer()
            Text(value).font(.callout.monospacedDigit()).foregroundStyle(.secondary).multilineTextAlignment(.trailing)
        }
    }

    static func faultText(_ f: FaultFlags) -> String {
        let names = FaultFlags.named.filter { f.contains($0.0) }.map(\.1)
        return names.isEmpty ? "none" : names.joined(separator: ", ")
    }

    static func degradeText(_ d: DegradeDecision) -> String {
        var parts: [String] = []
        if d.visionDivider == 2 { parts.append("vision half rate") }
        if d.frontCameraFps == 15 { parts.append("front camera 15 fps") }
        if d.framePoolSize == 4 { parts.append("pool 4") }
        if d.recorderBitRateScale < 1 { parts.append("recorder half bit rate") }
        if d.handPosePaused { parts.append("hand pose paused") }
        if !d.engageAllowed { parts.append("assist blocked") }
        if !d.armAllowed { parts.append("arming blocked") }
        return parts.isEmpty ? "normal" : parts.joined(separator: ", ")
    }
}
