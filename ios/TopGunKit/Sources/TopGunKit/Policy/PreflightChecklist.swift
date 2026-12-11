import Foundation

public enum PreflightItem: Int, CaseIterable, Sendable {
    case link, firmware, telemetry, prearm, droneBattery, phoneBattery, video, storage, thermal,
         massLogged, propsAndDucts, areaClear, airspace
}

public enum ItemStatus: Equatable, Sendable {
    case pass, warn(String), fail(String), needsConfirmation

    public var blocksArming: Bool {
        switch self {
        case .fail, .needsConfirmation: return true
        case .pass, .warn: return false
        }
    }
}

public struct PreflightInputs: Sendable {
    public var linkConnected: Bool; public var protocolOK: Bool; public var telemetryAgeMs: Double?
    public var prearm: PrearmFlags; public var statusFlags: StatusFlags; public var faults: FaultFlags; public var resetReason: UInt8?
    public var phoneBatteryPct: Int?; public var videoFpsX10: Int; public var freeStorageMB: Int; public var autoRecord: Bool
    public var thermal: ThermalLevel
    public var loggedMassGrams: Double?        // the pilot's scale reading for this airframe configuration
    public var propsAndDuctsConfirmed: Bool; public var areaClearConfirmed: Bool
    public var outdoorFlight: Bool; public var airspaceConfirmedToday: Bool

    /// Defaults describe a ready drone and a pilot who has confirmed everything.
    public init(linkConnected: Bool = true, protocolOK: Bool = true, telemetryAgeMs: Double? = 40,
                prearm: PrearmFlags = [], statusFlags: StatusFlags = [.linkOK, .vehicleHealthy, .calibrated],
                faults: FaultFlags = [], resetReason: UInt8? = nil, phoneBatteryPct: Int? = 80, videoFpsX10: Int = 250,
                freeStorageMB: Int = 20_000, autoRecord: Bool = true, thermal: ThermalLevel = .nominal,
                loggedMassGrams: Double? = 180, propsAndDuctsConfirmed: Bool = true, areaClearConfirmed: Bool = true,
                outdoorFlight: Bool = false, airspaceConfirmedToday: Bool = false) {
        self.linkConnected = linkConnected; self.protocolOK = protocolOK; self.telemetryAgeMs = telemetryAgeMs
        self.prearm = prearm; self.statusFlags = statusFlags; self.faults = faults; self.resetReason = resetReason
        self.phoneBatteryPct = phoneBatteryPct; self.videoFpsX10 = videoFpsX10; self.freeStorageMB = freeStorageMB
        self.autoRecord = autoRecord; self.thermal = thermal; self.loggedMassGrams = loggedMassGrams
        self.propsAndDuctsConfirmed = propsAndDuctsConfirmed; self.areaClearConfirmed = areaClearConfirmed
        self.outdoorFlight = outdoorFlight; self.airspaceConfirmedToday = airspaceConfirmedToday
    }
}

public struct PreflightReport: Equatable, Sendable {
    public var items: [PreflightItem: ItemStatus]
    public var canArm: Bool                    // no item is fail or needsConfirmation
    public var firstBlocker: PreflightItem?
}

/// The item table of 6.8.
public enum PreflightChecklist {
    public static let massLimitGrams = 250.0

    public static func evaluate(_ i: PreflightInputs) -> PreflightReport {
        var items: [PreflightItem: ItemStatus] = [:]

        items[.link] = i.linkConnected ? .pass : .fail("Not connected to the drone's Wi-Fi.")
        items[.firmware] = i.protocolOK ? .pass : .fail("The drone firmware does not speak protocol version 1. Update the app or the drone.")
        if let age = i.telemetryAgeMs, age <= Double(Timing.telemetryStale) {
            items[.telemetry] = .pass
        } else {
            items[.telemetry] = .fail("No fresh telemetry from the drone.")
        }

        let resetNote = resetWarning(i.faults, reason: i.resetReason)
        if i.prearm.isEmpty {
            items[.prearm] = resetNote.map { ItemStatus.warn($0) } ?? .pass
        } else {
            var lines: [String] = []
            for (bit, name) in PrearmFlags.named where i.prearm.contains(bit) {
                lines.append("\(name): \(remedy(for: bit))")
            }
            let known = PrearmFlags.named.reduce(UInt16(0)) { $0 | $1.0.rawValue }
            let unknown = i.prearm.rawValue & ~known
            if unknown != 0 { lines.append("Unknown prearm bits 0x\(String(unknown, radix: 16)): update the app.") }
            if let resetNote { lines.append(resetNote) }
            items[.prearm] = .fail(lines.joined(separator: "\n"))
        }

        if i.statusFlags.contains(.battLand) {
            items[.droneBattery] = .warn("Drone battery is at the landing level. Charge or swap it.")
        } else if i.statusFlags.contains(.battWarn) {
            items[.droneBattery] = .warn("Drone battery is low. Keep the flight short.")
        } else {
            items[.droneBattery] = .pass
        }

        if let pct = i.phoneBatteryPct {
            if pct < 5 { items[.phoneBattery] = .fail("Phone battery below 5 %. Charge the phone before flying.") }
            else if pct < 10 { items[.phoneBattery] = .warn("Phone battery below 10 %.") }
            else { items[.phoneBattery] = .pass }
        } else {
            items[.phoneBattery] = .warn("Phone battery level unknown.")
        }

        items[.video] = i.videoFpsX10 >= 100 ? .pass
            : .warn("Video below 10 fps. Fly by line of sight only. Assisted flight is unavailable.")
        items[.storage] = (i.freeStorageMB >= 500 || !i.autoRecord) ? .pass
            : .warn("Less than 500 MB free on the phone. The flight will not be recorded.")

        switch i.thermal {
        case .nominal, .fair: items[.thermal] = .pass
        case .serious: items[.thermal] = .warn("The phone is hot. Video analysis runs at half rate.")
        case .critical: items[.thermal] = .fail("The phone is too hot to fly. Let it cool down.")
        }

        if let g = i.loggedMassGrams, g.isFinite, g > 0 {
            items[.massLogged] = g < massLimitGrams ? .pass
                : .fail("The logged take-off mass is \(Int(g.rounded())) g. It must be under 250 g.")
        } else {
            items[.massLogged] = .needsConfirmation
        }
        items[.propsAndDucts] = i.propsAndDuctsConfirmed ? .pass : .needsConfirmation
        items[.areaClear] = i.areaClearConfirmed ? .pass : .needsConfirmation
        items[.airspace] = (!i.outdoorFlight || i.airspaceConfirmedToday) ? .pass : .needsConfirmation

        let first = PreflightItem.allCases.first { items[$0]?.blocksArming ?? true }
        return PreflightReport(items: items, canArm: first == nil, firstBlocker: first)
    }

    /// The confirmation text of the airspace item.
    public static let airspaceText = "Outdoor flight: check the Digital Sky airspace map for this location today, "
        + "and stay below 30 m above ground."

    /// One sentence per prearm bit, shown under the Arm slider.
    public static func remedy(for bit: PrearmFlags) -> String {
        switch bit {
        case .linkNotFresh: return "Keep the app open and close to the drone until the link is steady."
        case .throttleNotLow: return "Hold the left stick fully down."
        case .notCalibrated: return "Place the drone level and still, then run Calibrate."
        case .tiltTooHigh: return "Set the drone down on a level surface."
        case .vbatTooLow: return "Charge or swap the drone battery."
        case .faultActive: return "Open Diagnostics to see the fault, then reboot the drone."
        case .benchMode: return "Bench mode is on. Turn it off in Diagnostics and reboot."
        case .fcNotReady: return "The flight controller is not ready. Check its wiring and wait for it to boot."
        case .gyroMoving: return "Keep the drone still until the gyro settles."
        case .appNotForeground: return "Bring the app to the foreground and unlock the phone."
        case .degraded: return "The drone is degraded. Wait for it to recover or reboot it."
        case .emergencyLatched: return "An emergency stop is latched. Disarm, check the drone, then clear it."
        case .flashBusy: return "A parameter save is running. Wait a moment."
        default: return "Check the drone in Diagnostics."
        }
    }

    /// A reset by watchdog, brownout, or panic in the last run adds a warning to the prearm item.
    static func resetWarning(_ f: FaultFlags, reason: UInt8?) -> String? {
        let cause: String
        if f.contains(.wdtResetLastBoot) { cause = "a watchdog" }
        else if f.contains(.brownoutLastBoot) { cause = "a brownout" }
        else if f.contains(.panicResetLastBoot) { cause = "a firmware panic" }
        else { return nil }
        let code = reason.map { " (reset reason \($0))" } ?? ""
        return "The drone was reset by \(cause) in its last run\(code). Check the battery and wiring before flying."
    }
}
