import Foundation
import os
import SwiftUI
import TopGunKit
import UIKit

struct CommandFailure: Equatable, Sendable {
    var id: CommandID
    var error: CommandError?                   // transport failure, or
    var ack: CommandAckMessage?                // an ack whose result is not OK
    var text: String                           // the sentence shown to the pilot, from the table of 6.9
}

/// In priority order. The HUD shows the first that applies.
enum Banner: Equatable, Sendable {
    case emergency(Reason), linkLost, failsafe(descending: Bool, canResume: Bool), batteryLand, telemetryLost,
         droneRestarted, rcOverride, targetLost, linkPoor, batteryWarn, heightCeiling, thermal(ThermalLevel),
         controllerLost, recordingStopped(String), droneFault(FaultFlags), info(String)
}

/// The one observable store the views read (6.8). It consumes every stream, runs the 10 Hz policy tick, and owns
/// every pilot action.
@MainActor final class FlightSession: ObservableObject {
    // Link
    @Published private(set) var linkState: LinkState = .idle
    @Published private(set) var session: SessionInfo?
    @Published private(set) var linkMetrics: LinkMetrics?
    // Drone
    @Published private(set) var telemetry: TelemetrySample?
    @Published private(set) var status: StatusMessage?
    @Published private(set) var flightState: FlightState?
    @Published private(set) var prearm: PrearmFlags = []
    @Published private(set) var faults: FaultFlags = []
    @Published private(set) var heightBand: HeightBand?        // nil without barometer frames (I-7)
    @Published private(set) var standoff: StandoffLevel?       // nil until the drone reports a forward rangefinder (I-9)
    // Camera zoom (I-25), from EVENT CAM_ZOOM. Unavailable until the drone reports a camera with a 2x window.
    @Published private(set) var cameraZoom = 1.0
    @Published private(set) var zoomAvailable = false
    @Published private(set) var events: [LoggedEvent] = []
    // Video, tracking, assist
    @Published private(set) var videoStats = VideoStats()
    @Published private(set) var trackerState: TrackerState = .idle
    @Published private(set) var assistPhase: AssistPhase = .off
    @Published private(set) var plannerOutput: PlannerOutput?
    @Published private(set) var engageBlockers: EngageBlockers = []
    // Gestures
    @Published var gesturesEnabled = false { didSet { updateFrontCamera() } }      // off at every launch (4.8)
    @Published var gestureCamera: GestureCamera = .front { didSet { updateFrontCamera() } }
    @Published private(set) var gestureStatus: GestureStatus?
    // Recording
    @Published private(set) var recorderState: RecorderState = .idle
    @Published var autoRecord = true
    // Policy and prompts
    @Published private(set) var degrade: DegradeDecision
    @Published private(set) var preflight: PreflightReport
    @Published private(set) var banner: Banner?
    @Published private(set) var pendingCommands: Set<CommandID> = []
    @Published private(set) var lastCommandFailure: CommandFailure?
    @Published private(set) var estopHoldProgress: Double?
    @Published var outdoorFlight = false
    @Published private(set) var cameraError: CameraError?
    @Published private(set) var flightStartedAtNs: UInt64?
    @Published private(set) var pumpStats: PumpStats?
    @Published private(set) var controlSnapshot: ControlSnapshot?
    // Assist settings, kept between launches
    @Published var omegaStarDps: Double { didSet { pushOrbitSettings() } }
    @Published var thetaOrbitDeg: Double { didSet { pushOrbitSettings() } }

    unowned let env: AppEnvironment
    private var policy = DegradePolicy()
    private var tasks: [Task<Void, Never>] = []
    private var scene: AppScene = .active
    private var confirmed: Set<PreflightItem> = []
    private var airspaceConfirmedOn: Date?
    private var memoryWarningPending = false
    private var freeStorageMB = 0
    private var lastStorageCheckNs: UInt64 = 0
    private var estopTask: Task<Void, Never>?
    private var lastBootID: UInt32?
    private var droneRestartedUntilNs: UInt64?
    private var heightMonitor = HeightCeilingMonitor()
    private var noticeUntilNs: UInt64 = 0
    private var notice: String?
    private var recorderStopped: (text: String, untilNs: UInt64)?
    private var autoStopTask: Task<Void, Never>?
    private var pendingLogBegin: UInt64?
    private var logOpen = false
    private var lastPlannerPublishNs: UInt64 = 0
    private var lastTelemetryPublishNs: UInt64 = 0
    private var controllerLostUntilNs: UInt64?
    private let massKey = "tg.loggedMassGrams"
    private static let omegaKey = "tg.omegaStarDps", thetaKey = "tg.thetaOrbitDeg", stickKey = "tg.stickSettings"
    private var started = false

    init(env: AppEnvironment) {
        self.env = env
        degrade = DegradeDecision()
        preflight = PreflightChecklist.evaluate(PreflightInputs(linkConnected: false))
        let d = UserDefaults.standard
        omegaStarDps = d.object(forKey: Self.omegaKey) as? Double ?? PlannerConfig().omegaStarDps
        thetaOrbitDeg = d.object(forKey: Self.thetaKey) as? Double ?? PlannerConfig().thetaOrbitDeg
    }

    var loggedMassGrams: Double? {
        let v = UserDefaults.standard.double(forKey: massKey)
        return v > 0 ? v : nil
    }

    // MARK: Start

    /// Opens video, starts the link, the stream consumers, and the 10 Hz policy timer.
    func start() async {
        guard !started else { return }
        started = true
        UIDevice.current.isBatteryMonitoringEnabled = true
        pushOrbitSettings()
        restoreStickSettings()
        NotificationCenter.default.addObserver(forName: UIApplication.didReceiveMemoryWarningNotification, object: nil,
                                               queue: .main) { [weak self] _ in
            Task { @MainActor in self?.memoryWarningPending = true }
        }
        var port: UInt16 = 0
        do { port = try await env.pipeline.start() } catch { log("link", 2, "Video socket failed: \(error)") }
        await env.link.start(videoRxPort: port, videoProfileRequest: 1)
        env.pump.start()
        env.touch.start()
        env.gestures.start()
        env.gamepad.start()
        env.pipeline.setTracker(env.tracker)
        env.pipeline.setRecorder(env.recorder)

        let link = env.link
        tasks.append(Task { [weak self] in for await s in link.states { self?.handleLinkState(s) } })
        tasks.append(Task { [weak self] in for await t in link.telemetry { self?.handleTelemetry(t) } })
        tasks.append(Task { [weak self] in for await s in link.status { self?.handleStatus(s) } })
        tasks.append(Task { [weak self] in for await e in link.events { await self?.handleEvent(e) } })
        tasks.append(Task { [weak self] in for await m in link.metrics { self?.linkMetrics = m } })
        let tracker = env.tracker, assist = env.assist, gestures = env.gestures, recorder = env.recorder
        tasks.append(Task { [weak self] in for await s in tracker.states { self?.trackerState = s } })
        tasks.append(Task { [weak self] in for await p in assist.phases { self?.handleAssistPhase(p) } })
        tasks.append(Task { [weak self] in for await o in assist.outputs { self?.handlePlannerOutput(o) } })
        tasks.append(Task { [weak self] in for await s in gestures.statuses { self?.gestureStatus = s } })
        tasks.append(Task { [weak self] in for await s in recorder.states { self?.handleRecorder(s) } })
        let camera = env.frontCamera, gamepad = env.gamepad
        tasks.append(Task { [weak self] in for await e in camera.errors { self?.handleCameraError(e) } })
        tasks.append(Task { [weak self] in for await e in gamepad.events { await self?.handleGamepad(e) } })
        tasks.append(Task { [weak self] in
            while !Task.isCancelled {
                self?.policyTick()
                try? await Task.sleep(for: .milliseconds(100))
            }
        })
    }

    // MARK: Streams

    private func handleLinkState(_ s: LinkState) {
        linkState = s
        session = s.session
        switch s {
        case .connected(let info):
            if let previous = lastBootID, previous != info.bootID {
                // A new drone run: every drone-derived property resets.
                telemetry = nil; status = nil; flightState = nil; prearm = []; faults = []
                heightMonitor = HeightCeilingMonitor(); heightBand = nil; standoff = nil
                // A new drone clock: the zoom switches recorded so far no longer apply. The drone reports its zoom
                // at once for the new session and twice more within 4 s, so a report handled before this reset
                // comes again (I-25).
                env.cameraZoom.reset(); cameraZoom = 1; zoomAvailable = false
                droneRestartedUntilNs = MonotonicClock.nowNs() &+ 5_000_000_000
                log("link", 1, "Drone restarted (boot id \(String(info.bootID, radix: 16)))")
            }
            lastBootID = info.bootID
            env.pipeline.setSession(info.sessionID)
            env.sdCard.sessionChanged(info)
            env.assist.sessionChanged(info)
            UIApplication.shared.isIdleTimerDisabled = true
            log("link", 0, info.isRebind ? "Link re-bound" : "Connected, session \(info.sessionID)")
        case .lost(let e, let retry):
            env.touch.releaseAll()
            env.assist.disengage(.policy("link lost"))
            env.pipeline.setSession(nil)
            log("link", 2, "Link lost (\(e)), retry in \(retry) ms")
        case .idle, .waitingForWiFi, .versionMismatch:
            env.pipeline.setSession(nil)
            env.sdCard.sessionChanged(nil)
            env.assist.sessionChanged(nil)
            UIApplication.shared.isIdleTimerDisabled = false
        case .connecting, .busy:
            break
        }
    }

    private func handleTelemetry(_ t: TelemetrySample) {
        let previous = flightState
        let now = MonotonicClock.nowNs()
        prearm = t.prearm
        flightState = t.state
        let band = heightMonitor.update(altitudeM: t.altitudeM)
        if band != heightBand { heightBand = band }
        if now - lastTelemetryPublishNs >= 40_000_000 || previous != t.state {
            telemetry = t                               // 25 Hz or less
            lastTelemetryPublishNs = now
        }
        env.assist.noteTelemetry(t)
        let log = env.log
        Task { await log.sample(t) }

        guard previous != t.state else { return }
        if previous == .armedIdle && t.state == .manualFlight {
            flightStartedAtNs = now
            autoStopTask?.cancel()
            autoStopTask = nil
            if autoRecord && session?.capabilities.contains(.camera) == true && !isRecording { env.recorder.start() }
            pendingLogBegin = now
        }
        if t.state == .disarmedSafe || t.state == .emergencyDisarmed {
            flightStartedAtNs = nil
            if isRecording && autoRecord {
                autoStopTask?.cancel()
                autoStopTask = Task { [weak self] in
                    try? await Task.sleep(for: .seconds(2))
                    guard let self, !Task.isCancelled, !(self.flightState?.motorsLive ?? false) else { return }
                    self.env.recorder.stop()
                }
            }
            endLog()
            if assistPhase.isActive { env.assist.disengage(.droneCancelled(t.lastReason)) }
        }
        if previous == .assistedTracking && assistPhase == .engaged && t.state != .assistedTracking {
            env.assist.disengage(.droneCancelled(t.lastReason))
        }
    }

    private func handleStatus(_ s: StatusMessage) {
        status = s
        faults = s.faultFlags
        env.sdCard.apply(s)
    }

    private func handleEvent(_ e: EventMessage) async {
        env.sdCard.apply(e)
        if e.code == .camZoom {
            // The drone repeats this event; only a new switch is logged.
            guard handleCamZoom(e) else { return }
        }
        await env.log.append(e, atNs: MonotonicClock.nowNs())
        switch e.code {
        case .battery: Haptics.warning()
        case .fcArmRefused: showNotice(DroneEventText.armRefused(e))        // 6.9, with the reasons of I-22
        case .calResult: if let text = DroneEventText.calibrationFailed(e) { showNotice(text) }
        case .standoff:                                                       // I-9
            standoff = StandoffLevel(rawValue: e.arg0)
            // The strip always shows the limit; the banner only while assist flies, when the limit acts.
            if assistPhase.isActive, let text = DroneEventText.standoff(e) { showNotice(text) }
        default: break
        }
        events = await env.log.recent(50)
    }

    private func handleAssistPhase(_ p: AssistPhase) {
        assistPhase = p
        if case .ended(let reason) = p {
            log("assist", reason == .pilot ? 0 : 1, "Assist ended: \(reason)")
            if reason == .targetLost { Haptics.warning() }
        }
    }

    private func handlePlannerOutput(_ o: PlannerOutput) {
        let now = MonotonicClock.nowNs()
        if let end = o.moveEnded { log("assist", 0, "Move ended: \(end)") }
        guard now - lastPlannerPublishNs >= 100_000_000 else { return }   // 10 Hz
        lastPlannerPublishNs = now
        plannerOutput = o
    }

    private func handleRecorder(_ s: RecorderState) {
        recorderState = s
        switch s {
        case .recording(let file, _, _, _):
            if pendingLogBegin != nil { beginLog(baseName: file.deletingPathExtension().lastPathComponent) }
        case .failed(let e):
            let text: String
            switch e {
            case .storageLow(let mb): text = "Phone storage low (\(mb) MB)"
            case .writerFailed: text = "Recording failed"
            case .writerSetupFailed: text = "Recording could not start"
            case .noFrames: text = "No video was recorded"
            case .saveToPhotosFailed: text = "Saving to Photos failed"
            }
            recorderStopped = (text, MonotonicClock.nowNs() &+ 5_000_000_000)
            log("recorder", 1, text)
        case .idle, .finishing:
            break
        }
    }

    private func handleCameraError(_ e: CameraError) {
        cameraError = e
        log("gesture", 1, "Camera: \(e)")
    }

    private func handleGamepad(_ e: GamepadEvent) async {
        switch e {
        case .connected(let name): log("link", 0, "Controller \(name) connected")
        case .disconnected:
            controllerLostUntilNs = MonotonicClock.nowNs() &+ 5_000_000_000
            log("link", 1, "Controller lost")
        case .landPressed: await land()
        case .estopHeld: await fireEstop()
        }
    }

    // MARK: Policy tick, 10 Hz

    private func policyTick() {
        let now = MonotonicClock.nowNs()
        let link = env.link
        let video = env.pipeline.snapshot()
        videoStats = video
        pumpStats = env.pump.snapshot()
        controlSnapshot = env.coordinator.snapshot()
        if now - lastStorageCheckNs >= 5_000_000_000 || lastStorageCheckNs == 0 {
            lastStorageCheckNs = now
            freeStorageMB = LocalRecorder.freeMB(at: LocalRecorder.defaultDirectory())
        }
        let battery = UIDevice.current.batteryLevel
        let phonePct: Int? = battery < 0 ? nil : Int((battery * 100).rounded())

        // 1. Gather.
        var skipPermille = 0
        if case .recording(_, _, let frames, let skipped) = recorderState, frames + skipped > 0 {
            skipPermille = 1000 * skipped / (frames + skipped)
        }
        let inputs = DegradeInputs(
            nowNs: now, linkConnected: session != nil, airborne: flightState?.isAirborne ?? false,
            assistActive: assistPhase.isActive, recording: isRecording, smoothedRttMs: link.smoothedRttMs(),
            telemetryAgeMs: link.telemetryAgeMs(nowNs: now), videoDropPermille: video.receiver.dropPermille,
            videoFpsX10: video.receiver.fpsX10, lastFrameAgeMs: video.lastFrameAgeMs,
            meanVisionMs: env.tracker.snapshot().meanVisionMs + env.handPose.snapshot().meanVisionMs,
            thermal: Self.thermal(), availableMemoryMB: Int(os_proc_available_memory() / 1_048_576),
            memoryWarning: memoryWarningPending, recorderSkipPermille: skipPermille, freeStorageMB: freeStorageMB,
            phoneBatteryPct: phonePct, scene: scene)
        memoryWarningPending = false

        // 2. Evaluate and act.
        let (decision, actions) = policy.evaluate(inputs)
        degrade = decision
        for a in actions { run(a) }

        // 3. Levels.
        env.pipeline.setVisionDivider(decision.visionDivider)
        env.pipeline.setPoolSize(decision.framePoolSize)
        env.frontCamera.setFrameRate(decision.frontCameraFps)
        env.handPose.setPaused(decision.handPosePaused)
        env.recorder.setBitRateScale(decision.recorderBitRateScale)

        // 4. Context.
        let arbiterSuppressed = controlSnapshot?.arbiter.gesturesSuppressed ?? false
        env.coordinator.setContext(ControlContext(linkConnected: session != nil, limits: session?.limits,
                                                  flightState: flightState, sceneActive: scene == .active,
                                                  gesturesEnabled: gesturesEnabled, stickSettings: env.touch.settings))
        let rtt = inputs.smoothedRttMs ?? 0, tAge = inputs.telemetryAgeMs ?? .infinity
        var personBox: NormalizedRect?
        if case .tracking(let o) = trackerState, o.kind == .person { personBox = o.box }
        env.gestures.setContext(GestureContext(
            enabled: gesturesEnabled, camera: gestureCamera, flightState: flightState,
            linkHealthy: session != nil && rtt <= 350 && tAge <= 300,
            policyAllows: gestureCamera == .front ? decision.gesturesAllowed : decision.droneFeedGesturesAllowed,
            moveRunning: plannerOutput.map { $0.submode == .relocate || $0.submode == .orbit } ?? false,
            trackedPersonBox: personBox, suppressedByTouch: arbiterSuppressed, cameraError: cameraError,
            cameraPermitted: FrontCameraSource.authorization != .denied && FrontCameraSource.authorization != .restricted))
        env.pipeline.setDroneFeedGestures(gesturesEnabled && gestureCamera == .droneFeed ? env.handPose : nil)
        var flags: AppFlags = []
        if scene == .active { flags.insert(.appForeground) }
        if isRecording { flags.insert(.recordingLocal) }
        if case .tracking = trackerState { flags.insert(.trackerLocked) }
        if gesturesEnabled { flags.insert(.gesturesEnabled) }
        if inputs.thermal == .serious { flags.insert(.thermalSerious) }
        if inputs.thermal == .critical { flags.insert(.thermalCritical) }
        if decision.warnings.contains(.phoneBatteryLow) { flags.insert(.lowPhoneBattery) }
        if env.touch.input.anyTouched { flags.insert(.pilotTouchPresent) }
        let hb = HeartbeatInputs(videoFpsX10: UInt16(clamping: video.receiver.fpsX10),
                                 videoDropPermille: UInt16(clamping: video.receiver.dropPermille), appFlags: flags,
                                 phoneBattPct: phonePct.map { UInt8(clamping: $0) } ?? 0xFF)
        Task { await link.setHeartbeatInputs(hb) }

        // 5. Edges.
        let edges = env.coordinator.drainEdges()
        if edges.pilotOverrodeAssist { env.assist.disengage(.pilotOverride) }
        if edges.handsFreeLand {
            showNotice("No hands on the sticks for 5 s: landing")
            Task { await self.land() }
        }
        if edges.plannerStale { log("assist", 1, "Planner output stale: hold sent") }

        // 6. Preflight and blockers.
        preflight = PreflightChecklist.evaluate(preflightInputs(tAge: inputs.telemetryAgeMs, phonePct: phonePct,
                                                                 thermal: inputs.thermal))
        engageBlockers = env.assist.blockers(assistContext())

        // Flight log without a recording begins after 1 s.
        if let since = pendingLogBegin, now - since > 1_000_000_000 { beginLog(baseName: LocalRecorder.fileBase(Date())) }

        // 7. Banner.
        banner = chooseBanner(thermal: inputs.thermal, now: now)
    }

    private func run(_ a: DegradeAction) {
        switch a {
        case .cancelAssist(let rule): env.assist.disengage(.policy(rule))
        case .setVideoProfile(let p): Task { await self.setVideoProfile(p, fpsCap: 0) }
        case .stopRecording(let rule):
            env.recorder.stop()
            recorderStopped = ("Recording stopped: \(rule)", MonotonicClock.nowNs() &+ 5_000_000_000)
        case .land(let repeats, let spacing, let rule):
            log("policy", 2, "Landing: \(rule)")
            let link = env.link
            Task { _ = try? await link.sendBurst(.land, count: max(1, repeats), spacingMs: spacing) }
        case .haptic: Haptics.warning()
        case .log(let rule): log("policy", 1, "Policy: \(rule)")
        }
    }

    private func preflightInputs(tAge: Double?, phonePct: Int?, thermal: ThermalLevel) -> PreflightInputs {
        let today = airspaceConfirmedOn.map { Calendar.current.isDateInToday($0) } ?? false
        return PreflightInputs(linkConnected: session != nil, protocolOK: session != nil, telemetryAgeMs: tAge,
                               prearm: prearm, statusFlags: telemetry?.statusFlags ?? [], faults: faults,
                               resetReason: status?.resetReason, phoneBatteryPct: phonePct,
                               videoFpsX10: videoStats.receiver.fpsX10, freeStorageMB: freeStorageMB, autoRecord: autoRecord,
                               thermal: thermal, loggedMassGrams: loggedMassGrams,
                               propsAndDuctsConfirmed: confirmed.contains(.propsAndDucts),
                               areaClearConfirmed: confirmed.contains(.areaClear), outdoorFlight: outdoorFlight,
                               airspaceConfirmedToday: today)
    }

    func assistContext() -> AssistContext {
        let now = MonotonicClock.nowNs()
        return AssistContext(session: session, telemetry: telemetry, telemetryAgeMs: env.link.telemetryAgeMs(nowNs: now),
                             smoothedRttMs: env.link.smoothedRttMs(), videoFpsX10: videoStats.receiver.fpsX10,
                             lastFrameAgeMs: videoStats.lastFrameAgeMs, engageAllowedByPolicy: degrade.engageAllowed)
    }

    private func chooseBanner(thermal: ThermalLevel, now: UInt64) -> Banner? {
        let flags = telemetry?.statusFlags ?? []
        if flightState == .emergencyDisarmed { return .emergency(telemetry?.lastReason ?? .none) }
        if linkState.isLost { return .linkLost }
        if flightState == .failsafeHoldOrDescend {
            let descending = flags.contains(.fsPhaseDescend)
            let reason = telemetry?.lastReason ?? .none
            let resumable = descending && (reason == .linkLoss || reason == .cmdLand) && !flags.contains(.battLand)
            return .failsafe(descending: descending, canResume: resumable)
        }
        if flags.contains(.battLand) { return .batteryLand }
        if degrade.warnings.contains(.telemetryLost) { return .telemetryLost }
        if let until = droneRestartedUntilNs, now < until { return .droneRestarted }
        if flags.contains(.physCtrlActive) { return .rcOverride }
        if assistPhase == .ended(.targetLost) { return .targetLost }
        if degrade.linkIndicator == .poor { return .linkPoor }
        if flags.contains(.battWarn) { return .batteryWarn }
        if heightBand == .above { return .heightCeiling }
        if thermal == .serious || thermal == .critical { return .thermal(thermal) }
        if let until = controllerLostUntilNs, now < until { return .controllerLost }
        if let r = recorderStopped, now < r.untilNs { return .recordingStopped(r.text) }
        let active = faults.subtracting([.wdtResetLastBoot, .brownoutLastBoot, .panicResetLastBoot])
        if !active.isEmpty { return .droneFault(active) }
        if let notice, now < noticeUntilNs { return .info(notice) }
        if let f = lastCommandFailure, now < noticeUntilNs { return .info(f.text) }
        return nil
    }

    // MARK: Scene

    func scenePhaseChanged(_ phase: AppScene) {
        scene = phase
        switch phase {
        case .active:
            let link = env.link
            Task { await link.appDidBecomeActive() }
            if case .interrupted? = cameraError { cameraError = nil }   // the capture session resumes by itself
        case .inactive:
            env.touch.releaseAll()
        case .background:
            env.touch.releaseAll()
            if isRecording {
                let app = UIApplication.shared
                var id: UIBackgroundTaskIdentifier = .invalid
                id = app.beginBackgroundTask { app.endBackgroundTask(id) }
                env.recorder.stop()
                Task {
                    try? await Task.sleep(for: .seconds(3))
                    app.endBackgroundTask(id)
                }
            }
        }
        policyTick()           // the background LAND burst is the policy's sceneBackground action
    }

    // MARK: Pilot actions

    /// Needs preflight.canArm, degrade.armAllowed, and the left stick fully down.
    func arm() async {
        guard preflight.canArm, degrade.armAllowed, env.touch.leftFullyDown else { return }
        _ = await command(.arm, arg0: TGLP.armToken)
    }

    func disarm() async { _ = await command(.disarm, retryOnTimeout: true) }
    func land() async { _ = await command(.land, retryOnTimeout: true) }
    func resume() async { _ = await command(.resume) }
    func clearEmergency() async { _ = await command(.clearEmergency) }
    func calibrate(kind: Int32) async { _ = await command(.calibrate, arg0: kind) }

    func setVideoProfile(_ profile: UInt8, fpsCap: UInt8) async {
        _ = await command(.setVideoProfile, arg0: Int32(profile), arg1: Int32(fpsCap))
    }

    /// Camera zoom (I-25): SET_PARAM CAM_ZOOM. The zoom changes when EVENT CAM_ZOOM says so, with the first frame
    /// captured at it.
    func setCameraZoom(_ zoom: Int32) async {
        let ack = await command(.setParam, arg0: Int32(ParamDef.camZoomID), arg1: zoom)
        if ack?.result == .errUnsupported { zoomAvailable = false }
    }

    /// Returns true for a switch not seen before.
    private func handleCamZoom(_ e: EventMessage) -> Bool {
        let zoom = e.arg0 == 2 ? 2.0 : 1.0
        let result = CamZoomResult(rawValue: e.arg2) ?? .ok
        let isNew = env.cameraZoom.record(zoom: zoom, fromCaptureTsMs: UInt32(bitPattern: e.arg1))
        cameraZoom = env.cameraZoom.current
        zoomAvailable = result != .unsupported
        if isNew && result == .sensorError { showNotice("The camera refused the 2x window. Back at 1x.") }
        return isNew
    }

    func setParam(id: UInt16, value: Int32) async -> CommandAckMessage? {
        await command(.setParam, arg0: Int32(id), arg1: value)
    }

    func getParam(id: UInt16) async -> Int32? {
        guard let ack = await command(.getParam, arg0: Int32(id)), ack.result == .ok else { return nil }
        return ack.value
    }

    func saveParams() async { _ = await command(.saveParams) }
    func reboot() async { _ = await command(.reboot, arg0: TGLP.rebootToken) }

    /// Starts the 250 ms hold.
    func estopPressed() {
        estopTask?.cancel()
        estopHoldProgress = 0
        estopTask = Task { [weak self] in
            let start = MonotonicClock.nowNs()
            while !Task.isCancelled {
                let p = min(1, Double(MonotonicClock.nowNs() - start) / Double(Timing.estopHold * 1_000_000))
                self?.estopHoldProgress = p
                if p >= 1 { break }
                try? await Task.sleep(for: .milliseconds(10))
            }
            guard !Task.isCancelled, let self else { return }
            await self.fireEstop()
            // The burst repeats while the button is still held and no ack came.
            while !Task.isCancelled, self.estopHoldProgress != nil, self.lastCommandFailure?.id == .estop {
                await self.fireEstop()
            }
        }
    }

    /// Before 250 ms: cancels.
    func estopReleased() {
        estopTask?.cancel()
        estopTask = nil
        estopHoldProgress = nil
    }

    private func fireEstop() async {
        env.coordinator.noteEstop(atNs: MonotonicClock.nowNs())
        Haptics.heavy()
        log("command", 2, "ESTOP")
        _ = await command(.estop, burst: (5, 10))
    }

    /// Each awaits its ack. A failure is published in lastCommandFailure.
    @discardableResult
    private func command(_ id: CommandID, arg0: Int32 = 0, arg1: Int32 = 0, burst: (Int, Int)? = nil,
                         retryOnTimeout: Bool = false) async -> CommandAckMessage? {
        pendingCommands.insert(id)
        defer { pendingCommands.remove(id) }
        let link = env.link
        var retried = false
        while true {
            do {
                let ack: CommandAckMessage
                if let (count, spacing) = burst {
                    ack = try await link.sendBurst(id, count: count, spacingMs: spacing, arg0: arg0, arg1: arg1)
                } else {
                    ack = try await link.send(id, arg0: arg0, arg1: arg1)
                }
                if ack.result == .ok {
                    if lastCommandFailure?.id == id { lastCommandFailure = nil }
                } else {
                    fail(CommandFailure(id: id, error: nil, ack: ack, text: CommandText.ack(ack)))
                }
                return ack
            } catch let e as CommandError {
                if case .timedOut = e, retryOnTimeout, !retried {
                    retried = true                              // DISARM and LAND: sent once more as a new command
                    continue
                }
                if case .superseded = e { log("command", 0, "\(id) superseded"); return nil }
                fail(CommandFailure(id: id, error: e, ack: nil, text: CommandText.error(e)))
                return nil
            } catch {
                return nil
            }
        }
    }

    private func fail(_ f: CommandFailure) {
        lastCommandFailure = f
        noticeUntilNs = MonotonicClock.nowNs() &+ 4_000_000_000
        notice = nil
        log("command", f.ack?.result == .errToken ? 2 : 1, "\(f.id): \(f.text)")
    }

    // MARK: Tracking and assist

    func selectTarget(atX x: Double, y: Double) {
        guard (0...1).contains(x), (0...1).contains(y) else { return }
        env.tracker.select(atX: x, y: y)
    }

    func selectTarget(box: NormalizedRect) { env.tracker.select(box: box) }

    func clearTarget() {
        env.tracker.clear()
        if assistPhase.isActive { env.assist.disengage(.pilot) }
    }

    func engageAssist() { engageBlockers = env.assist.engage(assistContext()) }
    func disengageAssist() { env.assist.disengage(.pilot) }
    func assistRequest(_ r: AssistRequest) {
        if !env.assist.request(r) { showNotice("Not now: \(r)") }
    }

    // MARK: Recording, gestures, confirmations

    var isRecording: Bool { if case .recording = recorderState { return true } else { return false } }

    func toggleRecording() {
        if isRecording { env.recorder.stop() } else { env.recorder.start() }
    }

    func handleGesture(_ a: GestureAction) {
        log("gesture", 0, "\(a)")
        switch a {
        case .land: Task { await self.land() }
        case .holdBegan:
            if flightState == .assistedTracking {
                env.assist.disengage(.pilotOverride)
                let link = env.link
                Task { _ = try? await link.send(.setMode, arg0: 0) }
            }
        case .nudgeCyStar(let steps): assistRequest(.nudgeCyStar(steps: steps))
        case .relocate(let dir, let angle): assistRequest(.relocate(dir: dir, angleDeg: angle))
        case .toggleRecording: toggleRecording()
        case .windowOpened: Haptics.light()
        case .holdEnded, .windowClosed, .landCancelled, .yawNudge: break
        }
    }

    func confirm(_ item: PreflightItem) {
        confirmed.insert(item)
        if item == .airspace { airspaceConfirmedOn = Date() }
    }

    func logMass(grams: Double) {
        guard grams.isFinite, grams > 0 else { return }
        UserDefaults.standard.set(grams, forKey: massKey)
    }

    // MARK: Settings and files

    /// Starts the front camera while gestures are on and use it, and stops it otherwise.
    private func updateFrontCamera() {
        let camera = env.frontCamera
        if gesturesEnabled && gestureCamera == .front {
            guard !camera.isRunning else { return }
            cameraError = nil
            Task { [weak self] in
                do { try await camera.start() } catch let e as CameraError { self?.handleCameraError(e) } catch {}
            }
        } else if camera.isRunning {
            camera.stop()
        }
    }

    private func pushOrbitSettings() {
        env.assist.setOrbitSettings(omegaStarDps: omegaStarDps, thetaOrbitDeg: thetaOrbitDeg)
        UserDefaults.standard.set(omegaStarDps, forKey: Self.omegaKey)
        UserDefaults.standard.set(thetaOrbitDeg, forKey: Self.thetaKey)
    }

    /// Stick limits are kept between launches. TouchStickSource forwards every change to the gamepad source.
    private func restoreStickSettings() {
        let d = UserDefaults.standard
        if let v = d.array(forKey: Self.stickKey) as? [Double], v.count == 2 {
            env.touch.settings = StickSettings(tiltMaxAppDeg: v[0], yawMaxAppDps: v[1])
        }
        let gamepad = env.gamepad
        let key = Self.stickKey
        env.touch.onSettingsChange = { s in
            gamepad.setSettings(s)
            UserDefaults.standard.set([s.tiltMaxAppDeg, s.yawMaxAppDps], forKey: key)
        }
        gamepad.setSettings(env.touch.settings)
    }

    /// Recordings and flight logs in Documents/Recordings, newest first.
    func recordings() -> [URL] { env.recorder.recordings() }

    func flightLogFiles() -> [URL] {
        let dir = LocalRecorder.defaultDirectory()
        let files = (try? FileManager.default.contentsOfDirectory(at: dir, includingPropertiesForKeys: [.creationDateKey])) ?? []
        return files.filter { $0.pathExtension == "json" }.sorted {
            let a = (try? $0.resourceValues(forKeys: [.creationDateKey]).creationDate) ?? .distantPast
            let b = (try? $1.resourceValues(forKeys: [.creationDateKey]).creationDate) ?? .distantPast
            return a > b
        }
    }

    func saveToPhotos(_ file: URL) async {
        do { try await env.recorder.saveToPhotos(file); showNotice("Saved to Photos") }
        catch { showNotice("Saving to Photos failed") }
    }

    func deleteRecording(_ file: URL) {
        do { try env.recorder.delete(file) } catch { showNotice("Could not delete the file") }
    }

    /// SET_PARAM is accepted for live parameters in every state except 0, and for the others in states 1, 2, and 7
    /// (3.1.5).
    func canWriteParam(live: Bool) -> Bool {
        guard session != nil, let s = flightState else { return false }
        if live { return s != .boot }
        return s == .calibrating || s == .disarmedSafe || s == .emergencyDisarmed
    }

    // MARK: Helpers

    private func beginLog(baseName: String) {
        pendingLogBegin = nil
        guard let s = session else { return }
        logOpen = true
        let log = env.log
        Task { await log.begin(session: s, baseName: baseName) }
    }

    private func endLog() {
        pendingLogBegin = nil
        guard logOpen else { return }
        logOpen = false
        let log = env.log
        Task { _ = await log.end() }
    }

    private func showNotice(_ text: String) {
        notice = text
        noticeUntilNs = MonotonicClock.nowNs() &+ 4_000_000_000
    }

    private func log(_ origin: String, _ severity: Int, _ text: String) {
        let log = env.log
        let now = MonotonicClock.nowNs()
        Task { [weak self] in
            await log.append(origin: origin, severity: severity, text: text, atNs: now)
            let recent = await log.recent(50)
            self?.events = recent
        }
    }

    static func thermal() -> ThermalLevel {
        switch ProcessInfo.processInfo.thermalState {
        case .nominal: return .nominal
        case .fair: return .fair
        case .serious: return .serious
        case .critical: return .critical
        @unknown default: return .serious
        }
    }
}

/// The pilot-facing sentences of 6.9.
enum CommandText {
    static func error(_ e: CommandError) -> String {
        switch e {
        case .notConnected: return "Not connected to the drone"
        case .timedOut: return "No answer from the drone"
        case .superseded: return "Replaced by a newer command"
        }
    }

    static func ack(_ a: CommandAckMessage) -> String {
        switch a.result {
        case .ok: return "OK"
        case .errPrearm:
            return PrearmFlags.named.filter { a.prearmFailMask.contains($0.0) }
                .map { "\($0.1): \(PreflightChecklist.remedy(for: $0.0))" }.joined(separator: " ")
        case .errState: return stateBits(a)
        case .errBusy:
            switch a.id {
            case .arm, .setMode, .resume, .clearEmergency: return "Link too slow, try again"
            default: return "Drone is busy"
            }
        case .errToken: return "Internal error"
        case .errStorage: return a.id == .sdRecord ? "No usable microSD card" : "Saving the parameters failed"
        case .errArg: return "Value not accepted (current \(a.value))"
        case .errUnsupported: return "Not supported on this drone"
        }
    }

    /// The `value` bits of ERR_STATE, per command (3.1.5).
    static func stateBits(_ a: CommandAckMessage) -> String { stateBits(id: a.id, value: a.value) }

    static func stateBits(id: CommandID, value: Int32) -> String {
        let table: [Int: String]
        switch id {
        case .setMode:
            table = [0: "Hover estimate not ready", 1: "Airborne for less than 3 s", 2: "No planner setpoint yet",
                     3: "No usable track", 4: "Link too lossy", 5: "Drone is degraded", 6: "Battery too low",
                     7: "Not possible in this state"]
        case .resume:
            table = [0: "This failsafe cannot be resumed", 1: "Battery too low", 2: "Drone is degraded",
                     3: "Touch a stick first", 7: "Not possible in this state"]
        case .clearEmergency:
            table = [0: "Wait 2 s after the stop", 1: "A fault is still active", 7: "Not possible in this state"]
        default:
            table = [7: "Not possible in this state"]
        }
        let v = Int(value)
        let lines = table.keys.sorted().filter { v & (1 << $0) != 0 }.compactMap { table[$0] }
        return lines.isEmpty ? "Not possible in this state" : lines.joined(separator: ". ")
    }
}

/// UIKit haptics on the main actor.
@MainActor enum Haptics {
    static func warning() { UINotificationFeedbackGenerator().notificationOccurred(.warning) }
    static func heavy() { UIImpactFeedbackGenerator(style: .heavy).impactOccurred() }
    static func light() { UIImpactFeedbackGenerator(style: .light).impactOccurred() }
}
