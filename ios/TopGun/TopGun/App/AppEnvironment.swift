import CoreVideo
import Foundation
import os
import TopGunKit

/// The composition root (6.8). Builds every object once and wires the callbacks of the table in 6.8:
///
/// | Wiring | From | To |
/// | --- | --- | --- |
/// | Setpoints | `SetpointPump` provider | `ControlCoordinator.setpoint(nowNs:)` |
/// | Video to tracker | `VideoPipeline` tracker slot and `onStaleFrame` | `ObjectTracker.consume` and `noteStaleFrame` |
/// | Tracker to planner | `ObjectTracker.onObservation` and `onLost` | `AssistControlSource.observe` and `trackLost` |
/// | Camera zoom (I-25) | `FlightSession`, from EVENT CAM_ZOOM | `CameraZoom`, read by `ObjectTracker` per frame |
/// | Front camera | `FrontCameraSource.onFrame` | `HandPoseDetector.analyse` |
/// | Hand pose | `HandPoseDetector.onFrame` | `GestureControlSource.process` |
/// | Gesture actions | `GestureControlSource.onAction` | `FlightSession.handleGesture`, on the main actor |
///
/// The stream consumers (session changes, telemetry) live in `FlightSession.start()`.
/// Which zoom each video frame was captured at (I-25). Written on the main actor from EVENT CAM_ZOOM, read on the
/// tracker queue for every frame.
final class CameraZoom: @unchecked Sendable {
    private let lock = OSAllocatedUnfairLock(initialState: ZoomTimeline())
    /// Returns false for a repeat of a switch already recorded.
    @discardableResult
    func record(zoom: Double, fromCaptureTsMs ts: UInt32) -> Bool {
        lock.withLock { $0.record(zoom: zoom, fromCaptureTsMs: ts) }
    }
    func reset() { lock.withLock { $0.reset() } }
    func zoom(atCaptureTsMs ts: UInt32) -> Double { lock.withLock { $0.zoom(atCaptureTsMs: ts) } }
    var current: Double { lock.withLock { $0.current } }
}

@MainActor final class AppEnvironment {
    /// The detector is built after the camera, because it runs on the camera's queue. The camera reads it through
    /// this box, which is filled before the camera can start.
    private final class HandRelay: @unchecked Sendable {
        private let lock = OSAllocatedUnfairLock<HandPoseDetector?>(uncheckedState: nil)
        func set(_ d: HandPoseDetector) { lock.withLockUnchecked { $0 = d } }
        func analyse(_ buffer: CVPixelBuffer, atNs: UInt64) {
            let d = lock.withLockUnchecked { $0 }
            d?.analyse(buffer, atNs: atNs)
        }
    }

    /// Weak path from the hand queue back to the session, which is created lazily.
    @MainActor private final class SessionRef { weak var value: FlightSession? }

    static let appBuild: UInt32 = {
        let s = Bundle.main.object(forInfoDictionaryKey: "CFBundleVersion") as? String
        return s.flatMap { UInt32($0) } ?? 1
    }()

    static let appCaps: AppCaps = {
        var caps: AppCaps = [.touch, .gestureFrontCamera, .gestureDroneFeed, .tracker, .recorder]
        if GameControllerSource.featureEnabled { caps.insert(.gamepad) }
        return caps
    }()

    let wifi: WiFiMonitor
    let link: DroneLink
    let coordinator: ControlCoordinator
    let pump: SetpointPump
    let pipeline: VideoPipeline
    let tracker: ObjectTracker
    let cameraZoom: CameraZoom
    let assist: AssistControlSource
    let frontCamera: FrontCameraSource
    let handPose: HandPoseDetector
    let gestures: GestureControlSource
    let touch: TouchStickSource
    let gamepad: GameControllerSource
    let recorder: LocalRecorder
    let sdCard: SDCardRemote
    let log: FlightLog
    let geometry: VideoGeometry

    private let sessionRef: SessionRef
    private var gestureIdleTimer: DispatchSourceTimer?

    private(set) lazy var session: FlightSession = {
        let s = FlightSession(env: self)
        sessionRef.value = s
        return s
    }()

    init() {
        let linkQueue = DroneLink.makeQueue()
        let wifi = WiFiMonitor(queue: linkQueue)
        let link = DroneLink(appCaps: Self.appCaps, appBuild: Self.appBuild, wifi: wifi, queue: linkQueue)
        self.wifi = wifi
        self.link = link

        let coordinator = ControlCoordinator()
        self.coordinator = coordinator
        pump = SetpointPump(channel: link.setpointChannel, provider: { now in coordinator.setpoint(nowNs: now) })

        let pipeline = VideoPipeline(link: link)
        let assist = AssistControlSource(link: link, coordinator: coordinator)
        let cameraZoom = CameraZoom()
        let tracker = ObjectTracker(onObservation: { o in assist.observe(o) }, onLost: { assist.trackLost() },
                                    zoomAt: { ts in cameraZoom.zoom(atCaptureTsMs: ts) })
        self.cameraZoom = cameraZoom
        pipeline.onStaleFrame = { tracker.noteStaleFrame() }
        self.pipeline = pipeline
        self.assist = assist
        self.tracker = tracker

        // Gesture actions hop to the main actor. Hold and yaw nudge never come here: they are intents.
        let ref = SessionRef()
        sessionRef = ref
        let gestures = GestureControlSource(coordinator: coordinator, onAction: { action in
            Task { @MainActor in ref.value?.handleGesture(action) }
        })
        self.gestures = gestures

        let relay = HandRelay()
        let camera = FrontCameraSource(onFrame: { buffer, atNs in relay.analyse(buffer, atNs: atNs) })
        let handQueue = camera.handQueue
        let handPose = HandPoseDetector(queue: handQueue, onFrame: { frame in gestures.process(frame) })
        relay.set(handPose)
        frontCamera = camera
        self.handPose = handPose

        let touch = TouchStickSource(coordinator: coordinator)
        self.touch = touch
        gamepad = GameControllerSource(coordinator: coordinator, settings: touch.settings)

        let directory = LocalRecorder.defaultDirectory()
        recorder = LocalRecorder(directory: directory)
        sdCard = SDCardRemote(link: link)
        log = FlightLog(directory: directory)
        geometry = VideoGeometry()

        // The silence rule of the debouncer needs a clock when no hand frames arrive (6.7): 100 ms on the hand queue.
        let timer = DispatchSource.makeTimerSource(queue: handQueue)
        timer.schedule(deadline: .now() + .milliseconds(100), repeating: .milliseconds(100), leeway: .milliseconds(10))
        timer.setEventHandler { gestures.idleTick(nowNs: MonotonicClock.nowNs()) }
        timer.resume()
        gestureIdleTimer = timer
    }
}
