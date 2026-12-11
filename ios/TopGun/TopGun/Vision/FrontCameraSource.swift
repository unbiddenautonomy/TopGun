import AVFoundation
import Foundation
import os

enum CameraError: Error, Equatable, Sendable {
    case permissionDenied, permissionRestricted
    case deviceUnavailable                     // no front camera, or another app holds it
    case configurationFailed(code: Int)
    case interrupted(reason: Int)              // AVCaptureSession.InterruptionReason raw value
    case runtimeError(code: Int)
}

/// The iPhone front camera for hand gestures (6.7): 1280 x 720, 30 fps fixed, 420f, not mirrored, upright for
/// landscape right. Frames are analysed in memory and never stored or sent.
final class FrontCameraSource: NSObject, AVCaptureVideoDataOutputSampleBufferDelegate, @unchecked Sendable {
    let errors: AsyncStream<CameraError>
    private let errorsOut: AsyncStream<CameraError>.Continuation
    private let queue = DispatchQueue(label: "tg.vision.hand", qos: .userInitiated)
    private let onFrame: @Sendable (CVPixelBuffer, UInt64) -> Void
    private let session = AVCaptureSession()
    private var device: AVCaptureDevice?
    private var rotation: AVCaptureDevice.RotationCoordinator?
    private var configured = false
    private var observers: [NSObjectProtocol] = []
    private let running = OSAllocatedUnfairLock(initialState: false)

    /// The queue the frames, the hand-pose detector, and the gesture source share.
    var handQueue: DispatchQueue { queue }

    init(onFrame: @escaping @Sendable (CVPixelBuffer, UInt64) -> Void) {
        self.onFrame = onFrame
        (errors, errorsOut) = AsyncStream.makeStream(of: CameraError.self, bufferingPolicy: .bufferingNewest(8))
        super.init()
    }

    static var authorization: AVAuthorizationStatus { AVCaptureDevice.authorizationStatus(for: .video) }

    func requestAccess() async -> Bool { await AVCaptureDevice.requestAccess(for: .video) }

    /// Configures and starts the session on tg.vision.hand. Throws CameraError.
    func start() async throws {
        switch Self.authorization {
        case .denied: throw CameraError.permissionDenied
        case .restricted: throw CameraError.permissionRestricted
        case .notDetermined:
            guard await requestAccess() else { throw CameraError.permissionDenied }
        default: break
        }
        try await withCheckedThrowingContinuation { (cont: CheckedContinuation<Void, Error>) in
            queue.async { [self] in
                do {
                    try configureIfNeeded()
                    session.startRunning()
                    running.withLock { $0 = true }
                    cont.resume()
                } catch {
                    cont.resume(throwing: error)
                }
            }
        }
    }

    func stop() {
        queue.async { [self] in
            session.stopRunning()
            running.withLock { $0 = false }
        }
    }

    /// 30 or 15, from DegradePolicy.
    func setFrameRate(_ fps: Int) {
        queue.async { [self] in
            guard let device, (try? device.lockForConfiguration()) != nil else { return }
            let d = CMTime(value: 1, timescale: CMTimeScale(fps == 15 ? 15 : 30))
            device.activeVideoMinFrameDuration = d
            device.activeVideoMaxFrameDuration = d
            device.unlockForConfiguration()
        }
    }

    var isRunning: Bool { running.withLock { $0 } }

    private func configureIfNeeded() throws {
        guard !configured else { return }
        guard let dev = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .front) else {
            throw CameraError.deviceUnavailable
        }
        session.beginConfiguration()
        defer { session.commitConfiguration() }
        session.sessionPreset = .hd1280x720
        let input: AVCaptureDeviceInput
        do { input = try AVCaptureDeviceInput(device: dev) } catch {
            throw CameraError.configurationFailed(code: (error as NSError).code)
        }
        guard session.canAddInput(input) else { throw CameraError.deviceUnavailable }
        session.addInput(input)
        let output = AVCaptureVideoDataOutput()
        output.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange]
        output.alwaysDiscardsLateVideoFrames = true
        output.setSampleBufferDelegate(self, queue: queue)
        guard session.canAddOutput(output) else { throw CameraError.configurationFailed(code: -1) }
        session.addOutput(output)
        if let connection = output.connection(with: .video) {
            connection.automaticallyAdjustsVideoMirroring = false
            connection.isVideoMirrored = false
            let rc = AVCaptureDevice.RotationCoordinator(device: dev, previewLayer: nil)
            rotation = rc
            let angle = rc.videoRotationAngleForHorizonLevelCapture
            if connection.isVideoRotationAngleSupported(angle) { connection.videoRotationAngle = angle }
        }
        do {
            try dev.lockForConfiguration()
            dev.activeVideoMinFrameDuration = CMTime(value: 1, timescale: 30)
            dev.activeVideoMaxFrameDuration = CMTime(value: 1, timescale: 30)
            dev.unlockForConfiguration()
        } catch {
            throw CameraError.configurationFailed(code: (error as NSError).code)
        }
        device = dev
        observeSession()
        configured = true
    }

    private func observeSession() {
        let nc = NotificationCenter.default
        observers.append(nc.addObserver(forName: AVCaptureSession.wasInterruptedNotification, object: session, queue: nil) {
            [weak self] n in
            let reason = (n.userInfo?[AVCaptureSessionInterruptionReasonKey] as? NSNumber)?.intValue ?? 0
            self?.errorsOut.yield(.interrupted(reason: reason))
        })
        observers.append(nc.addObserver(forName: AVCaptureSession.runtimeErrorNotification, object: session, queue: nil) {
            [weak self] n in
            let code = (n.userInfo?[AVCaptureSessionErrorKey] as? NSError)?.code ?? 0
            self?.errorsOut.yield(.runtimeError(code: code))
        })
    }

    func captureOutput(_ output: AVCaptureOutput, didOutput sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        guard let buffer = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        onFrame(buffer, MonotonicClock.nowNs())
    }
}
