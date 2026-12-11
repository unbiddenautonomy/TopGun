import AVFoundation
import CoreMedia
import os
import SwiftUI
import UIKit

/// Where the picture sits inside the video view, for the overlay and for tap mapping.
@MainActor final class VideoGeometry: ObservableObject {
    @Published var videoRect: CGRect = .zero
}

/// Shows frames at once, with no timebase and no jitter buffer (6.4). A frozen picture is the correct picture of a
/// stalled link; the HUD shows the frame age beside it.
final class VideoLayerView: UIView, FrameConsumer {
    /// The renderer and the last picture size, shared with the decode queue.
    private final class Sink: @unchecked Sendable {
        let renderer: AVSampleBufferVideoRenderer
        let size = OSAllocatedUnfairLock(initialState: CGSize.zero)
        init(renderer: AVSampleBufferVideoRenderer) { self.renderer = renderer }
    }

    override class var layerClass: AnyClass { AVSampleBufferDisplayLayer.self }

    /// Set once after init, read from the decode queue.
    private let sinkLock = OSAllocatedUnfairLock<Sink?>(uncheckedState: nil)
    weak var pipeline: VideoPipeline?
    var geometry: VideoGeometry?

    override init(frame: CGRect) {
        super.init(frame: frame)
        backgroundColor = .black
        if let display = layer as? AVSampleBufferDisplayLayer {
            display.videoGravity = .resizeAspect
            let sink = Sink(renderer: display.sampleBufferRenderer)
            sinkLock.withLockUnchecked { $0 = sink }
        }
    }

    required init?(coder: NSCoder) { nil }

    private nonisolated var activeSink: Sink? { sinkLock.withLockUnchecked { $0 } }

    /// Where the picture sits inside the view.
    var videoRect: CGRect {
        let size = activeSink?.size.withLock { $0 } ?? .zero
        guard size.width > 0, size.height > 0 else { return bounds }
        return AVMakeRect(aspectRatio: size, insideRect: bounds)
    }

    override func layoutSubviews() {
        super.layoutSubviews()
        geometry?.videoRect = videoRect
    }

    /// Wraps the buffer in a CMSampleBuffer marked DisplayImmediately and enqueues it. Called on tg.video.decode.
    nonisolated func consume(_ frame: DecodedFrame) {
        var format: CMVideoFormatDescription?
        guard CMVideoFormatDescriptionCreateForImageBuffer(allocator: kCFAllocatorDefault, imageBuffer: frame.pixelBuffer,
                                                           formatDescriptionOut: &format) == noErr, let format else { return }
        var timing = CMSampleTimingInfo(duration: .invalid, presentationTimeStamp: .zero, decodeTimeStamp: .invalid)
        var sample: CMSampleBuffer?
        guard CMSampleBufferCreateReadyWithImageBuffer(allocator: kCFAllocatorDefault, imageBuffer: frame.pixelBuffer,
                                                       formatDescription: format, sampleTiming: &timing,
                                                       sampleBufferOut: &sample) == noErr, let sample else { return }
        if let attachments = CMSampleBufferGetSampleAttachmentsArray(sample, createIfNecessary: true),
           CFArrayGetCount(attachments) > 0 {
            let dict = unsafeBitCast(CFArrayGetValueAtIndex(attachments, 0), to: CFMutableDictionary.self)
            CFDictionarySetValue(dict, Unmanaged.passUnretained(kCMSampleAttachmentKey_DisplayImmediately).toOpaque(),
                                 Unmanaged.passUnretained(kCFBooleanTrue).toOpaque())
        }
        guard let s = activeSink else { return }
        let newSize = CGSize(width: frame.width, height: frame.height)
        let changed = s.size.withLock { old -> Bool in
            defer { old = newSize }
            return old != newSize
        }
        if s.renderer.status == .failed { s.renderer.flush() }
        s.renderer.enqueue(sample)
        if changed {
            Task { @MainActor [weak self] in self?.setNeedsLayout() }
        }
    }
}

struct DroneVideoView: UIViewRepresentable {
    let pipeline: VideoPipeline
    let geometry: VideoGeometry

    func makeUIView(context: Context) -> VideoLayerView {
        let v = VideoLayerView(frame: .zero)
        v.pipeline = pipeline
        v.geometry = geometry
        pipeline.setDisplay(v)
        return v
    }

    func updateUIView(_ view: VideoLayerView, context: Context) {}

    static func dismantleUIView(_ view: VideoLayerView, coordinator: ()) {
        view.pipeline?.setDisplay(nil)
    }
}
