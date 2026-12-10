import CoreMedia
import CoreVideo
import Foundation
import ImageIO
import os
import TopGunKit
import VideoToolbox

struct DecodedFrame: @unchecked Sendable {
    let pixelBuffer: CVPixelBuffer     // 420f, IOSurface-backed, from the decoder's pool. Read-only after decode.
    let frameID: UInt16; let captureTsMs: UInt32; let width: Int; let height: Int
    let completedAtNs: UInt64; let decodedAtNs: UInt64
    let ageAtDecodeMs: Double?         // DroneLink.frameAgeMs at decode time. nil until the clock offset is known.
}

protocol FrameConsumer: AnyObject, Sendable {
    func consume(_ frame: DecodedFrame)      // called on tg.video.decode. Must only enqueue and return, within 0.5 ms.
}

enum DecodeError: Error, Equatable, Sendable {
    case badHeader                                     // JPEGInfo.parse returned nil
    case unsupportedSize(width: Int, height: Int)      // not 320 x 240, 640 x 480, or 800 x 600
    case sessionCreateFailed(OSStatus)
    case decodeFailed(OSStatus)
    case poolExhausted                                 // every pooled buffer is still held by a consumer
}

struct DecoderStats: Equatable, Sendable {
    var decoded = 0, failed = 0, replaced = 0          // replaced: a waiting frame overwritten by a newer one
    var meanDecodeMs = 0.0; var usingFallback = false
}

/// The output of one synchronous VideoToolbox decode.
private final class DecodeOutput: @unchecked Sendable {
    private let lock = OSAllocatedUnfairLock()
    private var status: OSStatus = noErr
    private var image: CVImageBuffer?
    func set(status s: OSStatus, image i: CVImageBuffer?) { lock.withLockUnchecked { status = s; image = i } }
    func get() -> (OSStatus, CVImageBuffer?) { lock.withLockUnchecked { (status, image) } }
}

/// Hardware JPEG decode (6.4). VideoToolbox decodes into its own buffer, which is copied into a pooled 420f buffer,
/// so the pool limit is exact: when every pooled buffer is still held, the frame is lost, never a new allocation.
/// If the VideoToolbox session cannot be created, ImageIO decodes and the result is converted into the same pool.
final class JPEGDecoder: @unchecked Sendable {
    static let supportedSizes: Set<[Int]> = [[320, 240], [640, 480], [800, 600]]

    private let queue = DispatchQueue(label: "tg.video.decode", qos: .userInitiated)
    private let onFrame: @Sendable (DecodedFrame) -> Void
    private let onError: @Sendable (DecodeError) -> Void
    private struct Slot: @unchecked Sendable { var frame: AssembledFrame?; var age: (@Sendable (UInt32, UInt64) -> Double?)? }
    private let slot = OSAllocatedUnfairLock(uncheckedState: Slot())
    private let statsLock = OSAllocatedUnfairLock(initialState: DecoderStats())

    // Only on `queue`.
    private var poolSize: Int
    private var size: (w: Int, h: Int) = (0, 0)
    private var session: VTDecompressionSession?
    private var format: CMVideoFormatDescription?
    private var pool: CVPixelBufferPool?
    private var useFallback = false
    private var failuresInARow = 0
    private var rebuiltAfterFailures = false
    private var draining = false

    init(poolSize: Int = 8,
         onFrame: @escaping @Sendable (DecodedFrame) -> Void,
         onError: @escaping @Sendable (DecodeError) -> Void) {
        self.poolSize = poolSize
        self.onFrame = onFrame
        self.onError = onError
    }

    /// Any queue. Depth-1 slot, newest wins.
    func submit(_ frame: AssembledFrame, ageProvider: @escaping @Sendable (UInt32, UInt64) -> Double?) {
        let replaced = slot.withLockUnchecked { s -> Bool in
            let had = s.frame != nil
            s.frame = frame
            s.age = ageProvider
            return had
        }
        if replaced { statsLock.withLock { $0.replaced += 1 } }
        queue.async { [weak self] in self?.drain() }
    }

    /// 8 or 4, from DegradePolicy.
    func setPoolSize(_ n: Int) {
        queue.async { [self] in
            guard n != poolSize else { return }
            poolSize = n
            pool = nil                  // rebuilt at the next frame
        }
    }

    /// New session.
    func reset() {
        queue.async { [self] in
            failuresInARow = 0
            rebuiltAfterFailures = false
        }
    }

    func snapshot() -> DecoderStats { statsLock.withLock { $0 } }

    private func drain() {
        let taken = slot.withLockUnchecked { s -> (AssembledFrame, @Sendable (UInt32, UInt64) -> Double?)? in
            guard let f = s.frame, let a = s.age else { return nil }
            s.frame = nil
            return (f, a)
        }
        guard let taken else { return }
        let (frame, age) = taken
        let start = MonotonicClock.nowNs()
        switch decode(frame) {
        case .success(let buffer):
            failuresInARow = 0
            let now = MonotonicClock.nowNs()
            let ms = Double(now - start) / 1_000_000
            statsLock.withLock { s in
                s.decoded += 1
                s.meanDecodeMs += (ms - s.meanDecodeMs) * 0.05
                s.usingFallback = useFallback
            }
            onFrame(DecodedFrame(pixelBuffer: buffer, frameID: frame.frameID, captureTsMs: frame.captureTsMs,
                                 width: size.w, height: size.h, completedAtNs: frame.completedAtNs, decodedAtNs: now,
                                 ageAtDecodeMs: age(frame.captureTsMs, now)))
        case .failure(let e):
            statsLock.withLock { $0.failed += 1 }
            onError(e)
            if case .decodeFailed = e {
                failuresInARow += 1
                if failuresInARow >= 10 && !rebuiltAfterFailures {
                    rebuiltAfterFailures = true
                    invalidateSession()
                }
            }
        }
    }

    private func decode(_ frame: AssembledFrame) -> Result<CVPixelBuffer, DecodeError> {
        guard let info = JPEGInfo.parse(frame.jpeg) else { return .failure(.badHeader) }
        guard Self.supportedSizes.contains([info.width, info.height]) else {
            return .failure(.unsupportedSize(width: info.width, height: info.height))
        }
        if info.width != size.w || info.height != size.h {
            size = (info.width, info.height)
            invalidateSession()
            pool = nil
        }
        if pool == nil, let e = makePool() { return .failure(e) }
        guard let pool else { return .failure(.poolExhausted) }

        var out: CVPixelBuffer?
        let aux = [kCVPixelBufferPoolAllocationThresholdKey: poolSize] as CFDictionary
        let status = CVPixelBufferPoolCreatePixelBufferWithAuxAttributes(kCFAllocatorDefault, pool, aux, &out)
        guard status == kCVReturnSuccess, let target = out else { return .failure(.poolExhausted) }

        if !useFallback && session == nil {
            if let e = makeSession() {
                useFallback = true
                onError(e)
            }
        }
        if useFallback { return decodeWithImageIO(frame.jpeg, into: target) }
        return decodeWithVideoToolbox(frame.jpeg, into: target)
    }

    private func makePool() -> DecodeError? {
        let attrs: [CFString: Any] = [
            kCVPixelBufferPixelFormatTypeKey: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
            kCVPixelBufferWidthKey: size.w, kCVPixelBufferHeightKey: size.h,
            kCVPixelBufferIOSurfacePropertiesKey: [:] as CFDictionary,
            kCVPixelBufferMetalCompatibilityKey: true,
        ]
        let poolAttrs = [kCVPixelBufferPoolMinimumBufferCountKey: poolSize] as CFDictionary
        var p: CVPixelBufferPool?
        let status = CVPixelBufferPoolCreate(kCFAllocatorDefault, poolAttrs, attrs as CFDictionary, &p)
        guard status == kCVReturnSuccess else { return .sessionCreateFailed(status) }
        pool = p
        return nil
    }

    private func makeSession() -> DecodeError? {
        var fmt: CMVideoFormatDescription?
        var status = CMVideoFormatDescriptionCreate(allocator: kCFAllocatorDefault, codecType: kCMVideoCodecType_JPEG,
                                                    width: Int32(size.w), height: Int32(size.h), extensions: nil,
                                                    formatDescriptionOut: &fmt)
        guard status == noErr, let fmt else { return .sessionCreateFailed(status) }
        let dest: [CFString: Any] = [
            kCVPixelBufferPixelFormatTypeKey: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
            kCVPixelBufferIOSurfacePropertiesKey: [:] as CFDictionary,
        ]
        var s: VTDecompressionSession?
        status = VTDecompressionSessionCreate(allocator: kCFAllocatorDefault, formatDescription: fmt,
                                              decoderSpecification: nil, imageBufferAttributes: dest as CFDictionary,
                                              outputCallback: nil, decompressionSessionOut: &s)
        guard status == noErr, let s else { return .sessionCreateFailed(status) }
        VTSessionSetProperty(s, key: kVTDecompressionPropertyKey_RealTime, value: kCFBooleanTrue)
        session = s
        format = fmt
        return nil
    }

    private func invalidateSession() {
        if let session { VTDecompressionSessionInvalidate(session) }
        session = nil
        format = nil
        useFallback = false
    }

    private func decodeWithVideoToolbox(_ jpeg: Data, into target: CVPixelBuffer) -> Result<CVPixelBuffer, DecodeError> {
        guard let session, let format else { return .failure(.sessionCreateFailed(-1)) }
        var block: CMBlockBuffer?
        var status = CMBlockBufferCreateWithMemoryBlock(allocator: kCFAllocatorDefault, memoryBlock: nil,
                                                        blockLength: jpeg.count, blockAllocator: kCFAllocatorDefault,
                                                        customBlockSource: nil, offsetToData: 0, dataLength: jpeg.count,
                                                        flags: kCMBlockBufferAssureMemoryNowFlag, blockBufferOut: &block)
        guard status == noErr, let block else { return .failure(.decodeFailed(status)) }
        status = jpeg.withUnsafeBytes { raw in
            CMBlockBufferReplaceDataBytes(with: raw.baseAddress!, blockBuffer: block, offsetIntoDestination: 0,
                                          dataLength: jpeg.count)
        }
        guard status == noErr else { return .failure(.decodeFailed(status)) }
        var sample: CMSampleBuffer?
        var sampleSize = jpeg.count
        status = CMSampleBufferCreateReady(allocator: kCFAllocatorDefault, dataBuffer: block, formatDescription: format,
                                           sampleCount: 1, sampleTimingEntryCount: 0, sampleTimingArray: nil,
                                           sampleSizeEntryCount: 1, sampleSizeArray: &sampleSize, sampleBufferOut: &sample)
        guard status == noErr, let sample else { return .failure(.decodeFailed(status)) }

        // Without the asynchronous flag the handler runs before DecodeFrame returns. The box keeps that legal if the
        // SDK marks the handler @Sendable.
        let result = DecodeOutput()
        status = VTDecompressionSessionDecodeFrame(session, sampleBuffer: sample, flags: [], infoFlagsOut: nil) {
            s, _, image, _, _ in
            result.set(status: s, image: image)
        }
        guard status == noErr else { return .failure(.decodeFailed(status)) }
        VTDecompressionSessionWaitForAsynchronousFrames(session)
        let (callbackStatus, image) = result.get()
        guard callbackStatus == noErr, let decoded = image else { return .failure(.decodeFailed(callbackStatus)) }
        return Self.copy420(from: decoded, to: target) ? .success(target) : .failure(.decodeFailed(-2))
    }

    private func decodeWithImageIO(_ jpeg: Data, into target: CVPixelBuffer) -> Result<CVPixelBuffer, DecodeError> {
        guard let src = CGImageSourceCreateWithData(jpeg as CFData, nil),
              let image = CGImageSourceCreateImageAtIndex(src, 0, [kCGImageSourceShouldCacheImmediately: true] as CFDictionary)
        else { return .failure(.decodeFailed(-3)) }
        return Self.convert(image, into: target) ? .success(target) : .failure(.decodeFailed(-4))
    }

    /// Plane-by-plane copy of two 420f buffers of the same size.
    static func copy420(from src: CVPixelBuffer, to dst: CVPixelBuffer) -> Bool {
        guard CVPixelBufferGetPlaneCount(src) == 2, CVPixelBufferGetPlaneCount(dst) == 2,
              CVPixelBufferGetWidth(src) == CVPixelBufferGetWidth(dst),
              CVPixelBufferGetHeight(src) == CVPixelBufferGetHeight(dst) else { return false }
        CVPixelBufferLockBaseAddress(src, .readOnly)
        CVPixelBufferLockBaseAddress(dst, [])
        defer {
            CVPixelBufferUnlockBaseAddress(dst, [])
            CVPixelBufferUnlockBaseAddress(src, .readOnly)
        }
        for plane in 0..<2 {
            guard let s = CVPixelBufferGetBaseAddressOfPlane(src, plane),
                  let d = CVPixelBufferGetBaseAddressOfPlane(dst, plane) else { return false }
            let rows = CVPixelBufferGetHeightOfPlane(src, plane)
            let sStride = CVPixelBufferGetBytesPerRowOfPlane(src, plane)
            let dStride = CVPixelBufferGetBytesPerRowOfPlane(dst, plane)
            let n = min(sStride, dStride)
            for r in 0..<rows { memcpy(d + r * dStride, s + r * sStride, n) }
        }
        return true
    }

    /// ImageIO fallback: RGB to 420f, BT.601 full range. Slow, measured against the 6 ms budget at Gate -1.
    static func convert(_ image: CGImage, into dst: CVPixelBuffer) -> Bool {
        let w = CVPixelBufferGetWidth(dst), h = CVPixelBufferGetHeight(dst)
        guard image.width == w, image.height == h else { return false }
        var rgba = [UInt8](repeating: 0, count: w * h * 4)
        let drawn = rgba.withUnsafeMutableBytes { raw -> Bool in
            guard let ctx = CGContext(data: raw.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4,
                                      space: CGColorSpaceCreateDeviceRGB(),
                                      bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue) else { return false }
            ctx.draw(image, in: CGRect(x: 0, y: 0, width: w, height: h))
            return true
        }
        guard drawn else { return false }
        CVPixelBufferLockBaseAddress(dst, [])
        defer { CVPixelBufferUnlockBaseAddress(dst, []) }
        guard let yBase = CVPixelBufferGetBaseAddressOfPlane(dst, 0)?.assumingMemoryBound(to: UInt8.self),
              let cBase = CVPixelBufferGetBaseAddressOfPlane(dst, 1)?.assumingMemoryBound(to: UInt8.self) else { return false }
        let yStride = CVPixelBufferGetBytesPerRowOfPlane(dst, 0), cStride = CVPixelBufferGetBytesPerRowOfPlane(dst, 1)
        func clamp(_ v: Double) -> UInt8 { UInt8(max(0, min(255, v.rounded()))) }
        for y in 0..<h {
            for x in 0..<w {
                let i = (y * w + x) * 4
                let r = Double(rgba[i]), g = Double(rgba[i + 1]), b = Double(rgba[i + 2])
                yBase[y * yStride + x] = clamp(0.299 * r + 0.587 * g + 0.114 * b)
                if y % 2 == 0 && x % 2 == 0 {
                    let c = (y / 2) * cStride + x
                    cBase[c] = clamp(128 - 0.168736 * r - 0.331264 * g + 0.5 * b)
                    cBase[c + 1] = clamp(128 + 0.5 * r - 0.418688 * g - 0.081312 * b)
                }
            }
        }
        return true
    }
}
