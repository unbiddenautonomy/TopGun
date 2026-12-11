import Foundation

public struct AssembledFrame: Sendable {
    public let frameID: UInt16; public let captureTsMs: UInt32; public let jpeg: Data
    public let firstChunkAtNs: UInt64; public let completedAtNs: UInt64
    public init(frameID: UInt16, captureTsMs: UInt32, jpeg: Data, firstChunkAtNs: UInt64, completedAtNs: UInt64) {
        self.frameID = frameID; self.captureTsMs = captureTsMs; self.jpeg = jpeg
        self.firstChunkAtNs = firstChunkAtNs; self.completedAtNs = completedAtNs
    }
}

/// Counters only ever grow. `reset()` clears the frames in flight but keeps the counters, so a reader can take
/// differences over a window across a session change.
public struct AssemblerStats: Equatable, Sendable {
    public var framesCompleted = 0, framesDropped = 0, chunksAccepted = 0, chunksRejected = 0
    public init() {}
}

/// Reassembly of VIDEO_CHUNK datagrams (rules at the end of 3.1.4 and 3.1.6). The codec has already checked the
/// sub-header: chunk index, chunk count against the frame length, and the data length of every chunk.
public struct FrameAssembler: Sendable {
    private struct Partial: Sendable {
        let frameID: UInt16; let captureTsMs: UInt32; let frameLength: UInt32; let chunkCount: UInt8
        let firstChunkAtNs: UInt64
        var chunks: [Data?]; var received = 0
    }

    private let maxFramesInFlight: Int
    private var partials: [Partial] = []          // oldest first, at most maxFramesInFlight
    private var lastFinished: UInt16?             // newest frame completed or rejected as a bad JPEG
    public private(set) var stats = AssemblerStats()

    public init(maxFramesInFlight: Int = 4) {
        self.maxFramesInFlight = max(1, maxFramesInFlight)
    }

    /// True when `a` is newer than `b` in 16-bit wrap-around order.
    static func isNewer(_ a: UInt16, than b: UInt16) -> Bool {
        let d = a &- b
        return d != 0 && d < 0x8000
    }

    /// Returns a frame when its last missing chunk arrives and it starts with FF D8 and ends with FF D9.
    public mutating func ingest(chunk: VideoChunkHeader, data: Data, nowNs: UInt64) -> AssembledFrame? {
        // A chunk of a frame that is not newer than the last finished one is late or a duplicate.
        if let lastFinished, !Self.isNewer(chunk.frameID, than: lastFinished) {
            stats.chunksRejected += 1
            return nil
        }
        let index: Int
        if let i = partials.firstIndex(where: { $0.frameID == chunk.frameID }) {
            let p = partials[i]
            guard p.chunkCount == chunk.chunkCount, p.frameLength == chunk.frameLength,
                  p.captureTsMs == chunk.captureTsMs, Int(chunk.chunkIndex) < p.chunks.count,
                  p.chunks[Int(chunk.chunkIndex)] == nil else {
                stats.chunksRejected += 1
                return nil
            }
            index = i
        } else {
            guard Int(chunk.chunkIndex) < Int(chunk.chunkCount) else {
                stats.chunksRejected += 1
                return nil
            }
            if partials.count >= maxFramesInFlight {
                partials.removeFirst()
                stats.framesDropped += 1
            }
            partials.append(Partial(frameID: chunk.frameID, captureTsMs: chunk.captureTsMs,
                                    frameLength: chunk.frameLength, chunkCount: chunk.chunkCount,
                                    firstChunkAtNs: nowNs,
                                    chunks: Array(repeating: nil, count: Int(chunk.chunkCount))))
            index = partials.count - 1
        }
        partials[index].chunks[Int(chunk.chunkIndex)] = data
        partials[index].received += 1
        stats.chunksAccepted += 1
        guard partials[index].received == Int(partials[index].chunkCount) else { return nil }

        let done = partials.remove(at: index)
        // A completed frame abandons every partial frame older than it.
        let before = partials.count
        partials.removeAll { !Self.isNewer($0.frameID, than: done.frameID) }
        stats.framesDropped += before - partials.count
        lastFinished = done.frameID

        var jpeg = Data(capacity: Int(done.frameLength))
        for part in done.chunks { if let part { jpeg.append(part) } }
        guard jpeg.count == Int(done.frameLength), Self.hasJPEGMarkers(jpeg) else {
            stats.framesDropped += 1
            return nil
        }
        stats.framesCompleted += 1
        return AssembledFrame(frameID: done.frameID, captureTsMs: done.captureTsMs, jpeg: jpeg,
                              firstChunkAtNs: done.firstChunkAtNs, completedAtNs: nowNs)
    }

    /// Drops partial frames whose first chunk arrived more than 100 ms ago.
    public mutating func expire(nowNs: UInt64) {
        let limitNs = msToNs(Timing.partialFrameTimeout)
        let before = partials.count
        partials.removeAll { nowNs > $0.firstChunkAtNs && nowNs - $0.firstChunkAtNs > limitNs }
        stats.framesDropped += before - partials.count
    }

    /// On every new session. Frames in flight are discarded without being counted as dropped.
    public mutating func reset() {
        partials.removeAll(keepingCapacity: true)
        lastFinished = nil
    }

    /// Frames waiting for chunks, for tests and the debug strip.
    public var framesInFlight: Int { partials.count }

    static func hasJPEGMarkers(_ d: Data) -> Bool {
        guard d.count >= 4 else { return false }
        let s = d.startIndex, e = d.endIndex
        return d[s] == 0xFF && d[s + 1] == 0xD8 && d[e - 2] == 0xFF && d[e - 1] == 0xD9
    }
}
