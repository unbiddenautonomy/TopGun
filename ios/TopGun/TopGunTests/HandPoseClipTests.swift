import CoreVideo
import TopGunKit
import XCTest
@testable import TopGun

/// Gate -1 vision checks 4, 5, and 7 (7.2): recorded front-camera clips through Vision's hand pose, the classifier,
/// the debouncer, and the interpreter, on the clip's own timestamps.
final class HandPoseClipTests: XCTestCase {
    final class Collected: @unchecked Sendable {
        private let lock = NSLock()
        private var all: [HandFrame] = []
        func add(_ f: HandFrame) { lock.withLock { all.append(f) } }
        var frames: [HandFrame] { lock.withLock { all } }
    }

    static let classByName: [String: GestureClass] =
        Dictionary(uniqueKeysWithValues: GestureClass.allCases.map { (String(describing: $0), $0) })

    /// Hand frames for every image of a clip. HandPoseDetector.analyse runs on the caller's queue.
    private func detect(_ folder: URL, _ clip: Fixtures.HandClip) throws -> (frames: [HandFrame], meanVisionMs: Double) {
        let collected = Collected()
        let detector = HandPoseDetector(queue: DispatchQueue(label: "test.hand"), onFrame: { collected.add($0) })
        for (i, name) in clip.frames.enumerated() {
            let jpeg = try Data(contentsOf: folder.appendingPathComponent(name))
            let buffer = try XCTUnwrap(Fixtures.bgra(jpeg), "\(name) is not a readable JPEG")
            detector.analyse(buffer, atNs: UInt64((Double(i) * 1e9 / clip.fps).rounded()))
        }
        return (collected.frames, detector.snapshot().meanVisionMs)
    }

    private func clips() throws -> [(URL, Fixtures.HandClip)] {
        let clips = try Fixtures.clips("hands", as: Fixtures.HandClip.self)
        if clips.isEmpty { throw XCTSkip("No hand clips in Fixtures/hands. See Fixtures/README.md.") }
        return clips
    }

    /// The debounced class after every frame, with its time in ms.
    static func debounced(_ frames: [HandFrame]) -> [(ms: Double, active: GestureClass)] {
        var debouncer = GestureDebouncer()
        let config = ClassifierConfig()
        return frames.map { f in
            _ = debouncer.push(GestureClassifier.classify(f, config: config), atNs: f.atNs)
            return (Double(f.atNs) / 1e6, debouncer.active)
        }
    }

    /// Check 4: every class recognised within 1000 ms in 90 % of its attempts or more, and confused with another class
    /// at most once in 20. Check 7 (device only): hand pose 20 ms or less per frame on average.
    func testGestureClassesAreRecognisedInTime() throws {
        var attempts: [GestureClass: Int] = [:], hits: [GestureClass: Int] = [:], confusions: [GestureClass: Int] = [:]
        var visionMs: [Double] = []
        for (folder, clip) in try clips() where !clip.activity {
            let (frames, ms) = try detect(folder, clip)
            visionMs.append(ms)
            let timeline = Self.debounced(frames)
            for e in clip.events {
                let expected = try XCTUnwrap(Self.classByName[e.gesture], "unknown class \(e.gesture)")
                attempts[expected, default: 0] += 1
                let during = timeline.filter { $0.ms >= e.startMs && $0.ms <= e.endMs }
                if during.contains(where: { $0.active == expected && $0.ms <= e.startMs + 1000 }) {
                    hits[expected, default: 0] += 1
                }
                if during.contains(where: { $0.active != .none && $0.active != expected }) {
                    confusions[expected, default: 0] += 1
                }
            }
        }
        if attempts.isEmpty { throw XCTSkip("No gesture events in the hand clips") }
        for (c, n) in attempts.sorted(by: { $0.key.rawValue < $1.key.rawValue }) {
            let rate = Double(hits[c, default: 0]) / Double(n)
            print("gesture \(c): \(hits[c, default: 0]) of \(n) within 1000 ms, \(confusions[c, default: 0]) confused")
            XCTAssertGreaterThanOrEqual(rate, 0.90, "\(c) recognised in \(Int(rate * 100)) % of attempts")
            XCTAssertLessThanOrEqual(Double(confusions[c, default: 0]) / Double(n), 0.05, "\(c) confused too often")
        }
        #if !targetEnvironment(simulator)
        let mean = visionMs.reduce(0, +) / Double(max(1, visionMs.count))
        XCTAssertLessThanOrEqual(mean, 20, "hand pose mean \(mean) ms per frame")
        #endif
    }

    /// Check 5: ordinary activity with a second person in view gives zero accepted commands and at most 2 false
    /// OPEN_PALM holds. The interpreter runs as in manual flight, with gestures on and every gate open.
    func testOrdinaryActivityGivesNoCommands() throws {
        var commands: [GestureAction] = [], holds = 0, ran = false
        for (folder, clip) in try clips() where clip.activity {
            ran = true
            let (frames, _) = try detect(folder, clip)
            var debouncer = GestureDebouncer()
            var interpreter = GestureInterpreter()
            let config = ClassifierConfig()
            for f in frames {
                _ = debouncer.push(GestureClassifier.classify(f, config: config), atNs: f.atNs)
                let out = interpreter.step(InterpreterInputs(nowNs: f.atNs, active: debouncer.active,
                                                             activeSinceNs: debouncer.activeSinceNs,
                                                             flightState: .manualFlight))
                for a in out.actions {
                    switch a {
                    case .holdBegan: holds += 1
                    case .land, .nudgeCyStar, .relocate, .toggleRecording, .yawNudge: commands.append(a)
                    case .holdEnded, .windowOpened, .windowClosed, .landCancelled: break
                    }
                }
            }
        }
        if !ran { throw XCTSkip("No activity clip in Fixtures/hands") }
        XCTAssertTrue(commands.isEmpty, "accepted commands: \(commands)")
        XCTAssertLessThanOrEqual(holds, 2, "false OPEN_PALM holds")
    }

    /// Runs without clips: an empty picture gives a frame with no hands, stamped with the given time.
    func testEmptyPictureGivesNoHands() throws {
        let collected = Collected()
        let detector = HandPoseDetector(queue: DispatchQueue(label: "test.hand"), onFrame: { collected.add($0) })
        let jpeg = JPEGDecoderTests.makeJPEG(width: 640, height: 480)
        let buffer = try XCTUnwrap(Fixtures.bgra(jpeg))
        detector.analyse(buffer, atNs: 123_000_000)
        let f = try XCTUnwrap(collected.frames.first)
        XCTAssertEqual(f.hands.count, 0)
        XCTAssertEqual(f.camera, .front)
        XCTAssertEqual(f.atNs, 123_000_000)
        detector.setPaused(true)
        detector.analyse(buffer, atNs: 223_000_000)
        XCTAssertEqual(collected.frames.count, 1, "a paused detector drops frames")
    }
}
