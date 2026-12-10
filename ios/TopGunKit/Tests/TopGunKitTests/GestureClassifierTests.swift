import XCTest
@testable import TopGunKit

/// A synthetic right hand facing the camera, palm scale 0.10 image heights. Each finger is either straight up
/// (extended) or folded back over the palm (curled). `rotated` turns the whole hand 180 degrees about the wrist.
private func hand(thumb: FingerState = .curled, index: FingerState = .curled, middle: FingerState = .curled,
                  ring: FingerState = .curled, little: FingerState = .curled, thumbDir: (Double, Double) = (-0.09, -0.07),
                  rotated: Bool = false, scale: Double = 1, fingersTogether: Bool = false,
                  confidence: Double = 0.9) -> HandPose {
    let w = Point2(x: 0.5, y: 0.8)
    var p = [Point2](repeating: w, count: 21)
    func set(_ j: HandJoint, _ x: Double, _ y: Double) { p[j.rawValue] = Point2(x: x, y: y) }

    let cmc = Point2(x: 0.45, y: 0.77)
    let tip = thumb == .extended ? Point2(x: cmc.x + thumbDir.0, y: cmc.y + thumbDir.1) : Point2(x: 0.47, y: 0.72)
    set(.thumbCMC, cmc.x, cmc.y)
    set(.thumbMP, (2 * cmc.x + tip.x) / 3, (2 * cmc.y + tip.y) / 3)
    set(.thumbIP, (cmc.x + 2 * tip.x) / 3, (cmc.y + 2 * tip.y) / 3)
    set(.thumbTip, tip.x, tip.y)

    let fingers: [(HandJoint, HandJoint, HandJoint, HandJoint, Double, Double, FingerState, Double)] = [
        (.indexMCP, .indexPIP, .indexDIP, .indexTip, 0.46, 0.70, index, fingersTogether ? 0.02 : -0.02),
        (.middleMCP, .middlePIP, .middleDIP, .middleTip, 0.50, 0.70, middle, 0.0),
        (.ringMCP, .ringPIP, .ringDIP, .ringTip, 0.54, 0.705, ring, 0.01),
        (.littleMCP, .littlePIP, .littleDIP, .littleTip, 0.58, 0.715, little, 0.02),
    ]
    for (mcp, pip, dip, tipJ, x, y, state, dx) in fingers {
        set(mcp, x, y)
        if state == .extended {
            set(pip, x + dx * 0.45, y - 0.04); set(dip, x + dx * 0.7, y - 0.065); set(tipJ, x + dx, y - 0.09)
        } else {
            set(pip, x, y - 0.03); set(dip, x, y - 0.01); set(tipJ, x, y + 0.01)
        }
    }
    if rotated { p = p.map { Point2(x: 2 * w.x - $0.x, y: 2 * w.y - $0.y) } }
    p = p.map { Point2(x: w.x + ($0.x - w.x) * scale, y: w.y + ($0.y - w.y) * scale) }
    return HandPose(points: p, confidences: [Double](repeating: confidence, count: 21), chirality: .right)
}

private func frame(_ hands: [HandPose]) -> HandFrame { HandFrame(hands: hands, camera: .front, atNs: 0) }

final class GestureClassifierTests: XCTestCase {
    private let cfg = ClassifierConfig()
    private func classify(_ h: HandPose) -> GestureClass { GestureClassifier.classify(frame([h]), config: cfg) }

    func testPalmScale() {
        XCTAssertEqual(GestureClassifier.palmScale(hand()), 0.10, accuracy: 1e-9)
    }

    func testEveryClass() {
        XCTAssertEqual(classify(hand(thumb: .extended, index: .extended, middle: .extended, ring: .extended, little: .extended)),
                       .openPalm)
        XCTAssertEqual(classify(hand()), .fist)
        XCTAssertEqual(classify(hand(index: .extended)), .pointUp)
        XCTAssertEqual(classify(hand(index: .extended, rotated: true)), .pointDown)
        XCTAssertEqual(classify(hand(thumb: .extended, thumbDir: (0.10, -0.01))), .thumbLeft, "image right is the pilot's left")
        XCTAssertEqual(classify(hand(thumb: .extended, thumbDir: (-0.10, -0.01))), .thumbRight)
        XCTAssertEqual(classify(hand(index: .extended, middle: .extended)), .victory)
    }

    func testFingerStates() {
        let f = GestureClassifier.fingers(hand(index: .extended), config: cfg)
        XCTAssertEqual(f, FingerStates(thumb: .curled, index: .extended, middle: .curled, ring: .curled, little: .curled))
    }

    func testExtraConditions() {
        XCTAssertEqual(classify(hand(index: .extended, middle: .extended, fingersTogether: true)), GestureClass.none,
                       "victory needs the two fingers spread")
        XCTAssertEqual(classify(hand(thumb: .extended, thumbDir: (0.08, -0.10))), GestureClass.none,
                       "a thumb off the horizontal axis is not a thumb gesture")
    }

    func testUnknownFingerNeverMatches() {
        let h = hand(thumb: .extended, thumbDir: (0.07, -0.07))       // thumb ratio 0.6: between the thresholds
        XCTAssertEqual(GestureClassifier.fingers(h, config: cfg)?.thumb, .unknown)
        XCTAssertEqual(classify(h), GestureClass.none)
    }

    func testRejections() {
        XCTAssertEqual(classify(hand(thumb: .extended, index: .extended, middle: .extended, ring: .extended,
                                     little: .extended, scale: 0.3)), GestureClass.none, "palm too small")
        XCTAssertNil(GestureClassifier.fingers(hand(confidence: 0.49), config: cfg), "joint confidence")
        XCTAssertEqual(GestureClassifier.classify(frame([]), config: cfg), GestureClass.none)
        XCTAssertEqual(GestureClassifier.classify(frame([hand(), hand()]), config: cfg), GestureClass.none, "two hands veto")
        var broken = hand()
        broken.points.removeLast()
        XCTAssertNil(GestureClassifier.fingers(broken, config: cfg))
    }
}
