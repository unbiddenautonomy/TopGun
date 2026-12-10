import Foundation

/// Unit: image heights. Origin top-left, y down. x is the Vision x multiplied by width / height, so distances are isotropic.
public struct Point2: Equatable, Sendable {
    public var x: Double; public var y: Double
    public init(x: Double, y: Double) { self.x = x; self.y = y }

    public static func - (a: Point2, b: Point2) -> Point2 { Point2(x: a.x - b.x, y: a.y - b.y) }
    public var length: Double { (x * x + y * y).squareRoot() }
    public func distance(to p: Point2) -> Double { (self - p).length }
}

public enum HandJoint: Int, CaseIterable, Sendable {
    case wrist = 0, thumbCMC, thumbMP, thumbIP, thumbTip, indexMCP, indexPIP, indexDIP, indexTip,
         middleMCP, middlePIP, middleDIP, middleTip, ringMCP, ringPIP, ringDIP, ringTip,
         littleMCP, littlePIP, littleDIP, littleTip
}

public enum Chirality: Sendable { case left, right, unknown }
public enum GestureCamera: Sendable { case front, droneFeed }

public struct HandPose: Equatable, Sendable {
    public var points: [Point2]                // 21 entries, indexed by HandJoint.rawValue
    public var confidences: [Double]           // 21 entries, 0...1
    public var chirality: Chirality

    public init(points: [Point2], confidences: [Double], chirality: Chirality = .unknown) {
        self.points = points; self.confidences = confidences; self.chirality = chirality
    }

    /// A missing entry reads as the origin. The classifier rejects poses without 21 entries before reading any.
    public subscript(_ j: HandJoint) -> Point2 {
        j.rawValue < points.count ? points[j.rawValue] : Point2(x: 0, y: 0)
    }

    /// A missing entry reads as 0.
    public func confidence(_ j: HandJoint) -> Double {
        j.rawValue < confidences.count ? confidences[j.rawValue] : 0
    }

    public var isComplete: Bool {
        points.count == HandJoint.allCases.count && confidences.count == HandJoint.allCases.count
    }
}

/// One analysed camera frame.
public struct HandFrame: Equatable, Sendable {
    public var hands: [HandPose]               // 0, 1, or 2
    public var camera: GestureCamera
    public var atNs: UInt64
    public init(hands: [HandPose], camera: GestureCamera, atNs: UInt64) {
        self.hands = hands; self.camera = camera; self.atNs = atNs
    }
}

public enum GestureClass: UInt8, CaseIterable, Sendable {
    case none = 0, openPalm, fist, pointUp, pointDown, thumbLeft, thumbRight, victory
}

public enum FingerState: Sendable { case extended, curled, unknown }

public struct FingerStates: Equatable, Sendable {
    public var thumb: FingerState, index: FingerState, middle: FingerState, ring: FingerState, little: FingerState
    public init(thumb: FingerState, index: FingerState, middle: FingerState, ring: FingerState, little: FingerState) {
        self.thumb = thumb; self.index = index; self.middle = middle; self.ring = ring; self.little = little
    }
}
