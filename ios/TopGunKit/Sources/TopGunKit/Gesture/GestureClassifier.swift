import Foundation

public struct ClassifierConfig: Equatable, Sendable {
    public var minPalmScale = 0.04             // image heights
    public var minJointConfidence = 0.5
    public var extendedRatio = 1.20            // |tip - wrist| / |PIP - wrist| at or above this: extended
    public var curledRatio = 1.00              // at or below this: curled. Between the two: unknown.
    public var thumbExtendedRatio = 0.70       // |thumbTip - indexMCP| / s at or above this: extended
    public var thumbCurledRatio = 0.45         // at or below this: curled
    public var palmSpreadRatio = 0.80          // OPEN_PALM: |indexTip - littleTip| / s at or above this
    public var victorySpreadRatio = 0.35       // VICTORY: |indexTip - middleTip| / s at or above this
    public var pointConeDeg = 30.0             // POINT: index direction within this angle of vertical
    public var thumbAxisRatio = 0.80           // THUMB: |d.x| >= 0.80 * |d|
    public init() {}
}

/// The class table of 6.7. An `unknown` finger never satisfies a rule, so "not extended" in the table means curled.
public enum GestureClassifier {
    /// The joints that any rule reads. A pose with one of them below the confidence floor is rejected.
    public static let neededJoints: [HandJoint] = [
        .wrist, .thumbCMC, .thumbTip, .indexMCP, .indexPIP, .indexTip, .middleMCP, .middlePIP, .middleTip,
        .ringPIP, .ringTip, .littlePIP, .littleTip,
    ]

    /// s = |middleMCP - wrist|
    public static func palmScale(_ h: HandPose) -> Double {
        h[.middleMCP].distance(to: h[.wrist])
    }

    /// nil: the pose is rejected (incomplete, palm too small, or a needed joint below the confidence floor).
    public static func fingers(_ h: HandPose, config: ClassifierConfig) -> FingerStates? {
        guard h.isComplete else { return nil }
        let s = palmScale(h)
        guard s.isFinite, s >= config.minPalmScale else { return nil }
        for j in neededJoints where !(h.confidence(j) >= config.minJointConfidence) { return nil }
        let wrist = h[.wrist]
        func finger(_ pip: HandJoint, _ tip: HandJoint) -> FingerState {
            let base = h[pip].distance(to: wrist)
            guard base > 0 else { return .unknown }
            let r = h[tip].distance(to: wrist) / base
            if r >= config.extendedRatio { return .extended }
            if r <= config.curledRatio { return .curled }
            return .unknown
        }
        let t = h[.thumbTip].distance(to: h[.indexMCP]) / s
        let thumb: FingerState = t >= config.thumbExtendedRatio ? .extended : (t <= config.thumbCurledRatio ? .curled : .unknown)
        return FingerStates(thumb: thumb, index: finger(.indexPIP, .indexTip), middle: finger(.middlePIP, .middleTip),
                            ring: finger(.ringPIP, .ringTip), little: finger(.littlePIP, .littleTip))
    }

    public static func classify(_ f: HandFrame, config: ClassifierConfig) -> GestureClass {
        guard f.hands.count == 1, let h = f.hands.first, let st = fingers(h, config: config) else { return .none }
        let s = palmScale(h)
        let ext = FingerState.extended, cur = FingerState.curled

        if st.thumb == ext && st.index == ext && st.middle == ext && st.ring == ext && st.little == ext {
            return h[.indexTip].distance(to: h[.littleTip]) >= config.palmSpreadRatio * s ? .openPalm : .none
        }
        if st.thumb == cur && st.index == cur && st.middle == cur && st.ring == cur && st.little == cur {
            return .fist
        }
        if st.thumb == cur && st.index == ext && st.middle == cur && st.ring == cur && st.little == cur {
            let v = h[.indexTip] - h[.indexMCP]
            let len = v.length
            guard len > 0 else { return .none }
            let cosCone = cos(config.pointConeDeg * Double.pi / 180)
            if -v.y / len >= cosCone { return .pointUp }
            if v.y / len >= cosCone { return .pointDown }
            return .none
        }
        if st.thumb == ext && st.index == cur && st.middle == cur && st.ring == cur && st.little == cur {
            let d = h[.thumbTip] - h[.thumbCMC]
            guard abs(d.x) >= config.thumbAxisRatio * d.length, d.x != 0 else { return .none }
            return d.x > 0 ? .thumbLeft : .thumbRight
        }
        if st.thumb == cur && st.index == ext && st.middle == ext && st.ring == cur && st.little == cur {
            return h[.indexTip].distance(to: h[.middleTip]) >= config.victorySpreadRatio * s ? .victory : .none
        }
        return .none
    }
}
