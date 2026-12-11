import Foundation

/// Two on-screen sticks, -1...+1 per axis, positive up and positive right.
public struct StickInput: Equatable, Sendable {
    public var leftX: Double; public var leftY: Double; public var rightX: Double; public var rightY: Double
    public var leftTouched: Bool; public var rightTouched: Bool
    public init(leftX: Double = 0, leftY: Double = 0, rightX: Double = 0, rightY: Double = 0,
                leftTouched: Bool = false, rightTouched: Bool = false) {
        self.leftX = leftX; self.leftY = leftY; self.rightX = rightX; self.rightY = rightY
        self.leftTouched = leftTouched; self.rightTouched = rightTouched
    }
    public static let centred = StickInput()
    public var anyTouched: Bool { leftTouched || rightTouched }
}

public struct StickSettings: Equatable, Sendable {
    public static let tiltRange: ClosedRange<Double> = 5...20
    public static let yawRange: ClosedRange<Double> = 30...150

    public var tiltMaxAppDeg: Double           // default 15, range 5...20
    public var yawMaxAppDps: Double            // default 90, range 30...150
    public static let throttleDeadband = 0.10, throttleExpo = 0.20, axisDeadband = 0.06, axisExpo = 0.30

    public init() { tiltMaxAppDeg = 15; yawMaxAppDps = 90 }

    public init(tiltMaxAppDeg: Double, yawMaxAppDps: Double) {
        self.tiltMaxAppDeg = tiltMaxAppDeg.clamped(to: Self.tiltRange)
        self.yawMaxAppDps = yawMaxAppDps.clamped(to: Self.yawRange)
    }

    /// Never above the manual limits of HELLO_ACK. The ranges above still apply, except that a drone limit below the
    /// bottom of a range wins, because the drone's limit is the one that cannot be exceeded.
    public func capped(by limits: DroneLimits) -> StickSettings {
        var s = self
        s.tiltMaxAppDeg = min(tiltMaxAppDeg.clamped(to: Self.tiltRange), limits.tiltMaxManualDeg)
        s.yawMaxAppDps = min(yawMaxAppDps.clamped(to: Self.yawRange), limits.yawRateMaxManualDps)
        return s
    }
}

/// The table of 4.6.
public enum StickShaping {
    /// sign(s) * max(0, (|s| - d) / (1 - d)). The input is first limited to -1...+1.
    public static func deadband(_ s: Double, _ d: Double) -> Double {
        guard s.isFinite, d < 1 else { return 0 }
        let a = min(1, abs(s))
        let v = max(0, (a - d) / (1 - d))
        return s < 0 ? -v : v
    }

    /// (1 - k) * s1 + k * s1^3
    public static func expo(_ s1: Double, _ k: Double) -> Double {
        (1 - k) * s1 + k * s1 * s1 * s1
    }

    /// Left vertical: throttle relative to hover. Left horizontal: yaw rate. Right horizontal: roll.
    /// Right vertical: pitch, negated, so stick up is nose down. PILOT_PRESENT when a finger is on either stick.
    public static func intent(_ input: StickInput, settings: StickSettings, source: SetpointSource,
                              nowNs: UInt64) -> ControlIntent {
        let thr = expo(deadband(input.leftY, StickSettings.throttleDeadband), StickSettings.throttleExpo)
        let yaw = expo(deadband(input.leftX, StickSettings.axisDeadband), StickSettings.axisExpo)
        let roll = expo(deadband(input.rightX, StickSettings.axisDeadband), StickSettings.axisExpo)
        let pitch = expo(deadband(input.rightY, StickSettings.axisDeadband), StickSettings.axisExpo)
        return ControlIntent(rollDeg: roll * settings.tiltMaxAppDeg, pitchDeg: -pitch * settings.tiltMaxAppDeg,
                             yawRateDps: yaw * settings.yawMaxAppDps, throttle: thr, source: source,
                             pilotPresent: input.anyTouched, producedAtNs: nowNs)
    }
}

extension Comparable {
    func clamped(to r: ClosedRange<Self>) -> Self { min(max(self, r.lowerBound), r.upperBound) }
}
