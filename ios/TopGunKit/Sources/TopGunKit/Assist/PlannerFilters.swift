import Foundation

/// First-order low-pass: y += (x - y) * dt / (dt + 1 / (2 * pi * fc)). The first step after init takes the input as is.
public struct LowPass1: Sendable {
    private let tau: Double
    private var y = 0.0
    private var primed = false

    public init(cutoffHz: Double) { tau = cutoffHz > 0 ? 1 / (2 * Double.pi * cutoffHz) : 0 }

    /// A lag with the given time constant, in seconds.
    public init(timeConstantS: Double) { tau = max(0, timeConstantS) }

    public mutating func step(_ x: Double, dt: Double) -> Double {
        guard primed else { reset(to: x); return y }
        let d = max(0, dt)
        y += d + tau > 0 ? (x - y) * d / (d + tau) : (x - y)
        return y
    }

    public mutating func reset(to x: Double) { y = x; primed = true }

    public var value: Double { y }
    public var isPrimed: Bool { primed }
}

/// Difference of the filtered input over dt, then a low-pass that starts at 0. The first step returns 0.
public struct FilteredDerivative: Sendable {
    private var lp: LowPass1
    private var previous: Double?

    public init(cutoffHz: Double) {
        lp = LowPass1(cutoffHz: cutoffHz)
        lp.reset(to: 0)
    }

    public mutating func step(_ filtered: Double, dt: Double) -> Double {
        defer { previous = filtered }
        guard let previous, dt > 0 else { return lp.value }
        return lp.step((filtered - previous) / dt, dt: dt)
    }

    public mutating func reset() {
        previous = nil
        lp.reset(to: 0)
    }

    public var value: Double { lp.value }
}

/// Moves toward a target by at most ratePerSecond * dt per step. Starts at 0.
public struct RateLimiter: Sendable {
    private let rate: Double
    private var y = 0.0

    public init(ratePerSecond: Double) { rate = abs(ratePerSecond) }

    public mutating func step(toward target: Double, dt: Double) -> Double {
        let maxStep = rate * max(0, dt)
        y += min(max(target - y, -maxStep), maxStep)
        return y
    }

    public mutating func reset(to x: Double) { y = x }

    public var value: Double { y }
}

/// sign(x) * max(0, |x| - d)
public func deadband(_ x: Double, _ d: Double) -> Double {
    let v = max(0, abs(x) - d)
    return x < 0 ? -v : v
}
