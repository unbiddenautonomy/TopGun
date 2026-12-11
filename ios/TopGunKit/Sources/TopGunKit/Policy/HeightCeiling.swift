import Foundation

/// Height against the self-imposed 30 m ceiling of 0.4 (option I-7). The drone reports height above the arming point
/// only when the flight controller sends barometer frames, so without them there is nothing to judge and the band
/// is nil.
public enum HeightBand: Equatable, Sendable {
    case normal     // below nearM
    case near       // from nearM up to the ceiling
    case above      // at or above the ceiling
}

/// Turns each telemetry altitude into a band, with hysteresis so a barometer that wanders by about a metre in a
/// ducted frame (I-7) does not make the HUD flicker at a boundary.
public struct HeightCeilingMonitor: Sendable {
    public static let ceilingM = 30.0
    public static let nearM = 25.0
    public static let hysteresisM = 1.0

    public private(set) var band: HeightBand?

    public init() {}

    /// Feed the altitude of every telemetry sample. nil means no barometer data and clears the band.
    @discardableResult
    public mutating func update(altitudeM: Double?) -> HeightBand? {
        guard let h = altitudeM, h.isFinite else {
            band = nil
            return nil
        }
        switch band {
        case .above? where h >= Self.ceilingM - Self.hysteresisM:
            band = .above
        case .near? where h >= Self.nearM - Self.hysteresisM && h < Self.ceilingM:
            band = .near
        default:
            band = h >= Self.ceilingM ? .above : (h >= Self.nearM ? .near : .normal)
        }
        return band
    }
}
