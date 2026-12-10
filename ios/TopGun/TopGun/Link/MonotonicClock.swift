import Foundation

/// The one clock of the app (6.3). `uptimeNanoseconds` stops while the phone sleeps; every session start resets the
/// estimators, so a sleep never leaves a stale clock offset.
enum MonotonicClock {
    static func nowNs() -> UInt64 { DispatchTime.now().uptimeNanoseconds }

    /// The header `timestamp_ms` of every message the app sends.
    static func wireMs(_ ns: UInt64) -> UInt32 { UInt32(truncatingIfNeeded: ns / 1_000_000) }
}
