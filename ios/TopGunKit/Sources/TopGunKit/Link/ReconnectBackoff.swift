import Foundation

/// 250, 500, 1000, then 2000 ms forever (6.3).
public struct ReconnectBackoff: Sendable {
    private static let steps = [250, 500, 1000, 2000]
    private var index = 0

    public init() {}

    public mutating func nextDelayMs() -> Int {
        let d = ReconnectBackoff.steps[min(index, ReconnectBackoff.steps.count - 1)]
        index += 1
        return d
    }

    public mutating func reset() { index = 0 }
}
