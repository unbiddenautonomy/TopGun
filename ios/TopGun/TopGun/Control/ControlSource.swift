import Foundation
import TopGunKit

/// One input path (6.5). Adding an input later: one ControlSource that calls a ControlCoordinator setter, plus one
/// priority row in ControlArbiter with its test.
protocol ControlSource: AnyObject, Sendable {
    var kind: SetpointSource { get }
    var isAvailable: Bool { get }              // hardware and permission are present
    func start()
    func stop()
}
