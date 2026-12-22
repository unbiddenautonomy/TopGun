import Foundation
import Network
import TopGunKit

/// Where the app sends control and video traffic. Release builds always use the drone's access point address. Debug
/// builds honour `-TGDroneHost <IPv4>` (7.2): the app then talks to a mock drone on any Wi-Fi network, and the
/// gateway check below is skipped because that network's gateway is a router, not the drone.
enum DroneEndpoint {
    #if DEBUG
    static let debugHost = DroneHost.debugOverride(arguments: ProcessInfo.processInfo.arguments)
    #else
    static let debugHost: String? = nil
    #endif
    static let host = debugHost ?? TGLP.droneAddress
    static var checksGateway: Bool { debugHost == nil }
}

struct WiFiPathState: Equatable, Sendable {
    var wifiSatisfied: Bool            // NWPath.status == .satisfied on a Wi-Fi interface
    var droneGatewayPresent: Bool      // NWPath.gateways contains 192.168.4.1, or a debug drone host is set
    var generation: Int                // +1 on every path update

    var isGood: Bool { wifiSatisfied && droneGatewayPresent }
}

/// NWPathMonitor restricted to Wi-Fi. Callbacks arrive on the queue given at init, which is `tg.link`.
final class WiFiMonitor: @unchecked Sendable {
    private let queue: DispatchSerialQueue
    private var monitor: NWPathMonitor?        // touched only on `queue`
    private var generation = 0

    init(queue: DispatchSerialQueue) { self.queue = queue }

    func start(onChange: @escaping @Sendable (WiFiPathState) -> Void) {
        queue.async { [self] in
            monitor?.cancel()
            let m = NWPathMonitor(requiredInterfaceType: .wifi)
            m.pathUpdateHandler = { [weak self] path in
                guard let self else { return }
                self.generation += 1
                let gateway = !DroneEndpoint.checksGateway || path.gateways.contains { endpoint in
                    if case .hostPort(let host, _) = endpoint { return "\(host)" == TGLP.droneAddress }
                    return false
                }
                onChange(WiFiPathState(wifiSatisfied: path.status == .satisfied, droneGatewayPresent: gateway,
                                       generation: self.generation))
            }
            monitor = m
            m.start(queue: queue)
        }
    }

    func stop() {
        queue.async { [self] in
            monitor?.cancel()
            monitor = nil
        }
    }
}
