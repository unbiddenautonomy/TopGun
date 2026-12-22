import Foundation

/// The address the app talks to. The default is the drone's own access point (0.2). Debug builds accept the launch
/// argument `-TGDroneHost <IPv4>` (7.2), which points the app at `mock_drone.py` on an ordinary Wi-Fi network and
/// skips the gateway check of `WiFiMonitor`.
public enum DroneHost {
    public static let argument = "-TGDroneHost"

    /// The value after `-TGDroneHost` in the process arguments. nil when the argument is absent, has no value, or the
    /// value is not a dotted-quad IPv4 address. A later occurrence wins, as with UserDefaults' argument domain.
    public static func debugOverride(arguments: [String]) -> String? {
        var found: String?
        var i = arguments.startIndex
        while i < arguments.endIndex {
            if arguments[i] == argument {
                let next = arguments.index(after: i)
                found = next < arguments.endIndex ? arguments[next] : nil
                i = next
            } else {
                i = arguments.index(after: i)
            }
        }
        guard let value = found?.trimmingCharacters(in: .whitespaces), isIPv4(value) else { return nil }
        return value
    }

    /// Four decimal parts of 0 to 255, no leading zeros, nothing else.
    public static func isIPv4(_ s: String) -> Bool {
        let parts = s.split(separator: ".", omittingEmptySubsequences: false)
        guard parts.count == 4 else { return false }
        for p in parts {
            guard !p.isEmpty, p.count <= 3, p.allSatisfy({ $0 >= "0" && $0 <= "9" }) else { return false }
            if p.count > 1 && p.first == "0" { return false }
            guard let v = Int(p), v <= 255 else { return false }
        }
        return true
    }
}
