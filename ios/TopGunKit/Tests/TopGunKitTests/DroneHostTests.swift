import XCTest
@testable import TopGunKit

final class DroneHostTests: XCTestCase {
    func testOverrideIsReadFromTheArguments() {
        XCTAssertEqual(DroneHost.debugOverride(arguments: ["TopGun", "-TGDroneHost", "192.168.1.20"]), "192.168.1.20")
        XCTAssertEqual(DroneHost.debugOverride(arguments: ["TopGun", "-TGDroneHost", "10.0.0.2", "-TGDroneHost",
                                                         "10.0.0.3"]), "10.0.0.3")
    }

    func testNoOverrideWithoutAUsableValue() {
        XCTAssertNil(DroneHost.debugOverride(arguments: ["TopGun"]))
        XCTAssertNil(DroneHost.debugOverride(arguments: ["TopGun", "-TGDroneHost"]))
        XCTAssertNil(DroneHost.debugOverride(arguments: ["TopGun", "-TGDroneHost", "mock.local"]))
        XCTAssertNil(DroneHost.debugOverride(arguments: ["TopGun", "-TGDroneHost", "192.168.1"]))
    }

    func testIPv4Check() {
        XCTAssertTrue(DroneHost.isIPv4("192.168.4.1"))
        XCTAssertTrue(DroneHost.isIPv4("0.0.0.0"))
        XCTAssertTrue(DroneHost.isIPv4("255.255.255.255"))
        XCTAssertFalse(DroneHost.isIPv4("256.1.1.1"))
        XCTAssertFalse(DroneHost.isIPv4("01.2.3.4"))
        XCTAssertFalse(DroneHost.isIPv4("1.2.3.4.5"))
        XCTAssertFalse(DroneHost.isIPv4("1..3.4"))
        XCTAssertFalse(DroneHost.isIPv4("1.2.3.-4"))
        XCTAssertFalse(DroneHost.isIPv4("１.2.3.4"))
    }
}
