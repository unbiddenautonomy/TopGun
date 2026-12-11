import XCTest
@testable import TopGunKit

final class HeightCeilingTests: XCTestCase {
    func testNoBarometerMeansNoBand() {
        var m = HeightCeilingMonitor()
        XCTAssertNil(m.update(altitudeM: nil))
        XCTAssertEqual(m.update(altitudeM: 3), .normal)
        XCTAssertNil(m.update(altitudeM: nil))
        XCTAssertNil(m.update(altitudeM: .nan))
    }

    func testBandsGoingUp() {
        var m = HeightCeilingMonitor()
        XCTAssertEqual(m.update(altitudeM: -1.2), .normal)      // below the arming point is fine
        XCTAssertEqual(m.update(altitudeM: 24.9), .normal)
        XCTAssertEqual(m.update(altitudeM: 25.0), .near)
        XCTAssertEqual(m.update(altitudeM: 29.9), .near)
        XCTAssertEqual(m.update(altitudeM: 30.0), .above)
        XCTAssertEqual(m.update(altitudeM: 80), .above)
    }

    func testHysteresisGoingDown() {
        var m = HeightCeilingMonitor()
        m.update(altitudeM: 30.5)
        XCTAssertEqual(m.update(altitudeM: 29.2), .above)       // within 1 m of the ceiling: still above
        XCTAssertEqual(m.update(altitudeM: 28.9), .near)
        XCTAssertEqual(m.update(altitudeM: 24.2), .near)        // within 1 m of the near line: still near
        XCTAssertEqual(m.update(altitudeM: 23.9), .normal)
        XCTAssertEqual(m.update(altitudeM: 24.5), .normal)      // going up again needs the full 25 m
    }

    func testJumpStraightAcrossBands() {
        var m = HeightCeilingMonitor()
        XCTAssertEqual(m.update(altitudeM: 31), .above)
        XCTAssertEqual(m.update(altitudeM: 2), .normal)
        XCTAssertEqual(m.update(altitudeM: 26), .near)
        XCTAssertEqual(m.update(altitudeM: 30), .above)
    }
}
