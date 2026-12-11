import XCTest
@testable import TopGunKit

final class CameraZoomTests: XCTestCase {
    private func assertRect(_ a: NormalizedRect, _ b: NormalizedRect, _ line: UInt = #line) {
        XCTAssertEqual(a.x, b.x, accuracy: 1e-12, line: line)
        XCTAssertEqual(a.y, b.y, accuracy: 1e-12, line: line)
        XCTAssertEqual(a.width, b.width, accuracy: 1e-12, line: line)
        XCTAssertEqual(a.height, b.height, accuracy: 1e-12, line: line)
    }

    func testFullFieldAndViewAreInverse() {
        let view = NormalizedRect(x: 0.6, y: 0.1, width: 0.2, height: 0.4)
        let full = view.fullField(zoom: 2)
        assertRect(full, NormalizedRect(x: 0.55, y: 0.3, width: 0.1, height: 0.2))
        assertRect(full.view(zoom: 2), view)
        assertRect(view.fullField(zoom: 1), view)
        assertRect(view.fullField(zoom: .nan), view)
        // The whole 2x view is the centre half of the field.
        assertRect(NormalizedRect(x: 0, y: 0, width: 1, height: 1).fullField(zoom: 2),
                   NormalizedRect(x: 0.25, y: 0.25, width: 0.5, height: 0.5))
    }

    func testZoomedFieldOfView() {
        XCTAssertEqual(ZoomGeometry.fov(62, zoom: 2), 33.44, accuracy: 0.01)
        XCTAssertEqual(ZoomGeometry.fov(48, zoom: 2), 25.10, accuracy: 0.01)
        XCTAssertEqual(ZoomGeometry.fov(62, zoom: 1), 62, accuracy: 1e-9)
        let fov = PlannerConfig().fov(zoom: 2)
        XCTAssertEqual(fov.hDeg, 33.44, accuracy: 0.01)
        XCTAssertEqual(fov.vDeg, 25.10, accuracy: 0.01)
    }

    func testRescaleOnASwitch() {
        // 1x to 2x: a centred box doubles; a box outside the centre half leaves the view.
        let centred = NormalizedRect(x: 0.45, y: 0.4, width: 0.1, height: 0.2)
        assertRect(ZoomGeometry.rescale(centred, from: 1, to: 2)!, NormalizedRect(x: 0.4, y: 0.3, width: 0.2, height: 0.4))
        XCTAssertNil(ZoomGeometry.rescale(NormalizedRect(x: 0.02, y: 0.4, width: 0.1, height: 0.2), from: 1, to: 2))
        // Partly out: clipped to the view.
        let edge = ZoomGeometry.rescale(NormalizedRect(x: 0.7, y: 0.4, width: 0.1, height: 0.2), from: 1, to: 2)!
        XCTAssertEqual(edge.maxX, 1, accuracy: 1e-12)
        XCTAssertEqual(edge.width, 0.1, accuracy: 1e-12)
        // 2x to 1x: always in view, half the size.
        assertRect(ZoomGeometry.rescale(NormalizedRect(x: 0, y: 0, width: 0.2, height: 0.2), from: 2, to: 1)!,
                   NormalizedRect(x: 0.25, y: 0.25, width: 0.1, height: 0.1))
        XCTAssertEqual(ZoomGeometry.viewY(fullFieldY: 0.6, zoom: 2), 0.7, accuracy: 1e-12)
    }

    func testTimelineAssignsFramesToTheirZoom() {
        var t = ZoomTimeline()
        XCTAssertEqual(t.zoom(atCaptureTsMs: 1234), 1)
        XCTAssertTrue(t.record(zoom: 2, fromCaptureTsMs: 5000))
        XCTAssertFalse(t.record(zoom: 2, fromCaptureTsMs: 5000), "a repeat of the event")
        XCTAssertEqual(t.zoom(atCaptureTsMs: 4999), 1, "captured before the switch")
        XCTAssertEqual(t.zoom(atCaptureTsMs: 5000), 2)
        XCTAssertEqual(t.zoom(atCaptureTsMs: 9000), 2)
        XCTAssertTrue(t.record(zoom: 1, fromCaptureTsMs: 8000))
        XCTAssertEqual(t.zoom(atCaptureTsMs: 7999), 2)
        XCTAssertEqual(t.zoom(atCaptureTsMs: 8000), 1)
        XCTAssertEqual(t.current, 1)
        t.reset()
        XCTAssertEqual(t.zoom(atCaptureTsMs: 6000), 1)
        XCTAssertTrue(t.switches.isEmpty)
    }

    func testTimelineAcrossTheClockWrapAndOutOfOrder() {
        var t = ZoomTimeline()
        t.record(zoom: 2, fromCaptureTsMs: UInt32.max - 100)
        t.record(zoom: 1, fromCaptureTsMs: 400)                  // after the wrap
        XCTAssertEqual(t.zoom(atCaptureTsMs: UInt32.max - 50), 2)
        XCTAssertEqual(t.zoom(atCaptureTsMs: 10), 2)
        XCTAssertEqual(t.zoom(atCaptureTsMs: 400), 1)
        // A late event for an older switch goes in its place.
        var u = ZoomTimeline()
        u.record(zoom: 1, fromCaptureTsMs: 9000)
        u.record(zoom: 2, fromCaptureTsMs: 3000)
        XCTAssertEqual(u.switches.map(\.fromCaptureTsMs), [3000, 9000])
        XCTAssertEqual(u.zoom(atCaptureTsMs: 5000), 2)
        XCTAssertEqual(u.zoom(atCaptureTsMs: 9500), 1)
    }

    func testTimelineKeepsTheZoomOfTrimmedSwitches() {
        var t = ZoomTimeline()
        for i in 0..<(ZoomTimeline.maxSwitches + 3) {
            t.record(zoom: i % 2 == 0 ? 2 : 1, fromCaptureTsMs: UInt32(1000 * (i + 1)))
        }
        XCTAssertEqual(t.switches.count, ZoomTimeline.maxSwitches)
        XCTAssertEqual(t.zoom(atCaptureTsMs: 0), t.baseZoom)
        XCTAssertEqual(t.zoom(atCaptureTsMs: 11_500), 2, "switch 11 (i = 10) is 2x")
    }

    // The planner sees the same target the same way at 1x and at 2x.
    private func obs(cx: Double, cy: Double, h: Double, zoom: Double, ts: Int) -> TrackObservation {
        let w = h * 0.5
        return TrackObservation(box: NormalizedRect(x: cx - w / 2, y: cy - h / 2, width: w, height: h), confidence: 0.9,
                                kind: .person, captureTsMs: UInt32(ts), frameAgeMs: 100,
                                producedAtNs: UInt64(ts) * 1_000_000, zoom: zoom)
    }

    private func step(_ o: TrackObservation, engageWith first: TrackObservation) -> PlannerOutput {
        var p = AssistPlanner()
        p.engage(first: first, nowNs: 0)
        return p.step(PlannerInputs(observation: o, hasAttitude25Hz: false, smoothedRttMs: 40, nowNs: o.producedAtNs))
    }

    func testPlannerIsTheSameAtBothZooms() {
        // A target right of centre and a little low: at 2x it sits twice as far from the centre and is twice as tall.
        let one = step(obs(cx: 0.625, cy: 0.55, h: 0.2, zoom: 1, ts: 50), engageWith: obs(cx: 0.5, cy: 0.5, h: 0.25, zoom: 1, ts: 0))
        let two = step(obs(cx: 0.75, cy: 0.6, h: 0.4, zoom: 2, ts: 50), engageWith: obs(cx: 0.5, cy: 0.5, h: 0.5, zoom: 2, ts: 0))
        XCTAssertEqual(one.hStar, two.hStar, accuracy: 1e-12, "hStar is a full-field height")
        XCTAssertEqual(one.debug.betaDeg, two.debug.betaDeg, accuracy: 1e-9)
        XCTAssertEqual(one.debug.ey, two.debug.ey, accuracy: 1e-9)
        XCTAssertEqual(one.debug.es, two.debug.es, accuracy: 1e-9)
        XCTAssertEqual(one.intent.yawRateDps, two.intent.yawRateDps, accuracy: 1e-9)
        // The bearing equals the one the zoomed field of view gives on view coordinates.
        let halfZoomed = PlannerConfig().fov(zoom: 2).hDeg * Double.pi / 360
        XCTAssertEqual(two.debug.betaDeg, atan(2 * 0.25 * tan(halfZoomed)) * 180 / Double.pi, accuracy: 1e-9)
    }

    func testTooCloseUsesTheViewEdgeAtTwoX() {
        // Full-field height 0.3 is not too close, but at 2x the box touches the view edge, where it is cut off.
        let cut = step(obs(cx: 0.86, cy: 0.5, h: 0.6, zoom: 2, ts: 50), engageWith: obs(cx: 0.5, cy: 0.5, h: 0.6, zoom: 2, ts: 0))
        XCTAssertTrue(cut.tooCloseActive)
        let clear = step(obs(cx: 0.5, cy: 0.5, h: 0.6, zoom: 2, ts: 50), engageWith: obs(cx: 0.5, cy: 0.5, h: 0.6, zoom: 2, ts: 0))
        XCTAssertFalse(clear.tooCloseActive)
    }
}
