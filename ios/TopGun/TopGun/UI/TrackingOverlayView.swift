import SwiftUI
import TopGunKit

/// The tracked box over the video (6.6, 6.8): green at confidence 0.5 or more, amber from 0.3 to 0.5, dashed red when
/// lost. In assisted flight: the cyStar line, the Relocate or Orbit arc, and TOO CLOSE.
///
/// Touches belong to the sticks while flying, so the overlay takes touches only in select mode, which the Target
/// button of the assist panel turns on: a tap picks the object under the finger, a drag draws a box, and a long press
/// clears the target. Tap mapping uses `VideoLayerView.videoRect`; a point outside the picture is ignored.
struct TrackingOverlayView: View {
    static let tapSlop: CGFloat = 10, longPressS = 0.6, minBox = 0.02

    @Binding var selecting: Bool
    @EnvironmentObject private var session: FlightSession
    @EnvironmentObject private var geometry: VideoGeometry
    @State private var dragStart: (point: CGPoint, time: Date)?
    @State private var dragRect: CGRect?

    var body: some View {
        let rect = geometry.videoRect
        ZStack {
            if selecting {
                Color.black.opacity(0.15).contentShape(Rectangle())
                Text("Tap the target, or drag a box around it. Long press clears it.")
                    .font(.callout).foregroundStyle(.white)
                    .padding(8).background(.black.opacity(0.6), in: Capsule())
                    .position(x: rect.midX, y: rect.minY + 70)
            }
            trackedBox(in: rect)
            if session.assistPhase.isActive, let out = session.plannerOutput { assistMarks(out, in: rect) }
            if let r = dragRect {
                Rectangle().stroke(Color.white, style: StrokeStyle(lineWidth: 2, dash: [6, 4]))
                    .frame(width: r.width, height: r.height).position(x: r.midX, y: r.midY)
            }
        }
        .allowsHitTesting(selecting)
        .gesture(DragGesture(minimumDistance: 0)
            .onChanged { v in
                if dragStart == nil { dragStart = (v.startLocation, v.time) }
                if hypot(v.translation.width, v.translation.height) >= Self.tapSlop {
                    dragRect = CGRect(x: min(v.startLocation.x, v.location.x), y: min(v.startLocation.y, v.location.y),
                                      width: abs(v.translation.width), height: abs(v.translation.height))
                }
            }
            .onEnded { v in
                defer { dragStart = nil; dragRect = nil }
                let held = v.time.timeIntervalSince(dragStart?.time ?? v.time)
                if hypot(v.translation.width, v.translation.height) < Self.tapSlop {
                    if held >= Self.longPressS {
                        session.clearTarget()
                    } else if let p = Self.normalise(v.location, in: rect) {
                        session.selectTarget(atX: p.x, y: p.y)
                    } else {
                        return                                       // outside the picture: stay in select mode
                    }
                } else if let box = Self.normaliseBox(from: v.startLocation, to: v.location, in: rect) {
                    session.selectTarget(box: box)
                } else {
                    return
                }
                selecting = false
            })
    }

    @ViewBuilder private func trackedBox(in rect: CGRect) -> some View {
        switch session.trackerState {
        case .tracking(let o):
            let r = Self.screenRect(o.box, in: rect)
            let colour: Color = o.confidence >= 0.5 ? .green : (o.confidence >= 0.3 ? .yellow : .red)
            Rectangle().stroke(colour, lineWidth: 3)
                .frame(width: r.width, height: r.height).position(x: r.midX, y: r.midY)
            Text(String(format: "%@ %.2f", o.kind == .person ? "Person" : "Object", o.confidence))
                .font(.caption2.monospacedDigit()).foregroundStyle(colour)
                .padding(3).background(.black.opacity(0.5))
                .position(x: r.midX, y: max(rect.minY + 10, r.minY - 12))
        case .lost(let last):
            let r = Self.screenRect(last, in: rect)
            Rectangle().stroke(Color.red, style: StrokeStyle(lineWidth: 3, dash: [8, 6]))
                .frame(width: r.width, height: r.height).position(x: r.midX, y: r.midY)
            Text("Lost").font(.caption2).foregroundStyle(.red)
                .position(x: r.midX, y: max(rect.minY + 10, r.minY - 12))
        case .seeding:
            ProgressView().tint(.white).position(x: rect.midX, y: rect.midY)
        case .idle:
            EmptyView()
        }
    }

    @ViewBuilder private func assistMarks(_ out: PlannerOutput, in rect: CGRect) -> some View {
        // cyStar: where the planner holds the target's centre, vertically. A full-field height, so at 2x it is moved
        // into the zoomed view (I-25).
        let y = rect.minY + CGFloat(ZoomGeometry.viewY(fullFieldY: out.cyStar, zoom: session.cameraZoom)) * rect.height
        Path { p in
            p.move(to: CGPoint(x: rect.minX, y: y))
            p.addLine(to: CGPoint(x: rect.maxX, y: y))
        }
        .stroke(Color.cyan.opacity(0.7), style: StrokeStyle(lineWidth: 1.5, dash: [10, 6]))
        if out.submode == .relocate || out.submode == .orbit {
            let r: CGFloat = 46
            let sweep = min(360, abs(out.arcDeg))
            Path { p in
                p.addArc(center: CGPoint(x: rect.midX, y: rect.maxY - 70), radius: r, startAngle: .degrees(-90),
                         endAngle: .degrees(-90 + (out.arcDeg >= 0 ? sweep : -sweep)), clockwise: out.arcDeg < 0)
            }
            .stroke(Color.cyan, style: StrokeStyle(lineWidth: 4, lineCap: .round))
            Text(String(format: "%@ %.0f°", out.submode == .orbit ? "Orbit" : "Relocate", out.arcDeg))
                .font(.caption.monospacedDigit()).foregroundStyle(.cyan)
                .position(x: rect.midX, y: rect.maxY - 70)
        }
        if out.tooCloseActive {
            Text("TOO CLOSE").font(.title3.weight(.heavy)).foregroundStyle(.red)
                .padding(6).background(.black.opacity(0.6), in: Capsule())
                .position(x: rect.midX, y: rect.minY + 110)
        }
    }

    // MARK: Mapping

    static func screenRect(_ b: NormalizedRect, in rect: CGRect) -> CGRect {
        CGRect(x: rect.minX + CGFloat(b.x) * rect.width, y: rect.minY + CGFloat(b.y) * rect.height,
               width: CGFloat(b.width) * rect.width, height: CGFloat(b.height) * rect.height)
    }

    /// x = (tap.x - rect.minX) / rect.width, y = (tap.y - rect.minY) / rect.height. Outside 0 to 1: nil.
    static func normalise(_ p: CGPoint, in rect: CGRect) -> (x: Double, y: Double)? {
        guard rect.width > 0, rect.height > 0 else { return nil }
        let x = Double((p.x - rect.minX) / rect.width), y = Double((p.y - rect.minY) / rect.height)
        guard (0...1).contains(x), (0...1).contains(y) else { return nil }
        return (x, y)
    }

    /// The dragged box, clipped to the picture. Too small: nil.
    static func normaliseBox(from a: CGPoint, to b: CGPoint, in rect: CGRect) -> NormalizedRect? {
        guard rect.width > 0, rect.height > 0 else { return nil }
        let x0 = Double((min(a.x, b.x) - rect.minX) / rect.width), y0 = Double((min(a.y, b.y) - rect.minY) / rect.height)
        let x1 = Double((max(a.x, b.x) - rect.minX) / rect.width), y1 = Double((max(a.y, b.y) - rect.minY) / rect.height)
        let box = NormalizedRect(x: x0, y: y0, width: x1 - x0, height: y1 - y0).clampedToUnit()
        return box.width >= minBox && box.height >= minBox ? box : nil
    }
}
