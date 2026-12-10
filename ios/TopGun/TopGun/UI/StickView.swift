import SwiftUI
import TopGunKit

/// One Mode 2 stick (4.6, 6.8). The stick centres where the thumb lands inside its half of the screen and has 60 pt
/// of travel. Left: throttle around hover (y) and yaw (x). Right: pitch (y) and roll (x). Lifting the finger sends
/// 0, 0, false.
struct StickView: View {
    enum Side { case left, right }
    static let travel: CGFloat = 60

    let side: Side
    @EnvironmentObject private var touch: TouchStickSource
    @State private var origin: CGPoint?
    @State private var knob: CGSize = .zero

    var body: some View {
        GeometryReader { proxy in
            ZStack {
                Color.clear.contentShape(Rectangle())
                let centre = origin ?? CGPoint(x: proxy.size.width / 2, y: proxy.size.height * 0.68)
                Circle()
                    .stroke(Color.white.opacity(origin == nil ? 0.18 : 0.45), lineWidth: 2)
                    .frame(width: Self.travel * 2, height: Self.travel * 2)
                    .position(centre)
                Circle()
                    .fill(Color.white.opacity(origin == nil ? 0.15 : 0.55))
                    .frame(width: 44, height: 44)
                    .position(x: centre.x + knob.width, y: centre.y + knob.height)
                if side == .left && touch.leftFullyDown {
                    Text("Throttle down").font(.caption2).foregroundStyle(.white.opacity(0.8))
                        .position(x: centre.x, y: centre.y + Self.travel + 16)
                }
            }
            .gesture(DragGesture(minimumDistance: 0, coordinateSpace: .local)
                .onChanged { value in
                    let o = origin ?? value.startLocation
                    if origin == nil { origin = o }
                    let v = Self.normalised(dx: value.location.x - o.x, dy: value.location.y - o.y)
                    knob = CGSize(width: v.x * Self.travel, height: -v.y * Self.travel)
                    send(x: v.x, y: v.y, touched: true)
                }
                .onEnded { _ in
                    origin = nil
                    knob = .zero
                    send(x: 0, y: 0, touched: false)
                })
        }
        .accessibilityLabel(side == .left ? "Left stick: throttle and yaw" : "Right stick: pitch and roll")
    }

    /// Screen offset to stick axes: each axis -1...+1, up and right positive.
    static func normalised(dx: CGFloat, dy: CGFloat) -> (x: Double, y: Double) {
        let x = Double(dx / travel), y = Double(-dy / travel)
        return (min(max(x, -1), 1), min(max(y, -1), 1))
    }

    private func send(x: Double, y: Double, touched: Bool) {
        switch side {
        case .left: touch.leftChanged(x: x, y: y, touched: touched)
        case .right: touch.rightChanged(x: x, y: y, touched: touched)
        }
    }
}
