import SwiftUI
import TopGunKit

/// @main, scene phase handling (6.8). The app never flies from the background (1.3.2): leaving the foreground while
/// airborne sends LAND through the degrade policy.
@main struct TopGunApp: App {
    @StateObject private var session: FlightSession
    @Environment(\.scenePhase) private var scenePhase
    private let env: AppEnvironment

    init() {
        let env = AppEnvironment()
        self.env = env
        _session = StateObject(wrappedValue: env.session)
    }

    var body: some Scene {
        WindowGroup {
            HUDView()
                .environmentObject(session)
                .environmentObject(env.touch)
                .environmentObject(env.sdCard)
                .environmentObject(env.geometry)
                .statusBarHidden(true)
                .persistentSystemOverlays(.hidden)
                .preferredColorScheme(.dark)
                .task { await session.start() }
        }
        .onChange(of: scenePhase) { _, phase in
            switch phase {
            case .active: session.scenePhaseChanged(.active)
            case .inactive: session.scenePhaseChanged(.inactive)
            case .background: session.scenePhaseChanged(.background)
            @unknown default: session.scenePhaseChanged(.inactive)
            }
        }
    }
}
