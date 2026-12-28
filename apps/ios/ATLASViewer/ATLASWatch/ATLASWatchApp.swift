import SwiftUI

@main
struct ATLASWatchApp: App {
    @Environment(\.scenePhase) private var scenePhase
    @StateObject private var receiver = WatchGuideReceiver()

    var body: some Scene {
        WindowGroup {
            WatchGuideView(receiver: receiver)
                .onChange(of: scenePhase, initial: true) { _, phase in
                    receiver.setActive(phase == .active)
                }
        }
    }
}
