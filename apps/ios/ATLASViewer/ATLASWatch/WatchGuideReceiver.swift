import Combine
import Foundation
import WatchConnectivity
import WatchKit

@MainActor
final class WatchGuideReceiver: NSObject, ObservableObject, WCSessionDelegate {
    @Published private(set) var isReachable = false
    @Published private(set) var snapshot: WatchGuideSnapshot?

    private var feed = WatchGuideFeed()
    private var isActive = false
    private var baselineRequest: UUID?
    private let session: WCSession?

    override init() {
        session = WCSession.isSupported() ? .default : nil
        super.init()
        session?.delegate = self
        session?.activate()
    }

    func setActive(_ active: Bool) {
        guard active != isActive else { return }
        isActive = active
        if active {
            updateLink(refresh: true)
        } else {
            baselineRequest = nil
            feed.endLiveUpdates()
        }
    }

    private func updateLink(refresh: Bool = false) {
        guard let session, session.activationState == .activated, session.isReachable else {
            isReachable = false
            snapshot = nil
            baselineRequest = nil
            feed.endLiveUpdates()
            return
        }

        let justConnected = !isReachable
        isReachable = true
        guard isActive, justConnected || refresh else { return }
        if let cached = WatchGuideSnapshot(payload: session.receivedApplicationContext) {
            receive(cached, interactive: false)
        }
        let requestID = UUID()
        baselineRequest = requestID
        session.sendMessage(["requestGuide": true], replyHandler: { [weak self] reply in
            guard let update = WatchGuideSnapshot(payload: reply) else { return }
            Task { @MainActor in self?.acceptBaseline(update, requestID: requestID) }
        }, errorHandler: { [weak self] _ in
            Task { @MainActor in self?.updateLink() }
        })
    }

    private func acceptBaseline(_ update: WatchGuideSnapshot, requestID: UUID) {
        guard baselineRequest == requestID, isActive, isReachable, session?.isReachable == true else { return }
        baselineRequest = nil
        feed.establishBaseline(update, now: Date())
        snapshot = feed.latest
    }

    private func receive(_ update: WatchGuideSnapshot, interactive: Bool) {
        guard isReachable, session?.isReachable == true else { return }
        let haptic = feed.receive(update, live: interactive && isActive, now: Date())
        snapshot = feed.latest
        switch haptic {
        case .saved: WKInterfaceDevice.current().play(.success)
        case .lost: WKInterfaceDevice.current().play(.failure)
        case nil: break
        }
    }

    nonisolated func session(_ session: WCSession, activationDidCompleteWith activationState: WCSessionActivationState,
                             error: Error?) {
        Task { @MainActor in updateLink() }
    }

    nonisolated func sessionReachabilityDidChange(_ session: WCSession) {
        Task { @MainActor in updateLink() }
    }

    nonisolated func session(_ session: WCSession, didReceiveApplicationContext applicationContext: [String: Any]) {
        guard let update = WatchGuideSnapshot(payload: applicationContext) else { return }
        Task { @MainActor in receive(update, interactive: false) }
    }

    nonisolated func session(_ session: WCSession, didReceiveMessage message: [String: Any]) {
        guard let update = WatchGuideSnapshot(payload: message) else { return }
        Task { @MainActor in receive(update, interactive: true) }
    }
}
