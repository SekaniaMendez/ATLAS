import Combine
import Foundation
import WatchConnectivity

/// Relays the guide accepted by the viewer, including its existing invalidation and expiry.
@MainActor
final class WatchGuidePublisher: NSObject, ObservableObject, WCSessionDelegate {
    private var subscriptions = Set<AnyCancellable>()
    private var connected = false
    private var snapshot = WatchGuideSnapshot(
        streamID: UUID(), sequence: 0, sentAt: Date(), tracking: .unavailable,
        trackingUpdatedAt: nil, reference: nil)
    private var lastSendUptime = -TimeInterval.infinity

    func start(connection: AtlasConnection) {
        guard subscriptions.isEmpty, WCSession.isSupported() else { return }
        connection.$isConnected.removeDuplicates().sink { [weak self] connected in
            guard let self, self.connected != connected else { return }
            self.connected = connected
            self.snapshot = WatchGuideSnapshot(
                streamID: UUID(), sequence: 0, sentAt: Date(), tracking: .unavailable,
                trackingUpdatedAt: nil, reference: nil)
            self.sendLatest()
        }.store(in: &subscriptions)
        connection.$slamStatus.sink { [weak self] status in
            self?.updateTracking(status)
        }.store(in: &subscriptions)
        connection.$structuralReferenceStatus.removeDuplicates { previous, next in
            // The optional surface overlay attaches to the same guide packet.
            // Its arrival does not extend the instruction's four-second lifetime.
            previous?.sequence == next?.sequence &&
                previous?.timestampNanoseconds == next?.timestampNanoseconds
        }.sink { [weak self] guide in
            self?.updateReference(guide)
        }.store(in: &subscriptions)

        WCSession.default.delegate = self
        WCSession.default.activate()
    }

    private func updateTracking(_ status: AtlasSlamStatus?) {
        guard connected else { return }
        let tracking: WatchTrackingState
        switch status?.state {
        case .tracking: tracking = status?.fatalError == true ? .unavailable : .tracking
        case .lost: tracking = .lost
        case .uninitialized, .initializing: tracking = .initializing
        case nil: tracking = .unavailable
        }
        let changed = tracking != snapshot.tracking
        update(tracking: tracking, trackingUpdatedAt: status == nil ? nil : Date(),
               reference: snapshot.reference, urgent: changed)
    }

    private func updateReference(_ status: AtlasStructuralReferenceStatus?) {
        guard connected else { return }
        let reference = status.flatMap { status -> WatchReferenceGuide? in
            guard !status.isDisabled else { return nil }
            let phase: WatchReferencePhase
            switch status.stage {
            case .searching: phase = .searching
            case .candidate: phase = status.isPausedCapture ? .paused : .candidate
            case .holding: phase = .holding
            case .confirmed: phase = .confirmed
            case .revisit: phase = .revisit
            case .suspended: phase = status.isPausedCapture ? .paused : .suspended
            }
            return WatchReferenceGuide(id: status.referenceID, phase: phase, title: status.compactTitle,
                                       instruction: status.compactInstruction, progress: status.progress,
                                       updatedAt: Date())
        }
        let previous = snapshot.reference
        let changed = reference?.phase != previous?.phase || reference?.id != previous?.id ||
            reference?.instruction != previous?.instruction || reference?.progress != previous?.progress
        update(tracking: snapshot.tracking, trackingUpdatedAt: snapshot.trackingUpdatedAt,
               reference: reference, urgent: changed)
    }

    private func update(tracking: WatchTrackingState, trackingUpdatedAt: Date?,
                        reference: WatchReferenceGuide?, urgent: Bool) {
        snapshot = WatchGuideSnapshot(streamID: snapshot.streamID, sequence: snapshot.sequence &+ 1,
                                      sentAt: Date(), tracking: tracking,
                                      trackingUpdatedAt: trackingUpdatedAt, reference: reference)
        // The Mac also publishes SLAM status on ordinary map refreshes. A one-second
        // heartbeat suffices between operator-visible changes.
        if urgent || ProcessInfo.processInfo.systemUptime - lastSendUptime >= 1 { sendLatest() }
    }

    private func sendLatest() {
        let session = WCSession.default
        guard session.activationState == .activated, session.isPaired, session.isWatchAppInstalled else { return }
        lastSendUptime = ProcessInfo.processInfo.systemUptime
        if session.isReachable {
            session.sendMessage(snapshot.payload, replyHandler: nil) { [weak self] _ in
                DispatchQueue.main.async { self?.sendContext() }
            }
        } else {
            sendContext()
        }
    }

    private func sendContext() {
        let session = WCSession.default
        guard session.activationState == .activated, session.isPaired, session.isWatchAppInstalled else { return }
        try? session.updateApplicationContext(snapshot.payload)
    }

    nonisolated func session(_ session: WCSession, activationDidCompleteWith activationState: WCSessionActivationState,
                             error: Error?) {
        guard activationState == .activated else { return }
        DispatchQueue.main.async { self.sendLatest() }
    }

    nonisolated func sessionWatchStateDidChange(_ session: WCSession) {
        DispatchQueue.main.async { self.sendLatest() }
    }

    nonisolated func sessionReachabilityDidChange(_ session: WCSession) {
        DispatchQueue.main.async { self.sendLatest() }
    }

    nonisolated func session(_ session: WCSession, didReceiveMessage message: [String: Any],
                             replyHandler: @escaping ([String: Any]) -> Void) {
        guard message["requestGuide"] as? Bool == true else { replyHandler([:]); return }
        DispatchQueue.main.async { replyHandler(self.snapshot.payload) }
    }

    nonisolated func sessionDidBecomeInactive(_ session: WCSession) {}
    nonisolated func sessionDidDeactivate(_ session: WCSession) { session.activate() }
}
