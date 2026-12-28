import Foundation

@main
struct WatchGuideTests {
    private static let start = Date(timeIntervalSinceReferenceDate: 800_000_000)
    private static let stream = UUID()

    private static func snapshot(_ sequence: UInt64, at seconds: TimeInterval,
                                 phase: WatchReferencePhase? = nil, tracking: WatchTrackingState = .tracking,
                                 streamID: UUID = stream, referenceAge: TimeInterval = 0) -> WatchGuideSnapshot {
        let now = start.addingTimeInterval(seconds)
        let guide = phase.map {
            WatchReferenceGuide(id: 4, phase: $0, title: "Ref. 4", instruction: "Mantén el sensor estable",
                                progress: 0.5, updatedAt: now.addingTimeInterval(-referenceAge))
        }
        return WatchGuideSnapshot(streamID: streamID, sequence: sequence, sentAt: now, tracking: tracking,
                                  trackingUpdatedAt: now, reference: guide)
    }

    static func main() {
        let holding = snapshot(1, at: 0, phase: .holding)
        let saved = snapshot(2, at: 1, phase: .confirmed)
        let revisit = snapshot(3, at: 2, phase: .revisit)
        let lost = snapshot(4, at: 3, phase: .paused, tracking: .lost)
        let stillLost = snapshot(5, at: 4, tracking: .lost)
        precondition(WatchGuideSnapshot(payload: holding.payload) == holding)
        precondition(WatchGuideSnapshot(payload: ["requestGuide": true]) == nil)

        var feed = WatchGuideFeed()
        feed.establishBaseline(holding, now: holding.sentAt)
        // Context may beat the live copy through WatchConnectivity.
        precondition(feed.receive(saved, live: false, now: saved.sentAt) == nil)
        precondition(feed.receive(saved, live: true, now: saved.sentAt) == .saved)
        precondition(feed.receive(saved, live: true, now: saved.sentAt) == nil)
        precondition(feed.receive(revisit, live: true, now: revisit.sentAt) == nil)
        precondition(feed.receive(lost, live: true, now: lost.sentAt) == .lost)
        precondition(lost.currentReference(at: lost.sentAt)?.phase == .paused)
        precondition(feed.receive(stillLost, live: true, now: stillLost.sentAt) == nil)
        precondition(feed.receive(holding, live: true, now: stillLost.sentAt) == nil)
        precondition(feed.latest == stillLost)

        // On wake, a saved reference, stale packet, or new TCP session never replays a tap.
        feed = WatchGuideFeed()
        _ = feed.receive(holding, live: true, now: holding.sentAt)
        feed.endLiveUpdates()
        precondition(feed.receive(saved, live: true, now: saved.sentAt) == nil)
        feed.establishBaseline(holding, now: saved.sentAt)
        precondition(feed.latest == saved)
        let reconnected = snapshot(0, at: 3, tracking: .lost, streamID: UUID())
        precondition(feed.receive(reconnected, live: true, now: reconnected.sentAt) == nil)
        precondition(feed.receive(revisit, live: true, now: reconnected.sentAt) == nil)
        precondition(feed.latest == reconnected)

        feed = WatchGuideFeed()
        feed.establishBaseline(holding, now: holding.sentAt)
        let later = start.addingTimeInterval(5)
        precondition(feed.receive(saved, live: true, now: later) == nil)
        precondition(saved.currentTracking(at: later) == .unavailable)
        precondition(saved.currentReference(at: later) == nil)
        let expiredGuide = snapshot(3, at: 5, phase: .holding, referenceAge: 4)
        precondition(expiredGuide.currentTracking(at: later) == .tracking)
        precondition(expiredGuide.currentReference(at: later) == nil)
        let disconnected = snapshot(4, at: 6, tracking: .unavailable)
        precondition(feed.receive(disconnected, live: true, now: disconnected.sentAt) == nil)
        print("Watch guide snapshots, freshness and haptic transitions passed")
    }
}
