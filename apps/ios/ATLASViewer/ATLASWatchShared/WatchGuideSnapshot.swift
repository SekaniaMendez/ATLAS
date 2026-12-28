import Foundation

enum WatchTrackingState: String, Codable {
    case unavailable, initializing, tracking, lost
}

enum WatchReferencePhase: String, Codable {
    case searching, candidate, holding, paused, confirmed, revisit, suspended
}

struct WatchReferenceGuide: Codable, Equatable {
    let id: UInt32
    let phase: WatchReferencePhase
    let title: String
    let instruction: String
    let progress: Double
    let updatedAt: Date
}

/// Receipt times come from the iPhone. Forwarding a cached snapshot must never
/// extend the lifetime of either measurement.
struct WatchGuideSnapshot: Codable, Equatable {
    let streamID: UUID
    let sequence: UInt64
    let sentAt: Date
    let tracking: WatchTrackingState
    let trackingUpdatedAt: Date?
    let reference: WatchReferenceGuide?

    func currentTracking(at now: Date) -> WatchTrackingState {
        guard let trackingUpdatedAt, Self.isRecent(trackingUpdatedAt, at: now) else { return .unavailable }
        return tracking
    }

    func currentReference(at now: Date) -> WatchReferenceGuide? {
        guard let reference, Self.isRecent(reference.updatedAt, at: now) else { return nil }
        switch currentTracking(at: now) {
        case .tracking: return reference
        case .lost where reference.phase == .paused: return reference
        default: return nil
        }
    }

    fileprivate static func isRecent(_ date: Date, at now: Date) -> Bool {
        // Allow small clock differences between paired devices. Match the
        // four-second guide expiry used by AtlasConnection.
        let age = now.timeIntervalSince(date)
        return age >= -2 && age < 4
    }
}

extension WatchGuideSnapshot {
    private static let payloadKey = "atlas.watch.guide.v1"

    var payload: [String: Any] {
        guard let data = try? PropertyListEncoder().encode(self) else { return [:] }
        return [Self.payloadKey: data]
    }

    init?(payload: [String: Any]) {
        guard let data = payload[Self.payloadKey] as? Data,
              let decoded = try? PropertyListDecoder().decode(Self.self, from: data)
        else { return nil }
        self = decoded
    }
}

enum WatchGuideHaptic {
    case saved, lost
}

struct WatchGuideFeed {
    private(set) var latest: WatchGuideSnapshot?
    private var previousLive: WatchGuideSnapshot?

    mutating func endLiveUpdates() {
        previousLive = nil
    }

    /// A direct reply to the foreground app establishes what the operator is
    /// seeing on wake. The reply itself never produces feedback.
    mutating func establishBaseline(_ snapshot: WatchGuideSnapshot, now: Date) {
        _ = receive(snapshot, live: false, now: now)
        if previousLive == nil, latest == snapshot, WatchGuideSnapshot.isRecent(snapshot.sentAt, at: now) {
            previousLive = snapshot
        }
    }

    /// Context can arrive before or after the identical foreground message.
    /// Use it for display, but compare only consecutive live observations for taps.
    mutating func receive(_ snapshot: WatchGuideSnapshot, live: Bool, now: Date) -> WatchGuideHaptic? {
        if let latest {
            if snapshot.streamID == latest.streamID {
                guard snapshot.sequence >= latest.sequence else { return nil }
            } else {
                guard snapshot.sentAt > latest.sentAt else { return nil }
                endLiveUpdates()
            }
        }
        latest = snapshot
        guard live, WatchGuideSnapshot.isRecent(snapshot.sentAt, at: now) else { return nil }
        let previous = previousLive
        previousLive = snapshot
        guard let previous, previous.sequence < snapshot.sequence else { return nil }

        let tracking = snapshot.currentTracking(at: now)
        if tracking == .lost, previous.currentTracking(at: now) == .tracking { return .lost }
        guard tracking == .tracking,
              let guide = snapshot.currentReference(at: now), guide.phase == .confirmed,
              let prior = previous.currentReference(at: now), prior.id == guide.id,
              prior.phase == .holding || prior.phase == .candidate || prior.phase == .paused
        else { return nil }
        return .saved
    }
}
