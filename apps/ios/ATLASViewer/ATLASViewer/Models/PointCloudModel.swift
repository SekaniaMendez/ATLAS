import Combine
import Foundation

/// Display policy for server-colored points; it does not alter the map payload.
enum PointCloudColorDisplay {
    static let showUncoloredByDefault = false

    /// Metal mode: 0 = reflectivity, 1 = RGB with gray missing samples,
    /// 2 = valid RGB samples only. Sensor/no-RGB geometry retains its visibility.
    static func shaderMode(isWorldFrame: Bool, hasRgb: Bool,
                           showUncolored: Bool = showUncoloredByDefault) -> Float {
        guard hasRgb else { return 0 }
        return isWorldFrame && !showUncolored ? 2 : 1
    }

    static func countValidRgb(in data: Data, pointCount: Int, hasRgb: Bool) -> Int {
        guard hasRgb, pointCount > 0 else { return 0 }
        let count = min(pointCount, data.count / AtlasWireProtocol.pointSize)
        return data.withUnsafeBytes { bytes in
            var colored = 0
            for index in 0..<count {
                // Byte 15 is the explicit wire validity bit, not RGB brightness.
                if bytes[index * AtlasWireProtocol.pointSize + 15] == 1 { colored += 1 }
            }
            return colored
        }
    }
}

struct PointCloudSnapshot {
    let data: Data
    let cloudRevision: UInt64
    let wallMask: AtlasReferenceWallMask?
    let pointCount: Int
    let coloredPointCount: Int
    let sequence: UInt32
    let revision: UInt64
    let timestampNanoseconds: UInt64
    let isWorldFrame: Bool
    let hasRgb: Bool
    let isProvisionalRgb: Bool
    let observedRgbOnly: Bool
}

struct MapTrailPoint {
    let position: SIMD3<Float>
    let startsSegment: Bool
}

struct MapMotionSnapshot {
    let revision: UInt64
    let position: SIMD3<Float>?
    let tracking: Bool
    let receivedUptime: TimeInterval?
    let trail: [MapTrailPoint]
}

final class PointCloudModel: ObservableObject, @unchecked Sendable {
    @Published private(set) var pointCount = 0
    @Published private(set) var coloredPointCount = 0
    @Published private(set) var sequence: UInt32 = 0
    @Published private(set) var isWorldFrame = false
    @Published private(set) var hasRgb = false
    @Published private(set) var isProvisionalRgb = false
    @Published private(set) var observedRgbOnly = false
    @Published private(set) var visibleWallMask: AtlasReferenceWallMask?

    private let lock = NSLock()
    private var latestData = Data()
    private var latestWallMask: AtlasReferenceWallMask?
    private var cloudRevision: UInt64 = 0
    private var latestTimestamp: UInt64 = 0
    private var latestSequence: UInt32 = 0
    private var latestRevision: UInt64 = 0
    private var latestWorldFrame = false
    private var latestRgb = false
    private var latestColoredPointCount = 0
    private var latestProvisionalRgb = false
    private var requiresObservedRgb = false
    private var canDisplayObservedRgb = false
    private var hasSnapshot = false
    private var motionRevision: UInt64 = 0
    private var motionSequence: UInt32?
    private var motionTimestamp: UInt64?
    private var motionSegment: UInt64?
    private var motionPosition: SIMD3<Float>?
    private var motionTracking = false
    private var motionReceiveUptime: TimeInterval?
    private var trail = [MapTrailPoint]()
    private var breakTrail = true

    /// The network queue uses the capture policy before interpreting an empty world snapshot.
    var isFilteringForObservedRgb: Bool {
        lock.lock(); defer { lock.unlock() }
        return requiresObservedRgb
    }

    @discardableResult
    func updateSlamPose(_ pose: AtlasSlamPose, allowTracking: Bool,
                        receivedUptime: TimeInterval = ProcessInfo.processInfo.systemUptime) -> Bool {
        lock.lock(); defer { lock.unlock() }
        if let sequence = motionSequence {
            let difference = pose.sequence &- sequence
            guard difference > 0, difference < 0x8000_0000 else { return false }
        }
        guard receivedUptime.isFinite else { return false }
        if let position = pose.position {
            guard position.x.isFinite, position.y.isFinite, position.z.isFinite else { return false }
        }
        motionSequence = pose.sequence
        if let timestamp = motionTimestamp, pose.timestampNanoseconds < timestamp {
            motionTracking = false; motionReceiveUptime = nil; breakTrail = true
            motionRevision &+= 1
            return false
        }
        let fresh = motionTimestamp.map { pose.timestampNanoseconds > $0 } ?? true
        let tracking = allowTracking && pose.isTracking && pose.position != nil
        if let received = motionReceiveUptime, receivedUptime - received > 2 { breakTrail = true }
        if let timestamp = motionTimestamp, pose.timestampNanoseconds > timestamp,
           pose.timestampNanoseconds - timestamp > 2_500_000_000 { breakTrail = true }
        if motionSegment != pose.segmentID || !tracking { breakTrail = true }
        let previousTracking = motionTracking
        if tracking, fresh, let position = pose.position {
            motionPosition = position
            motionTimestamp = pose.timestampNanoseconds
            motionSegment = pose.segmentID
            motionReceiveUptime = receivedUptime
            let distanceSquared = trail.last.map { point -> Float in
                let delta = point.position - position
                return delta.x * delta.x + delta.y * delta.y + delta.z * delta.z
            } ?? .infinity
            if breakTrail || distanceSquared >= 0.05 * 0.05 {
                trail.append(MapTrailPoint(position: position, startsSegment: breakTrail))
                breakTrail = false
                // At most 10k samples / 20k line vertices; display history only.
                if trail.count > 10_000 { trail.removeFirst(trail.count - 10_000) }
            }
        }
        if !tracking { motionReceiveUptime = nil }
        motionTracking = tracking && motionReceiveUptime != nil
        if (tracking && fresh) || previousTracking != motionTracking { motionRevision &+= 1 }
        return true
    }

    func invalidateSlamPose(resetOrdering: Bool = false) {
        lock.lock(); defer { lock.unlock() }
        invalidateSlamPoseLocked(resetOrdering: resetOrdering)
    }

    private func invalidateSlamPoseLocked(resetOrdering: Bool) {
        motionTracking = false; motionReceiveUptime = nil; breakTrail = true
        if resetOrdering {
            motionSequence = nil; motionTimestamp = nil; motionSegment = nil
            motionPosition = nil; trail.removeAll(keepingCapacity: true)
        }
        motionRevision &+= 1
    }

    func snapshotMotion(after revision: UInt64) -> MapMotionSnapshot? {
        lock.lock(); defer { lock.unlock() }
        guard motionRevision != revision else { return nil }
        return MapMotionSnapshot(revision: motionRevision, position: motionPosition,
            tracking: motionTracking, receivedUptime: motionReceiveUptime, trail: trail)
    }

    /// A controlled RGB START is a new display session even if the previous
    /// session also used RGB. Publish an empty world frame before accepting it.
    func setObservedRgbOnly(_ enabled: Bool) {
        precondition(Thread.isMainThread)
        lock.lock()
        guard enabled || requiresObservedRgb else { lock.unlock(); return }
        requiresObservedRgb = enabled
        canDisplayObservedRgb = false
        if enabled { invalidateSlamPoseLocked(resetOrdering: true) }
        replaceLocked(data: Data(), pointCount: 0, colored: 0, sequence: latestSequence,
                      timestamp: 0, world: enabled, rgb: false, provisional: false)
        lock.unlock()
        observedRgbOnly = enabled
    }

    func updateCameraSync(_ status: AtlasCameraSyncStatus?) {
        lock.lock(); defer { lock.unlock() }
        guard requiresObservedRgb else { return }
        // Fixed-offset sessions have no continuous synchronizer. The server
        // explicitly revokes provisional permission when their alignment expires.
        canDisplayObservedRgb = status.map {
            $0.provisional && ($0.continuous ? $0.state == .synchronized && $0.ready : $0.state == .disabled)
        } ?? false
        if !canDisplayObservedRgb && !latestData.isEmpty { clearLocked() }
    }

    func update(
        data: Data,
        pointCount: Int,
        sequence: UInt32,
        timestampNanoseconds: UInt64,
        isWorldFrame: Bool = false,
        hasRgb: Bool = false,
        isProvisionalRgb: Bool = false,
        wallMask: AtlasReferenceWallMask? = nil
    ) {
        let provisional = isProvisionalRgb && isWorldFrame && hasRgb && pointCount > 0
        let coloredPointCount = PointCloudColorDisplay.countValidRgb(
            in: data, pointCount: pointCount, hasRgb: hasRgb)
        lock.lock()
        defer { lock.unlock() }
        if requiresObservedRgb && !(canDisplayObservedRgb && provisional && coloredPointCount > 0) {
            if !latestData.isEmpty { clearLocked() }
            return
        }
        let mask = wallMask.flatMap { mask -> AtlasReferenceWallMask? in
            guard isWorldFrame && hasRgb && coloredPointCount > 0, mask.cloudSequence == sequence,
                  mask.cloudTimestamp == timestampNanoseconds, mask.pointCount == pointCount,
                  data.count == pointCount * AtlasWireProtocol.pointSize else { return nil }
            // The production RGB stream is already compacted. For mixed snapshots
            // confirm at least one selected RGB sample before showing the legend.
            if coloredPointCount == pointCount { return mask }
            return data.withUnsafeBytes { (bytes: UnsafeRawBufferPointer) in
                for (offset, byte) in mask.bits.enumerated() {
                    var selected = byte
                    while selected != 0 {
                        let index = offset * 8 + selected.trailingZeroBitCount
                        if bytes[index * AtlasWireProtocol.pointSize + 15] == 1 { return mask }
                        selected &= selected - 1
                    }
                }
                return nil
            }
        }
        replaceLocked(data: data, pointCount: pointCount, colored: coloredPointCount,
                      sequence: sequence, timestamp: timestampNanoseconds, world: isWorldFrame,
                      rgb: hasRgb, provisional: provisional, wallMask: mask)
    }

    func clearWallHighlight(unlessHolding status: AtlasStructuralReferenceStatus? = nil) {
        lock.lock(); defer { lock.unlock() }
        guard let mask = latestWallMask, !mask.matches(status) else { return }
        latestWallMask = nil
        publishLatestLocked(pointCount: latestData.count / AtlasWireProtocol.pointSize)
    }

    /// Do not leave a disconnected provisional cloud visible without its warning.
    /// Ordinary geometric/RGB snapshots retain their existing offline behavior.
    func clearProvisionalRgb() {
        lock.lock(); defer { lock.unlock() }
        canDisplayObservedRgb = false
        if latestProvisionalRgb { clearLocked() }
    }

    private func clearLocked() {
        replaceLocked(data: Data(), pointCount: 0, colored: 0, sequence: latestSequence,
                      timestamp: latestTimestamp, world: latestWorldFrame, rgb: false, provisional: false)
    }

    private func replaceLocked(data: Data, pointCount: Int, colored: Int, sequence: UInt32,
                               timestamp: UInt64, world: Bool, rgb: Bool, provisional: Bool,
                               wallMask: AtlasReferenceWallMask? = nil) {
        latestData = data
        latestWallMask = wallMask
        cloudRevision &+= 1
        latestTimestamp = timestamp
        latestSequence = sequence
        latestWorldFrame = world
        latestRgb = rgb
        latestColoredPointCount = colored
        latestProvisionalRgb = provisional
        hasSnapshot = true
        publishLatestLocked(pointCount: pointCount)
    }

    private func publishLatestLocked(pointCount: Int) {
        latestRevision &+= 1
        let revision = latestRevision, colored = latestColoredPointCount, sequence = latestSequence
        let world = latestWorldFrame, rgb = latestRgb, provisional = latestProvisionalRgb, mask = latestWallMask
        DispatchQueue.main.async { [weak self] in
            guard let self else { return }
            self.lock.lock()
            let current = self.latestRevision == revision
            self.lock.unlock()
            guard current else { return }
            self.pointCount = pointCount
            self.coloredPointCount = colored
            self.sequence = sequence
            self.isWorldFrame = world
            self.hasRgb = rgb
            self.isProvisionalRgb = provisional
            self.visibleWallMask = mask
        }
    }

    func snapshot(after previousRevision: UInt64) -> PointCloudSnapshot? {
        lock.lock()
        defer { lock.unlock() }
        guard hasSnapshot, latestRevision != previousRevision else { return nil }
        return PointCloudSnapshot(
            data: latestData,
            cloudRevision: cloudRevision,
            wallMask: latestWallMask,
            pointCount: latestData.count / AtlasWireProtocol.pointSize,
            coloredPointCount: latestColoredPointCount,
            sequence: latestSequence,
            revision: latestRevision,
            timestampNanoseconds: latestTimestamp,
            isWorldFrame: latestWorldFrame,
            hasRgb: latestRgb,
            isProvisionalRgb: latestProvisionalRgb,
            observedRgbOnly: requiresObservedRgb
        )
    }

    func loadDemoCloud() {
        var points = [WirePoint]()
        points.reserveCapacity(12_000)
        let latitudeSteps = 80
        let longitudeSteps = 150
        for latitude in 0..<latitudeSteps {
            let theta = Float(latitude) / Float(latitudeSteps - 1) * .pi
            for longitude in 0..<longitudeSteps {
                let phi = Float(longitude) / Float(longitudeSteps) * 2 * .pi
                let radius = 2.2 + 0.12 * sin(phi * 5) * sin(theta * 3)
                let x = radius * sin(theta) * cos(phi)
                let y = radius * sin(theta) * sin(phi)
                let z = radius * cos(theta)
                let reflectivity = UInt8(clamping: Int((Float(longitude) / Float(longitudeSteps)) * 255))
                points.append(WirePoint(x: x, y: y, z: z, reflectivity: reflectivity, tag: 0, reserved: 0))
            }
        }

        let data = points.withUnsafeBytes { Data($0) }
        lock.lock()
        let nextSequence = latestSequence &+ 1
        lock.unlock()
        update(data: data, pointCount: points.count, sequence: nextSequence, timestampNanoseconds: 0)
    }
}

private struct WirePoint {
    var x: Float
    var y: Float
    var z: Float
    var reflectivity: UInt8
    var tag: UInt8
    var reserved: UInt16
}
