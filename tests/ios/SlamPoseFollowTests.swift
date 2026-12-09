import Foundation

private enum Failure: Error { case failed(String) }
private func require(_ condition: @autoclosure () -> Bool, _ message: String) throws {
    if !condition() { throw Failure.failed(message) }
}
private func put<T: FixedWidthInteger>(_ value: T, at offset: Int, in data: inout Data) {
    for index in 0..<MemoryLayout<T>.size { data[offset + index] = UInt8(truncatingIfNeeded: value >> (8 * index)) }
}
private func fixture(flags: UInt16 = 3, x: Double = 2) -> Data {
    var data = Data(count: 40)
    put(UInt16(1), at: 0, in: &data); put(flags, at: 2, in: &data)
    put(UInt64(7), at: 8, in: &data)
    put(x.bitPattern, at: 16, in: &data)
    put(Double(-3).bitPattern, at: 24, in: &data)
    put(Double(1.5).bitPattern, at: 32, in: &data)
    return data
}
private func pose(_ sequence: UInt32, _ timestamp: UInt64, _ x: Float,
                  segment: UInt64 = 0, tracking: Bool = true) -> AtlasSlamPose {
    AtlasSlamPose(sequence: sequence, timestampNanoseconds: timestamp, segmentID: segment,
                  position: SIMD3(x, 0, 0), isTracking: tracking)
}

@main private struct SlamPoseFollowTests {
    static func main() throws {
        let header = AtlasMessageHeader(version: 1, type: .sensorStatus, payloadSize: 40,
            sequence: 42, timestampNanoseconds: 123, elementCount: 1, flags: 5)
        let decoded = AtlasWireProtocol.decodeSlamPose(fixture(), header: header)
        try require(decoded?.position == SIMD3<Float>(2, -3, 1.5) && decoded?.segmentID == 7
                    && decoded?.timestampNanoseconds == 123 && decoded?.isTracking == true,
                    "Independent pose wire fixture decoded incorrectly")
        try require(AtlasWireProtocol.decodeSlamPose(fixture(flags: 2), header: header) == nil,
                    "Tracking without a valid accepted pose was allowed")
        try require(AtlasWireProtocol.decodeSlamPose(fixture(flags: 4), header: header) == nil,
                    "Unknown pose flags accepted")
        try require(AtlasWireProtocol.decodeSlamPose(fixture(x: .nan), header: header) == nil,
                    "NaN pose could steer renderer")
        try require(AtlasWireProtocol.decodeSlamPose(fixture(x: Double.greatestFiniteMagnitude), header: header) == nil,
                    "Float conversion overflow accepted")
        try require(AtlasWireProtocol.decodeSlamPose(fixture(flags: 0), header: header)?.position == nil,
                    "Invalid pose became an origin coordinate")
        var reserved = fixture(); reserved[4] = 1
        try require(AtlasWireProtocol.decodeSlamPose(reserved, header: header) == nil,
                    "Reserved pose bytes ignored")

        let model = PointCloudModel()
        try require(model.updateSlamPose(pose(1, 1, 0), allowTracking: true, receivedUptime: 10), "First pose rejected")
        model.updateSlamPose(pose(2, 2, 0.02), allowTracking: true, receivedUptime: 10.1)
        model.updateSlamPose(pose(3, 3, 0.10), allowTracking: true, receivedUptime: 10.2)
        var snapshot = model.snapshotMotion(after: .max)!
        try require(snapshot.trail.count == 2 && !snapshot.trail[1].startsSegment && snapshot.position?.x == 0.1,
                    "5 cm spacing changed live follow position or lost trajectory")
        let revision = snapshot.revision
        model.updateSlamPose(pose(4, 3, 0.1), allowTracking: true, receivedUptime: 11)
        snapshot = model.snapshotMotion(after: .max)!
        try require(snapshot.receivedUptime == 10.2 && snapshot.trail.count == 2 && snapshot.revision == revision,
                    "Repeated timestamp refreshed a stale position or rebuilt its Metal buffers")
        model.invalidateSlamPose()
        snapshot = model.snapshotMotion(after: .max)!
        try require(!snapshot.tracking && snapshot.receivedUptime == nil && snapshot.position?.x == 0.1
                    && snapshot.trail.count == 2, "Lost did not freeze the last measured pose")
        model.updateSlamPose(pose(5, 4, 9, tracking: false), allowTracking: false, receivedUptime: 11.1)
        snapshot = model.snapshotMotion(after: .max)!
        try require(snapshot.trail.count == 2 && snapshot.position?.x == 0.1, "Lost moved the marker or trail")
        model.updateSlamPose(pose(6, 5, 1, segment: 1), allowTracking: true, receivedUptime: 11.2)
        snapshot = model.snapshotMotion(after: .max)!
        try require(snapshot.trail.count == 3 && snapshot.trail[2].startsSegment,
                    "Recovery invented a connecting line across the lost interval")
        try require(!model.updateSlamPose(pose(5, 6, 2), allowTracking: true, receivedUptime: 11.3),
                    "Out-of-order packet was accepted")
        model.updateSlamPose(pose(7, 6, 2, segment: 1), allowTracking: true, receivedUptime: 15)
        try require(model.snapshotMotion(after: .max)!.trail.last!.startsSegment,
                    "Stalled transport was connected as a measured segment")
        model.invalidateSlamPose(resetOrdering: true)
        snapshot = model.snapshotMotion(after: .max)!
        try require(snapshot.position == nil && snapshot.trail.isEmpty && !snapshot.tracking,
                    "New session retained old map coordinates")
        for i in 0..<10_100 {
            model.updateSlamPose(pose(UInt32(i), UInt64(i + 1), Float(i) * 0.1),
                allowTracking: true, receivedUptime: 20 + Double(i) * 0.1)
        }
        snapshot = model.snapshotMotion(after: .max)!
        try require(snapshot.trail.count == 10_000, "Trajectory display storage exceeded its bound")
        model.setObservedRgbOnly(true)
        snapshot = model.snapshotMotion(after: .max)!
        try require(snapshot.trail.isEmpty && snapshot.position == nil, "RGB START retained a previous trajectory")
        model.updateSlamPose(pose(1, 1, 0, tracking: false), allowTracking: false)
        try require(model.snapshotMotion(after: .max)!.position == nil, "Untracked pose created a scanner marker")
        model.updateSlamPose(pose(2, 2, 1), allowTracking: true)
        model.updateCameraSync(nil)
        model.update(data: Data(), pointCount: 0, sequence: 3, timestampNanoseconds: 2, isWorldFrame: true)
        model.updateSlamPose(pose(4, 3, 1.5), allowTracking: true)
        snapshot = model.snapshotMotion(after: .max)!
        try require(snapshot.trail.count == 2 && !snapshot.trail[1].startsSegment && snapshot.position?.x == 1.5,
                    "Waiting for RGB dropped or split the tracked path")
        try require(model.snapshot(after: .max)?.pointCount == 0, "Displaying the tracked path invented cloud points")
        print("PASS accepted SLAM positions, bounded path, gap cuts and RGB-independent trajectory")
    }
}
