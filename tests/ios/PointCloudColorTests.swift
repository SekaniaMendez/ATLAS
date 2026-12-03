import Foundation

private enum Failure: Error { case failed(String) }
private func require(_ condition: @autoclosure () -> Bool, _ message: String) throws {
    if !condition() { throw Failure.failed(message) }
}
private func point(_ rgb: (UInt8, UInt8, UInt8), valid: UInt8) -> Data {
    var data = Data(count: 16)
    // Independently encoded 16-byte wire fixture; color lives at bytes 12..15.
    data[12] = rgb.0; data[13] = rgb.1; data[14] = rgb.2; data[15] = valid
    return data
}

@main
private struct PointCloudColorTests {
    static func main() throws {
        try require(!PointCloudColorDisplay.showUncoloredByDefault, "RGB-only must be the default")
        try require(PointCloudColorDisplay.shaderMode(isWorldFrame: true, hasRgb: true) == 2,
                    "World RGB map did not select RGB-only shader")
        try require(PointCloudColorDisplay.shaderMode(isWorldFrame: true, hasRgb: true, showUncolored: true) == 1,
                    "Uncolored-points layer cannot be restored")
        try require(PointCloudColorDisplay.shaderMode(isWorldFrame: true, hasRgb: false) == 0,
                    "Ordinary uncolored world geometry would disappear")
        try require(PointCloudColorDisplay.shaderMode(isWorldFrame: false, hasRgb: false) == 0,
                    "Sensor geometry would disappear")
        try require(PointCloudColorDisplay.shaderMode(isWorldFrame: false, hasRgb: true) == 1,
                    "Map-only preference leaked into sensor frame")
        let black = point((0, 0, 0), valid: 1)
        let red = point((255, 0, 0), valid: 1)
        let brightInvalid = point((255, 255, 255), valid: 0)
        let malformed = point((255, 255, 255), valid: 255)
        let data = black + red + brightInvalid + malformed
        let wallHeader = AtlasMessageHeader(version: 1, type: .sensorStatus, payloadSize: 25, sequence: 17,
            timestampNanoseconds: 10, elementCount: 4, flags: 9)
        var payload = Data(repeating: 0, count: 25)
        payload[0] = 1; payload[4] = 18; payload[8] = 3; payload[16] = 8; payload[24] = 0b101
        guard let wall = AtlasWireProtocol.decodeReferenceWallMask(payload, header: wallHeader) else {
            throw Failure.failed("Valid wall mask rejected")
        }
        try require(wall.cloudSequence == 18 && wall.cloudTimestamp == 10 && wall.referenceTimestamp == 8 &&
                    wall.pointCount == 4 && wall.referenceID == 3 && wall.bits == Data([5]), "Wall mask offsets changed")
        for index in [0, 2, 8, 12, 16, 24] {
            var invalid = payload
            invalid[index] = index == 24 ? 0x80 : (invalid[index] == 0 ? 1 : 0)
            try require(AtlasWireProtocol.decodeReferenceWallMask(invalid, header: wallHeader) == nil,
                        "Malformed wall mask accepted at byte \(index)")
        }
        try require(PointCloudColorDisplay.countValidRgb(in: data, pointCount: 4, hasRgb: true) == 2,
                    "True black lost validity or invalid RGB bytes were counted")
        try require(PointCloudColorDisplay.countValidRgb(in: data, pointCount: 4, hasRgb: false) == 0,
                    "Non-RGB flags reinterpreted reflectivity/tag bytes as color")
        try require(PointCloudColorDisplay.countValidRgb(in: black + Data(count: 15), pointCount: 9, hasRgb: true) == 1,
                    "Truncated wire data was not bounded")
        let model = PointCloudModel()
        model.update(data: data, pointCount: 4, sequence: 18, timestampNanoseconds: 10, isWorldFrame: true,
                     hasRgb: true, isProvisionalRgb: true, wallMask: wall)
        try require(model.snapshot(after: .max)?.wallMask?.referenceID == 3 &&
                    model.snapshot(after: .max)?.data == data, "Observed black wall could not be highlighted")
        payload[24] = 0b1100
        let onlyInvalid = AtlasWireProtocol.decodeReferenceWallMask(payload, header: wallHeader)
        model.update(data: data, pointCount: 4, sequence: 18, timestampNanoseconds: 10, isWorldFrame: true,
                     hasRgb: true, isProvisionalRgb: true, wallMask: onlyInvalid)
        try require(model.snapshot(after: .max)?.wallMask == nil, "Mask with no observed RGB showed a highlighted wall")
        model.update(data: data, pointCount: 4, sequence: 1, timestampNanoseconds: 1,
                     isWorldFrame: true, hasRgb: true, isProvisionalRgb: true)
        let first = model.snapshot(after: 0)!
        try require(first.coloredPointCount == 2 && first.pointCount == 4 && first.data == data,
                    "Display filtering modified stored map points")
        // A cumulative map retains previous colored points alongside new views.
        let accumulated = data + point((0, 0, 255), valid: 1)
        model.update(data: accumulated, pointCount: 5, sequence: 2, timestampNanoseconds: 2,
                     isWorldFrame: true, hasRgb: true, isProvisionalRgb: true)
        let next = model.snapshot(after: first.revision)!
        try require(next.coloredPointCount == 3 && next.data == accumulated,
                    "Earlier camera-colored points were discarded from cumulative snapshot")
        RunLoop.main.run(until: Date().addingTimeInterval(0.03))
        try require(model.coloredPointCount == 3 && model.pointCount == 5,
                    "Footer count disagrees with newest snapshot")
        model.clearProvisionalRgb()
        RunLoop.main.run(until: Date().addingTimeInterval(0.03))
        try require(model.coloredPointCount == 0 && model.pointCount == 0,
                    "Disconnected RGB count remained stale")
        model.update(data: data, pointCount: 4, sequence: 3, timestampNanoseconds: 3,
                     isWorldFrame: true, hasRgb: false)
        let ordinary = model.snapshot(after: 0)!
        try require(ordinary.coloredPointCount == 0 && ordinary.pointCount == 4 && ordinary.data == data,
                    "No-RGB map did not retain its geometry")
        model.setObservedRgbOnly(true)
        try require(model.snapshot(after: ordinary.revision)?.data.isEmpty == true,
                    "Controlled START kept an ordinary snapshot")
        let fixed = AtlasCameraSyncStatus(state: .disabled, continuous: false, ready: false,
            provisional: true, archiveError: false, offsetNanoseconds: 0, uncertaintyNanoseconds: 0,
            ageNanoseconds: 0, driftPpm: 0, validationCorrelation: 0, displayColored: 0,
            mapVoxels: 0, archiveColored: 0, displayDrops: 0, reason: "", timestampNanoseconds: 0)
        model.updateCameraSync(fixed)
        model.update(data: data, pointCount: 4, sequence: 4, timestampNanoseconds: 4,
                     isWorldFrame: true, hasRgb: true, isProvisionalRgb: true)
        let mixed = model.snapshot(after: 0)!
        try require(mixed.observedRgbOnly && mixed.coloredPointCount == 2 && mixed.pointCount == 4,
                    "Explicitly authorized fixed-offset session did not use strict display on a mixed map")
        model.clearProvisionalRgb()
        model.update(data: data, pointCount: 4, sequence: 4, timestampNanoseconds: 4,
                     isWorldFrame: true, hasRgb: true, isProvisionalRgb: true)
        try require(model.snapshot(after: mixed.revision)?.data.isEmpty == true,
                    "Reconnect reused previous permission, including same-sequence replay")
        model.updateCameraSync(fixed)
        model.setObservedRgbOnly(true)
        model.update(data: data, pointCount: 4, sequence: 5, timestampNanoseconds: 5,
                     isWorldFrame: true, hasRgb: true, isProvisionalRgb: true)
        try require(model.snapshot(after: 0)?.data.isEmpty == true,
                    "A new RGB session reused the last clock state")
        model.setObservedRgbOnly(false)
        model.update(data: data, pointCount: 4, sequence: 6, timestampNanoseconds: 6)
        let manual = model.snapshot(after: 0)!
        try require(!manual.observedRgbOnly && manual.pointCount == 4 && !manual.hasRgb,
                    "Manual LiDAR viewer failed to restore the ordinary point cloud")
        print("PASS RGB-only default, explicit validity including true black, bounded counts and cumulative map payload")
    }
}
