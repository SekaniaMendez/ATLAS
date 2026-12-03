import Foundation

private enum Failure: Error { case failed(String) }
private func require(_ condition: @autoclosure () -> Bool, _ message: String) throws {
    if !condition() { throw Failure.failed(message) }
}
private func read<T: FixedWidthInteger>(_ data: Data, _ offset: Int, _: T.Type) -> T {
    (0..<MemoryLayout<T>.size).reduce(0) { $0 | (T(data[offset + $1]) << ($1 * 8)) }
}

@main
struct CameraMotionHistoryTests {
    static func testUplinkRaster() throws {
        for (sourceWidth, sourceHeight, width, height) in [
            (1920, 1440, 640, 480), (1920, 1080, 640, 360), (1080, 1920, 270, 480),
            (1921, 1000, 640, 333), (256, 256, 256, 256)
        ] {
            guard let raster = CameraUplinkRaster(sourceWidth: sourceWidth, sourceHeight: sourceHeight) else {
                throw Failure.failed("Valid source dimensions rejected")
            }
            try require(raster.width == width && raster.height == height, "Unexpected uplink size")
            try require(raster.scaleX == Double(width) / Double(sourceWidth)
                        && raster.scaleY == Double(height) / Double(sourceHeight),
                        "Intrinsics scaling differs from delivered raster")
        }
        try require(CameraUplinkRaster(sourceWidth: 0, sourceHeight: 480) == nil, "Empty raster accepted")
        let raster = CameraUplinkRaster(sourceWidth: 2, sourceHeight: 2)!
        // Two BGRA pixels per row and four bytes of padding. Keep the packet prefix intact.
        var source: [UInt8] = [10,20,30,255, 40,50,60,255, 255,255,255,255,
                               70,80,90,255, 0,0,0,255, 255,255,255,255]
        var packet = Data([1,2,3])
        let converted = source.withUnsafeMutableBytes { bytes in
            raster.appendRGB(fromBGRA: bytes.baseAddress!, rowBytes: 12, to: &packet)
        }
        try require(converted && packet == Data([1,2,3, 30,20,10, 60,50,40, 90,80,70, 0,0,0]),
                    "Wrong RGB ordering, row stride or metadata boundary")
        print("PASS RGB uplink dimensions, intrinsics scaling and packed RGB with padded input")
    }

    static func main() throws {
        try testUplinkRaster()
        var history = CameraMotionHistory()
        var received = Set<UInt64>()
        for i in 0..<120 {
            let time = UInt64(1_000_000_000 + i * 33_333_333)
            history.append(timestampNs: time, rotationXYZW: [0, 0, 0, 1], trackingNormal: true)
            // RGB is gated to 5 fps; all intermediate poses must still arrive.
            if i % 6 == 0 || i == 119 {
                let section = history.wireSection()
                let count = Int(read(section, 0, UInt32.self))
                try require(count == history.samples.count && section.count == 4 + 44 * count,
                            "v2 section length/count mismatch")
                var previous: UInt64 = 0
                for n in 0..<count {
                    let stamp = read(section, 4 + n * 44, UInt64.self)
                    try require(stamp > previous && stamp <= time, "timestamps are not ordered before image")
                    try require(time - stamp <= CameraMotionHistory.maximumAgeNs, "stale history retained")
                    try require(read(section, 4 + n * 44 + 32, UInt64.self) == Double(1).bitPattern,
                                "quaternion is not little-endian xyzw")
                    let tracking = read(section, 4 + n * 44 + 40, UInt32.self)
                    try require(tracking == (stamp == 1_000_000_000 ? 0 : 1), "initial tracking boundary missing")
                    received.insert(stamp); previous = stamp
                }
            }
        }
        try require(received.count == 120, "5fps upload lost full-rate poses")
        try require(history.samples.count <= 46, "1.5 second window is not bounded at30fps")

        history.reset()
        for i in 0..<100 {
            history.append(timestampNs: UInt64(10_000_000_000 + i * 16_666_667),
                           rotationXYZW: [0, 0, 1, 0], trackingNormal: true)
        }
        try require(history.samples.count == 64 && history.wireSection().count == 4 + 64 * 44,
                    "60fps history exceeded the64sample limit")
        let last = history.samples.last!.timestampNs
        history.append(timestampNs: last, rotationXYZW: [0, 0, 1, 0], trackingNormal: true)
        try require(history.samples.count == 64, "duplicate pose was appended")

        history.reset()
        history.append(timestampNs: 20, rotationXYZW: [0, 1, 0, 0], trackingNormal: true)
        history.append(timestampNs: 30, rotationXYZW: [0, 1, 0, 0], trackingNormal: true)
        try require(!history.samples[0].trackingNormal && history.samples[1].trackingNormal,
                    "world reset did not mark a derivative barrier")
        history.append(timestampNs: 40, rotationXYZW: [0, 1, 0, 0], trackingNormal: false)
        try require(!history.samples.last!.trackingNormal, "tracking loss was promoted to normal")
        history.append(timestampNs: 10, rotationXYZW: [0, 0, 0, 1], trackingNormal: true)
        try require(history.samples.count == 1 && !history.samples[0].trackingNormal,
                    "timestamp regression bridged clock epochs")
        for invalid in [[0.0, 0, 0, 0], [0.0, 0, 0, 2], [Double.nan, 0, 0, 1],
                        [Double.infinity, 0, 0, 1], [0.0, 1, 0]] {
            history.append(timestampNs: 50, rotationXYZW: invalid, trackingNormal: true)
            try require(history.samples.isEmpty, "invalid quaternion retained")
            history.append(timestampNs: 60, rotationXYZW: [0, 0, 0, 1], trackingNormal: true)
            try require(!history.samples[0].trackingNormal, "invalid pose did not break derivative history")
        }
        history.append(timestampNs: 0, rotationXYZW: [0, 0, 0, 1], trackingNormal: true)
        try require(history.samples.isEmpty && history.wireSection() == Data([0, 0, 0, 0]),
                    "zero timestamp accepted or empty v2 section malformed")
        print("CameraMotionHistoryTests: full-rate history through5fps gate, wire layout, bounds and reset barriers passed")
    }
}
