import Foundation

private func require(_ condition: @autoclosure () -> Bool, _ message: String) throws {
    if !condition() { throw NSError(domain: message, code: 1) }
}
private func append<T: FixedWidthInteger>(_ value: T, to data: inout Data) {
    for byte in 0..<MemoryLayout<T>.size { data.append(UInt8(truncatingIfNeeded: value >> (byte * 8))) }
}
private func put32(_ value: UInt32, _ offset: Int, _ data: inout Data) {
    for byte in 0..<4 { data[offset + byte] = UInt8(truncatingIfNeeded: value >> (byte * 8)) }
}
private func fixture(sequence: UInt32 = 42, count: Int = 1) -> (Data, AtlasMessageHeader) {
    var data = Data()
    append(UInt16(1), to: &data); append(UInt16(1), to: &data)
    append(UInt32(2), to: &data); append(UInt32(count), to: &data); append(UInt32(0), to: &data)
    for i in 0..<count {
        append(UInt32(i + 7), to: &data); append(UInt32(9), to: &data); append(UInt64(800), to: &data)
        for value: Float in [2, -3, 4, 0.01, 0.02, 0.03] { append(value.bitPattern, to: &data) }
    }
    return (data, AtlasMessageHeader(version: 1, type: .sensorStatus, payloadSize: data.count,
        sequence: sequence, timestampNanoseconds: 900, elementCount: count, flags: 3))
}

@main struct GnssControlProtocolTests {
    static func main() throws {
        let (payload, header) = fixture()
        guard let snapshot = AtlasWireProtocol.decodeControlPoints(payload, header: header) else {
            throw NSError(domain: "valid fixture rejected", code: 1)
        }
        try require(snapshot.coordinateFrame == .enuLocal && snapshot.points.count == 1, "frame/count")
        let point = snapshot.points[0]
        try require(point.id == 7 && point.rtkFixed && point.state == .accepted, "classification")
        try require(point.position == SIMD3(2,-3,4) && point.timestampNanoseconds == 800, "metric position/time")
        for length in [0, 15, payload.count - 1, payload.count + 1] {
            var bad = payload; if length < bad.count { bad = Data(bad.prefix(length)) } else { bad.append(0) }
            try require(AtlasWireProtocol.decodeControlPoints(bad, header: header) == nil, "invalid payload length")
        }
        for (offset, value): (Int, UInt32) in [(4,0), (8,2), (12,1), (16,0), (20,3), (20,32),
                                             (32,Float.nan.bitPattern), (44,Float(-1).bitPattern)] {
            var bad = payload; put32(value, offset, &bad)
            try require(AtlasWireProtocol.decodeControlPoints(bad, header: header) == nil, "invalid metadata accepted")
        }
        var badVersion = payload; badVersion[0] = 2
        try require(AtlasWireProtocol.decodeControlPoints(badVersion, header: header) == nil, "version")
        var (two, twoHeader) = fixture(count: 2); put32(7, 56, &two)
        try require(AtlasWireProtocol.decodeControlPoints(two, header: twoHeader) == nil, "duplicate IDs")
        let (empty, emptyHeader) = fixture(sequence: 44, count: 0)
        try require(AtlasWireProtocol.decodeControlPoints(empty, header: emptyHeader)?.points.isEmpty == true, "empty clear")
        let model = LiveGeometryModel()
        try require(model.updateControlPoints(snapshot), "model update")
        try require(!model.updateControlPoints(snapshot), "duplicate sequence")
        let generation = model.snapshotControlPoints(after: .max)!.generation
        model.clear(statusText: "No surfaces")
        try require(model.snapshotControlPoints(after: .max)?.points.count == 1, "surface layer incorrectly cleared controls")
        model.clearControlPoints()
        try require(model.snapshotControlPoints(after: generation)?.points.isEmpty == true, "control clear")
        try require(!model.updateControlPoints(snapshot), "old snapshot resurrected after clear")
        model.clearControlPoints(resetOrdering: true)
        try require(model.updateControlPoints(snapshot), "new connection ordering")
        try require(model.expireControlPoints(maximumAge: 0), "expiry")
        RunLoop.main.run(until: Date().addingTimeInterval(0.02))
        try require(model.controlPointCount == 0, "queued publication resurrected controls")
        if CommandLine.arguments.count > 1 {
            let bytes = try Data(contentsOf: URL(fileURLWithPath: CommandLine.arguments[1]))
            guard let cppHeader = AtlasWireProtocol.decodeHeader(Data(bytes.prefix(32))),
                  let cpp = AtlasWireProtocol.decodeControlPoints(Data(bytes.dropFirst(32)), header: cppHeader) else {
                throw NSError(domain: "C++ packet failed Swift decode", code: 1)
            }
            try require(cpp.points[0].id == 7 && cpp.points[0].position == SIMD3(2,-3,4), "C++ interoperability")
            var excessive = Data(bytes.prefix(32)); put32(10001, 24, &excessive)
            try require(AtlasWireProtocol.decodeHeader(excessive) == nil, "oversized header accepted")
        }
        print("GNSS native protocol/model: bounds, coordinates, classification, clears, ordering, expiry and C++ interoperability passed")
    }
}
