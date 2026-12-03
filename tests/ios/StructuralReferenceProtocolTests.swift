import Foundation
import simd

private enum Failure: Error { case failed(String) }
private func require(_ value: @autoclosure () -> Bool, _ message: String) throws {
    if !value() { throw Failure.failed(message) }
}
private func write<T: FixedWidthInteger>(_ data: inout Data, _ offset: Int, _ value: T) {
    for i in 0..<MemoryLayout<T>.size { data[offset + i] = UInt8(truncatingIfNeeded: value >> (i * 8)) }
}

/// Independent wire bytes use a nontrivial origin and a 90-degree yaw rotation.
private func packet(stage: UInt16 = 2, rank: UInt32 = 1, sequence: UInt32 = 8,
                    timestamp: UInt64 = 42_000_000, message: String = "Mantén firme el bastón") -> Data {
    let text = Data(message.utf8)
    var bytes = Data(count: 32 + 128)
    write(&bytes, 0, UInt32(0x534C5441)); write(&bytes, 4, UInt16(1)); write(&bytes, 6, UInt16(2))
    write(&bytes, 8, UInt32(128 + text.count)); write(&bytes, 12, sequence); write(&bytes, 16, timestamp)
    write(&bytes, 24, UInt32(1)); write(&bytes, 28, UInt32(6)); write(&bytes, 32, UInt16(1))
    write(&bytes, 34, stage); write(&bytes, 36, UInt32(stage == 3 || stage == 4 ? 7 : 0))
    write(&bytes, 40, UInt32(7)); write(&bytes, 44, rank)
    write(&bytes, 48, Float(3.5).bitPattern); write(&bytes, 52, Float(8).bitPattern)
    write(&bytes, 56, Float(0.91).bitPattern); write(&bytes, 60, UInt32(text.count))
    let values: [Double] = [12.25, -6.75, 1.25, 0, 1, 0, -1, 0, 0, 0, 0, 1]
    for (i, value) in values.enumerated() { write(&bytes, 64 + i * 8, value.bitPattern) }
    bytes.append(text)
    return bytes
}
private func decode(_ bytes: Data) -> AtlasStructuralReferenceStatus? {
    guard let header = AtlasWireProtocol.decodeHeader(bytes) else { return nil }
    return AtlasWireProtocol.decodeStructuralReference(Data(bytes.dropFirst(32)), header: header)
}

private func aimPacket(target: SIMD3<Double>? = SIMD3(12.5, -6.25, 1.1)) -> Data {
    var bytes = Data(count: target == nil ? 48 : 72)
    write(&bytes, 0, UInt32(0x534C5441)); write(&bytes, 4, UInt16(1)); write(&bytes, 6, UInt16(2))
    write(&bytes, 8, UInt32(bytes.count-32)); write(&bytes, 12, UInt32(9)); write(&bytes, 16, UInt64(42_000_000))
    write(&bytes, 24, UInt32(1)); write(&bytes, 28, UInt32(8)); write(&bytes, 32, UInt16(1))
    bytes[34] = 1; bytes[35] = target == nil ? 0 : 1
    write(&bytes, 36, UInt32(8)); write(&bytes, 40, UInt32(8)); write(&bytes, 44, UInt32(2))
    if let target { for i in 0..<3 { write(&bytes, 48+i*8, target[i].bitPattern) } }
    return bytes
}

private func decodeAim(_ bytes: Data) -> AtlasReferenceGuidance? {
    guard let header = AtlasWireProtocol.decodeHeader(bytes) else { return nil }
    return AtlasWireProtocol.decodeReferenceGuidance(Data(bytes.dropFirst(32)), header: header)
}

@main
struct StructuralReferenceProtocolTests {
    static func main() throws {
        guard let status = decode(packet()) else { throw Failure.failed("Valid subtype6 rejected") }
        try require(status.compactInstruction == status.message, "Single-line legacy instructions were truncated")
        let twoLines = "Gira lentamente a la derecha.\nSegunda cara (2/3 vistas). Captura reanudada"
        try require(decode(packet(message: twoLines))?.compactInstruction == "Gira lentamente a la derecha." &&
                    decode(packet(message: twoLines))?.message == twoLines,
                    "Compact HUD hid the turn or discarded the capture details")
        try require(status.stage == .holding && status.referenceID == 0 && status.referenceCount == 7 &&
                    status.observabilityRank == 1 && status.heldSeconds == 3.5 && status.requiredSeconds == 8 &&
                    abs(status.wallProbability - 0.91) < 0.00001 && status.sequence == 8 &&
                    status.timestampNanoseconds == 42_000_000 && status.message == "Mantén firme el bastón" &&
                    status.origin == SIMD3<Double>(12.25, -6.75, 1.25) &&
                    status.axes == [SIMD3<Double>(0,1,0), SIMD3<Double>(-1,0,0), SIMD3<Double>(0,0,1)] &&
                    status.progress == 3.5 / 8, "Subtype6 offsets, UTF8, Double axes or progress changed")
        for stage in UInt16(0)...5 {
            try require(decode(packet(stage: stage))?.stage.rawValue == stage, "Valid stage rejected")
        }
        for stage: UInt16 in [0, 1, 5] {
            try require(decode(packet(stage: stage))?.progress == 0, "Inactive hold displayed stale progress")
        }
        for stage: UInt16 in [3, 4] {
            try require(decode(packet(stage: stage))?.progress == 1, "Saved/revisited reference was not complete")
        }
        let blocked = decode(packet(stage: 1))!
        try require(!blocked.hasVisibleFrame && !blocked.isBuilding && blocked.markerLabel == nil &&
                    blocked.title == "Superficie detectada",
                    "An ineligible surface advertised an active capture or rendered a marker")
        var candidateBytes = packet(stage: 1)
        write(&candidateBytes, 36, UInt32(8))
        let candidate = decode(candidateBytes)!
        let confirmed = decode(packet(stage: 3, rank: 3))!
        let revisited = decode(packet(stage: 4, rank: 3))!
        try require(candidate.isBuilding && status.isBuilding && !confirmed.isBuilding,
                    "Creation appearance applied outside candidate/holding")
        try require(candidate.markerColor == SIMD4<Float>(1, 0.2, 0.85, 1) &&
                    candidate.markerColor == status.markerColor && status.markerColor != confirmed.markerColor,
                    "New reference did not have a distinct, consistent magenta marker")
        try require(confirmed.markerColor == revisited.markerColor &&
                    decode(packet(stage: 3, rank: 1))!.markerColor != confirmed.markerColor,
                    "Revisit lost saved color or partial reference claimed full appearance")
        try require(revisited.title == "Referencia reobservada", "Revisit incorrectly asks for a future observation")
        try require(decode(packet(stage: 3))?.title == "Referencia parcial guardada", "Rank1 advertised full reference")
        try require(decode(packet(stage: 3, rank: 3))?.title == "Referencia local guardada", "Rank3 title changed")
        var identified = packet(stage: 2, rank: 2)
        write(&identified, 36, UInt32(8))
        let active = decode(identified)!
        try require(active.title == "Captando Ref. 8" && active.markerLabel == "Ref. 8",
                    "HUD and marker failed to identify the active candidate")
        write(&identified, 34, UInt16(1))
        let paused = decode(identified)!
        try require(paused.title == "Ref. 8 en pausa" && paused.progress == active.progress &&
                    paused.hasVisibleFrame && paused.origin == active.origin && paused.markerLabel == active.markerLabel,
                    "pause erased the measured time or moved the active marker")
        write(&identified, 34, UInt16(2)); write(&identified, 36, UInt32(6))
        try require(decode(identified)?.title == "Ampliando Ref. 6",
                    "upgrade advertised a new reference")
        let size = CGSize(width: 300, height: 200)
        var projection = matrix_identity_float4x4
        // Same map-to-view axes as Metal. Move the known marker into a
        // noncentral visible location and assert UIKit's downward screen Y.
        projection.columns.3 = SIMD4(-6.5, -0.75, 12.75, 1)
        let anchor = active.markerAnchor(viewProjection: projection, worldScale: 1, viewport: size)
        try require(anchor?.x == 187.5 && anchor?.y == 50, "map ID did not project onto the measured marker")
        guard let guidance = decodeAim(aimPacket()), let guided = active.accepting(guidance) else {
            throw Failure.failed("Measured aim did not match Ref. 8")
        }
        let aim = guided.aimAnchor(viewProjection: projection, worldScale: 1, viewport: size)
        try require(guidance.secondaryViews == 2 && guidance.kind == .secondWall && aim?.x == 112.5 &&
                    abs((aim?.y ?? 0)-65) < 0.001, "Measured aim projected onto the anchor or from the wrong axes")
        try require(paused.accepting(guidance) == nil && confirmed.accepting(guidance) == nil,
                    "Stale aim appeared on a pause or different reference")
        var promoted = packet(stage: 3, rank: 3)
        write(&promoted, 36, UInt32(8))
        try require(decode(promoted)?.accepting(guidance) == nil,
                    "A complete verified reference kept requesting a missing surface")
        try require(active.accepting(decodeAim(aimPacket(target: nil))!)?.guidance?.target == nil &&
                    active.guidance == nil, "Generic direction or legacy status fabricated an aim point")
        for (offset, value) in [(4,UInt32(2)), (36,UInt32(0)), (44,UInt32(4))] {
            var invalid = aimPacket(); write(&invalid, offset, value)
            try require(decodeAim(invalid) == nil, "Invalid aim field accepted at offset \(offset)")
        }
        var stale = aimPacket(); write(&stale, 40, UInt32(7))
        try require(active.accepting(decodeAim(stale)!) == nil, "Old capture sequence changed aim in same sector")
        try require(decodeAim(aimPacket(target: SIMD3(.nan,0,0))) == nil &&
                    decodeAim(aimPacket(target: SIMD3(1e200,0,0))) == nil, "Invalid or unrenderable aim coordinate accepted")
        projection.columns.3.z = 5
        try require(guided.aimAnchor(viewProjection: projection, worldScale: 1, viewport: size) == nil,
                    "Behind-camera target remained visible")
        try require(active.markerAnchor(viewProjection: projection, worldScale: 1, viewport: size) == nil,
                    "map ID appeared for a clipped or behind-camera marker")
        try require(decode(packet(stage: 0, rank: 0))?.hasVisibleFrame == false, "Searching rendered an anchor")
        try require(decode(packet(stage: 5, timestamp: 0))?.isDisabled == true, "Disabled guide did not hide")
        try require(decode(packet(message: String(repeating: "á", count: 256))) != nil, "512 UTF8 bytes rejected")
        try require(decode(packet(message: String(repeating: "á", count: 257))) == nil, "Message cap counted chars not bytes")
        let good = packet()
        for (offset, value) in [(4, UInt16(2)), (6, 10), (32, 2), (34, 6)] {
            var invalid = good; write(&invalid, offset, value)
            try require(decode(invalid) == nil, "Invalid header/body version, type or stage accepted")
        }
        for (offset, value) in [(24, UInt32(2)), (28, 5), (44, 4), (60, 512), (8, 127)] {
            var invalid = good; write(&invalid, offset, value)
            try require(decode(invalid) == nil, "Invalid counts, rank, subtype or size accepted")
        }
        for offset in [48, 52] {
            for value: Float in [-0.1, .nan, .infinity] {
                var invalid = good; write(&invalid, offset, value.bitPattern)
                try require(decode(invalid) == nil, "Invalid hold interval accepted")
            }
        }
        for value: Float in [-0.1, 1.1, .nan, .infinity] {
            var invalid = good; write(&invalid, 56, value.bitPattern)
            try require(decode(invalid) == nil, "Invalid NN probability accepted")
        }
        for (offset, value) in [(64, Double.nan), (64, Double.infinity), (64, 1e300),
                                (88, 1.0), (144, 1.0), (152, -1.0)] {
            var invalid = good; write(&invalid, offset, value.bitPattern)
            try require(decode(invalid) == nil, "Nonfinite/unrenderable origin or invalid axis basis accepted")
        }
        for offset in [36, 40, 44] {
            var invalid = packet(stage: 3); write(&invalid, offset, UInt32(0))
            try require(decode(invalid) == nil, "Confirmed frame without ID/count/rank accepted")
        }
        var invalid = good; write(&invalid, 52, Float(0).bitPattern)
        try require(decode(invalid) == nil, "Holding with no required interval accepted")
        invalid = good; invalid[invalid.count - 1] = 255
        try require(decode(invalid) == nil, "Malformed UTF8 accepted")
        try require(decode(Data(good.dropLast())) == nil, "Truncated body accepted")
        invalid = good; invalid.append(0)
        try require(decode(invalid) == nil, "Trailing bytes accepted")
        var beyond = good; write(&beyond, 48, Float(9).bitPattern)
        try require(decode(beyond)?.progress == 1, "Completed progress was not clamped")
        print("PASS subtype6 strict length, enums, values, UTF8, Float64 map frame and partial-reference wording")

        var ordering = AtlasStructuralReferenceOrdering()
        try require(ordering.accept(status), "Initial reference rejected")
        try require(!ordering.accept(status), "Duplicate status revived expired reference")
        try require(!ordering.accept(decode(packet(sequence: 100, timestamp: 41_000_000))!), "Old source timestamp accepted")
        try require(ordering.accept(decode(packet(sequence: 9))!), "New status for same source timestamp rejected")
        try require(!ordering.accept(decode(packet(sequence: 8))!), "Reordered status accepted")
        ordering.invalidate(at: 43_000_000)
        try require(!ordering.accept(decode(packet(sequence: 10, timestamp: 43_000_000))!), "Loss-of-tracking fence accepted old frame")
        try require(ordering.accept(decode(packet(sequence: 11, timestamp: 44_000_000))!), "New frame after recovery rejected")
        ordering.reset()
        try require(ordering.accept(decode(packet(sequence: UInt32.max, timestamp: 1))!), "Reconnect did not reset ordering")
        try require(ordering.accept(decode(packet(sequence: 0, timestamp: 1))!), "Sequence wrap rejected")
        try require(!ordering.accept(decode(packet(sequence: UInt32.max, timestamp: 1))!), "Old wrapped sequence accepted")
        print("PASS duplicate/reordered/source-old statuses, invalidation, reconnect and sequence wrap")

        if CommandLine.arguments.count > 1 {
            let fixture = try Data(contentsOf: URL(fileURLWithPath: CommandLine.arguments[1]))
            guard let fixtureStatus = decode(fixture) else { throw Failure.failed("C++ fixture rejected") }
            try require(fixtureStatus.stage == .confirmed && fixtureStatus.referenceID == 2 &&
                        fixtureStatus.referenceCount == 3 && fixtureStatus.observabilityRank == 3 &&
                        fixtureStatus.origin == SIMD3<Double>(-2, 1, 3) &&
                        fixtureStatus.axes == [SIMD3<Double>(1,0,0), SIMD3<Double>(0,1,0), SIMD3<Double>(0,0,1)] &&
                        fixtureStatus.heldSeconds == 8 && fixtureStatus.requiredSeconds == 8 &&
                        fixtureStatus.wallProbability == 0.75 && fixtureStatus.sequence == 7 &&
                        fixtureStatus.timestampNanoseconds == 9_876_543_210 &&
                        fixtureStatus.message == "Referencia guardada", "C++/Swift field layout mismatch")
            print("PASS C++ fixture: stage\(fixtureStatus.stage.rawValue), rank\(fixtureStatus.observabilityRank), id\(fixtureStatus.referenceID)")
        }
    }
}
