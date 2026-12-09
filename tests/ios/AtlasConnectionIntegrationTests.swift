import Foundation
import Network

// Rendering is outside this network test. The production connection, address
// parser, ATLS decoder, point-cloud and geometry models are compiled unchanged.

private enum Failure: Error { case failed(String) }

private func require(_ value: @autoclosure () -> Bool, _ message: String) throws {
    if !value() { throw Failure.failed(message) }
}

private func waitUntil(_ message: String, timeout: TimeInterval = 6,
                       _ predicate: () -> Bool) throws {
    let deadline = ProcessInfo.processInfo.systemUptime + timeout
    while !predicate() {
        guard ProcessInfo.processInfo.systemUptime < deadline else { throw Failure.failed(message) }
        RunLoop.main.run(until: Date().addingTimeInterval(0.01))
    }
}

private func observeFor(_ duration: TimeInterval, _ predicate: () -> Bool, _ message: String) throws {
    let deadline = ProcessInfo.processInfo.systemUptime + duration
    while ProcessInfo.processInfo.systemUptime < deadline {
        try require(predicate(), message)
        RunLoop.main.run(until: Date().addingTimeInterval(0.01))
    }
    try require(predicate(), message)
}

private func writeInteger<T: FixedWidthInteger>(_ data: inout Data, at offset: Int, _ value: T) {
    for index in 0..<MemoryLayout<T>.size {
        data[offset + index] = UInt8(truncatingIfNeeded: value >> (index * 8))
    }
}

// Independently assembled little-endian ATLS bytes, not the client's decoder.
// Each TCP session gets a unique acceptedScans count and message.
private func telemetry(_ session: Int, fatalReason: String? = nil) -> Data {
    let message = Data((fatalReason ?? "loopback session \(session)").utf8)
    var frame = Data(count: 32 + 24)
    writeInteger(&frame, at: 0, UInt32(0x534C_5441))
    writeInteger(&frame, at: 4, UInt16(1))
    writeInteger(&frame, at: 6, UInt16(2))
    writeInteger(&frame, at: 8, UInt32(24 + message.count))
    writeInteger(&frame, at: 12, UInt32(session))
    writeInteger(&frame, at: 16, UInt64(session * 1_000_000))
    writeInteger(&frame, at: 24, UInt32(1))
    writeInteger(&frame, at: 28, UInt32(1))
    writeInteger(&frame, at: 32, UInt16(1))
    frame[34] = fatalReason == nil ? 2 : 3 // Tracking or lost.
    frame[35] = fatalReason == nil ? 0 : 1
    writeInteger(&frame, at: 36, UInt64(session))
    writeInteger(&frame, at: 44, UInt64(0))
    writeInteger(&frame, at: 52, UInt32(message.count))
    frame.append(message)
    return frame
}

private func pointFrame(flags: UInt32, sequence: UInt32) -> Data {
    var frame = Data(count: 48)
    writeInteger(&frame, at: 0, UInt32(0x534C_5441))
    writeInteger(&frame, at: 4, UInt16(1))
    writeInteger(&frame, at: 6, UInt16(10))
    writeInteger(&frame, at: 8, UInt32(16))
    writeInteger(&frame, at: 12, sequence)
    writeInteger(&frame, at: 16, UInt64(sequence) * 1_000_000)
    writeInteger(&frame, at: 24, UInt32(1))
    writeInteger(&frame, at: 28, flags)
    writeInteger(&frame, at: 32, Float(1).bitPattern)
    frame[44] = 220; frame[45] = 120; frame[46] = 40; frame[47] = 1
    return frame
}

private func emptyWorldCloud(sequence: UInt32) -> Data {
    var frame = Data(pointFrame(flags: 1, sequence: sequence).prefix(32))
    writeInteger(&frame, at: 8, UInt32(0))
    writeInteger(&frame, at: 24, UInt32(0))
    return frame
}

private func wallMaskFrame(cloud: UInt32, reference: UInt32, referenceTimestamp: UInt64) -> Data {
    var frame = Data(count: 57)
    writeInteger(&frame, at: 0, UInt32(0x534C5441))
    writeInteger(&frame, at: 4, UInt16(1)); writeInteger(&frame, at: 6, UInt16(2))
    writeInteger(&frame, at: 8, UInt32(25)); writeInteger(&frame, at: 12, cloud - 1)
    writeInteger(&frame, at: 16, UInt64(cloud) * 1_000_000)
    writeInteger(&frame, at: 24, UInt32(1)); writeInteger(&frame, at: 28, UInt32(9))
    writeInteger(&frame, at: 32, UInt16(1)); writeInteger(&frame, at: 36, cloud)
    writeInteger(&frame, at: 40, reference); writeInteger(&frame, at: 48, referenceTimestamp)
    frame[56] = 1
    return frame
}

private func slamPoseFrame(sequence: UInt32, timestamp: UInt64, x: Double) -> Data {
    var frame = Data(count: 32 + 40)
    writeInteger(&frame, at: 0, UInt32(0x534C_5441))
    writeInteger(&frame, at: 4, UInt16(1)); writeInteger(&frame, at: 6, UInt16(2))
    writeInteger(&frame, at: 8, UInt32(40)); writeInteger(&frame, at: 12, sequence)
    writeInteger(&frame, at: 16, timestamp); writeInteger(&frame, at: 24, UInt32(1))
    writeInteger(&frame, at: 28, UInt32(5)); writeInteger(&frame, at: 32, UInt16(1))
    writeInteger(&frame, at: 34, UInt16(3)); writeInteger(&frame, at: 48, x.bitPattern)
    return frame
}

private func loopRevision(_ revision: UInt64) -> Data {
    var frame = Data(count: 60)
    writeInteger(&frame, at: 0, UInt32(0x534C_5441))
    writeInteger(&frame, at: 4, UInt16(1)); writeInteger(&frame, at: 6, UInt16(2))
    writeInteger(&frame, at: 8, UInt32(28)); writeInteger(&frame, at: 12, UInt32(50))
    writeInteger(&frame, at: 16, UInt64(50_000_000)); writeInteger(&frame, at: 24, UInt32(1))
    writeInteger(&frame, at: 28, UInt32(7)); writeInteger(&frame, at: 32, UInt16(1))
    writeInteger(&frame, at: 34, UInt16(1)); writeInteger(&frame, at: 36, revision)
    writeInteger(&frame, at: 44, revision)
    return frame
}

private func cameraSyncFrame(state: UInt8 = 2, flags: UInt8 = 7, message: String = "motion match") -> Data {
    let reason = Data(message.utf8)
    var frame = Data(count: 32 + 80)
    writeInteger(&frame, at: 0, UInt32(0x534C_5441))
    writeInteger(&frame, at: 4, UInt16(1)); writeInteger(&frame, at: 6, UInt16(2))
    writeInteger(&frame, at: 8, UInt32(80 + reason.count))
    writeInteger(&frame, at: 12, UInt32(44)); writeInteger(&frame, at: 16, UInt64(123456789))
    writeInteger(&frame, at: 24, UInt32(1)); writeInteger(&frame, at: 28, UInt32(4))
    writeInteger(&frame, at: 32, UInt16(1)); frame[34] = state; frame[35] = flags
    writeInteger(&frame, at: 36, UInt64(bitPattern: -1234567890123))
    writeInteger(&frame, at: 44, UInt64(16_667_000)); writeInteger(&frame, at: 52, UInt64(250_000_000))
    writeInteger(&frame, at: 60, Double(-3.5).bitPattern)
    writeInteger(&frame, at: 68, Double(0.985).bitPattern)
    writeInteger(&frame, at: 76, UInt64(300)); writeInteger(&frame, at: 84, UInt64(1000))
    writeInteger(&frame, at: 92, UInt64(450)); writeInteger(&frame, at: 100, UInt64(12))
    writeInteger(&frame, at: 108, UInt32(reason.count)); frame.append(reason)
    return frame
}

private func referenceFrame(sequence: UInt32, timestamp: UInt64? = nil, stage: UInt16 = 2,
                            id: UInt32 = 0, message: String = "") -> Data {
    let reason = Data(message.utf8)
    var frame = Data(count: 32 + 128)
    writeInteger(&frame, at: 0, UInt32(0x534C5441)); writeInteger(&frame, at: 4, UInt16(1))
    writeInteger(&frame, at: 6, UInt16(2)); writeInteger(&frame, at: 8, UInt32(128 + reason.count))
    writeInteger(&frame, at: 12, sequence)
    writeInteger(&frame, at: 16, timestamp ?? UInt64(sequence) * 1_000_000)
    writeInteger(&frame, at: 24, UInt32(1)); writeInteger(&frame, at: 28, UInt32(6))
    writeInteger(&frame, at: 32, UInt16(1)); writeInteger(&frame, at: 34, stage)
    writeInteger(&frame, at: 36, id)
    writeInteger(&frame, at: 44, UInt32(1))
    writeInteger(&frame, at: 48, Float(4).bitPattern); writeInteger(&frame, at: 52, Float(8).bitPattern)
    writeInteger(&frame, at: 56, Float(0.9).bitPattern)
    for offset in [88, 120, 152] { writeInteger(&frame, at: offset, Double(1).bitPattern) }
    writeInteger(&frame, at: 60, UInt32(reason.count)); frame.append(reason)
    return frame
}

private func aimFrame(referenceSequence: UInt32, id: UInt32) -> Data {
    var frame = Data(count: 72)
    writeInteger(&frame, at: 0, UInt32(0x534C5441)); writeInteger(&frame, at: 4, UInt16(1))
    writeInteger(&frame, at: 6, UInt16(2)); writeInteger(&frame, at: 8, UInt32(40))
    writeInteger(&frame, at: 12, referenceSequence + 1); writeInteger(&frame, at: 16, UInt64(referenceSequence) * 1_000_000)
    writeInteger(&frame, at: 24, UInt32(1)); writeInteger(&frame, at: 28, UInt32(8))
    writeInteger(&frame, at: 32, UInt16(1)); frame[34] = 1; frame[35] = 1
    writeInteger(&frame, at: 36, id); writeInteger(&frame, at: 40, referenceSequence)
    writeInteger(&frame, at: 44, UInt32(2))
    for (i, value) in [1.25, -2.5, 0.75].enumerated() { writeInteger(&frame, at: 48+i*8, value.bitPattern) }
    return frame
}

private func testReferenceLifecycle(_ server: LoopbackServer, _ client: AtlasConnection,
                                   _ cloud: PointCloudModel) throws {
    server.send(referenceFrame(sequence: 100, id: 8, message: "Gira a la derecha para completar la segunda pared."), to: 2)
    try waitUntil("Reference status did not publish during tracking") { client.structuralReferenceStatus?.sequence == 100 }
    server.send(aimFrame(referenceSequence: 100, id: 8), to: 2)
    try waitUntil("Measured aim did not reach the current card") {
        client.structuralReferenceStatus?.guidance?.target == SIMD3<Double>(1.25, -2.5, 0.75)
    }
    server.send(referenceFrame(sequence: 101, id: 8), to: 2)
    try waitUntil("New reference kept old aim") {
        client.structuralReferenceStatus?.sequence == 101 && client.structuralReferenceStatus?.guidance == nil
    }
    server.send(aimFrame(referenceSequence: 100, id: 8), to: 2)
    try observeFor(0.08, { client.structuralReferenceStatus?.guidance == nil }, "Old target revived for the same ID")
    server.send(referenceFrame(sequence: 100), to: 2)
    try observeFor(0.08, { client.structuralReferenceStatus?.sequence == 101 }, "Old status replaced current reference")

    var lost = telemetry(102); lost[34] = 3
    server.send(lost, to: 2)
    try waitUntil("Tracking loss retained reference guide") { client.slamStatus?.state == .lost && client.structuralReferenceStatus == nil }
    server.send(referenceFrame(sequence: 103), to: 2)
    try observeFor(0.08, { client.structuralReferenceStatus == nil }, "Reference revived while tracking lost")
    let pause = "Retoma el sector dentro de 15 s"
    server.send(referenceFrame(sequence: 104, timestamp: 102_000_000, stage: 5, id: 8, message: pause), to: 2)
    try waitUntil("Tracking loss dropped candidate identity, progress or reason") {
        guard let guide = client.structuralReferenceStatus else { return false }
        return guide.title == "Ref. 8 en pausa" && guide.progress == 0.5 && guide.message == pause &&
            guide.isBuilding && !guide.hasVisibleFrame && guide.markerLabel == nil
    }
    server.send(lost, to: 2)
    try observeFor(0.08, { client.structuralReferenceStatus?.referenceID == 8 }, "Repeated loss erased the paused card")
    server.send(referenceFrame(sequence: 105, timestamp: 102_000_000, stage: 5), to: 2)
    try waitUntil("A suspended notice without an ID kept the old candidate") { client.structuralReferenceStatus == nil }
    server.send(referenceFrame(sequence: 106, timestamp: 102_000_000, stage: 5, id: 8), to: 2)
    try waitUntil("Fresh paused status did not publish") { client.structuralReferenceStatus?.referenceID == 8 }
    server.send(telemetry(103, fatalReason: "fatal"), to: 2)
    try waitUntil("Fatal status retained the paused card") { client.slamStatus?.fatalError == true && client.structuralReferenceStatus == nil }
    server.send(referenceFrame(sequence: 107, timestamp: 103_000_000, stage: 5, id: 8), to: 2)
    server.send(referenceFrame(sequence: 108, timestamp: 0, stage: 5), to: 2)
    try observeFor(0.08, { client.structuralReferenceStatus == nil }, "Paused status returned after a fatal stop")
    server.send(telemetry(104), to: 2)
    try waitUntil("Tracking did not recover") { client.slamStatus?.acceptedScans == 104 }
    server.send(referenceFrame(sequence: 102), to: 2)
    try observeFor(0.08, { client.structuralReferenceStatus == nil }, "Old geometry job crossed tracking-loss fence")
    server.send(referenceFrame(sequence: 105), to: 2)
    try waitUntil("Reference did not recover after new tracked evidence") { client.structuralReferenceStatus?.sequence == 105 }
    server.send(referenceFrame(sequence: 106, stage: 6), to: 2)
    try waitUntil("Malformed reference retained previous frame") { client.structuralReferenceStatus == nil }
    server.send(referenceFrame(sequence: 107), to: 2)
    try waitUntil("Reference did not recover after invalid packet") { client.structuralReferenceStatus?.sequence == 107 }
    server.send(pointFrame(flags: 0, sequence: 108), to: 2)
    try waitUntil("Sensor-frame cloud retained a map reference") { cloud.sequence == 108 && client.structuralReferenceStatus == nil }
    server.send(referenceFrame(sequence: 109), to: 2)
    try observeFor(0.08, { client.structuralReferenceStatus == nil }, "Map reference appeared over sensor-frame cloud")
    server.send(pointFrame(flags: 7, sequence: 110), to: 2)
    server.send(referenceFrame(sequence: 111), to: 2)
    try waitUntil("World-frame reference did not resume") { client.structuralReferenceStatus?.sequence == 111 }
    try waitUntil("Stalled stream kept current reference after expiry", timeout: 5) { client.structuralReferenceStatus == nil }
    server.send(referenceFrame(sequence: 111), to: 2)
    try observeFor(0.08, { client.structuralReferenceStatus == nil }, "Duplicate packet revived expired reference")
    server.send(referenceFrame(sequence: 112), to: 2)
    try waitUntil("Fresh reference after expiry did not publish") { client.structuralReferenceStatus?.sequence == 112 }
    // Wait until the first timer has fired: it must not erase a later publication.
    try observeFor(0.12, { client.structuralReferenceStatus?.sequence == 112 }, "Old expiry timer cleared fresh reference")
    server.send(emptyWorldCloud(sequence: 113), to: 2)
    try waitUntil("An empty ordinary world map retained a reference") {
        cloud.sequence == 113 && client.structuralReferenceStatus == nil
    }
    print("PASS TCP reference lifecycle: tracking loss, ordering, invalid data, map frame, stale expiry and fresh recovery")
}

private func testCameraSyncMetadata() throws {
    func decode(_ frame: Data) -> AtlasCameraSyncStatus? {
        guard let header = AtlasWireProtocol.decodeHeader(frame) else { return nil }
        return AtlasWireProtocol.decodeCameraSyncStatus(Data(frame.dropFirst(32)), header: header)
    }
    let packet = cameraSyncFrame(message: "correlación reservada")
    guard let status = decode(packet) else { throw Failure.failed("Valid camera sync status rejected") }
    try require(status.state == .synchronized && status.ready && status.continuous && status.provisional
                && !status.archiveError && status.offsetNanoseconds == -1234567890123
                && status.uncertaintyNanoseconds == 16_667_000 && status.ageNanoseconds == 250_000_000
                && status.driftPpm == -3.5 && status.validationCorrelation == 0.985
                && status.displayColored == 300 && status.mapVoxels == 1000
                && status.archiveColored == 450 && status.displayDrops == 12
                && status.reason == "correlación reservada", "Camera sync field layout mismatch")
    var waiting = cameraSyncFrame(state: 1, flags: 5)
    writeInteger(&waiting, at: 44, UInt64.max); writeInteger(&waiting, at: 52, UInt64.max)
    try require(decode(waiting)?.uncertaintyNanoseconds == UInt64.max, "Waiting unknown uncertainty rejected")
    try require(decode(cameraSyncFrame(state: 5, flags: 13))?.archiveError == true, "Archive error bit lost")
    try require(decode(cameraSyncFrame(message: String(repeating: "x", count: 512))) != nil,
                "Maximum reason size rejected")
    try require(decode(cameraSyncFrame(message: String(repeating: "x", count: 513))) == nil,
                "Oversized reason accepted")
    for (offset, value) in [(34, UInt8(6)), (35, UInt8(16)), (32, UInt8(2))] {
        var invalid = packet; invalid[offset] = value
        try require(decode(invalid) == nil, "Invalid state/flags/version accepted")
    }
    try require(decode(cameraSyncFrame(state: 1, flags: 7)) == nil, "Waiting state advertised ready")
    for value in [Double.nan, Double.infinity, 1.1, -1.1] {
        var invalid = packet; writeInteger(&invalid, at: 68, value.bitPattern)
        try require(decode(invalid) == nil, "Invalid validation correlation accepted")
    }
    var invalid = packet; writeInteger(&invalid, at: 60, Double.nan.bitPattern)
    try require(decode(invalid) == nil, "Nonfinite drift accepted")
    invalid = packet; writeInteger(&invalid, at: 108, UInt32(900))
    try require(decode(invalid) == nil, "Reason byte count mismatch accepted")
    invalid = packet; invalid[invalid.count - 1] = 255
    try require(decode(invalid) == nil, "Invalid UTF8 reason accepted")
    invalid = packet; writeInteger(&invalid, at: 28, UInt32(2))
    try require(decode(invalid) == nil, "Geometry subtype confused with camera sync")
    invalid = packet; writeInteger(&invalid, at: 24, UInt32(0))
    try require(decode(invalid) == nil, "Invalid element count accepted")
    try require(decode(Data(packet.dropLast())) == nil, "Truncated status accepted")
}

private func testProvisionalMetadata() throws {
    try require(AtlasWireProtocol.cameraImageFlags(calibrationVerified: false, lensMatches: true, trackingNormal: true) == 6,
                "Lens agreement incorrectly certified provisional camera")
    try require(AtlasWireProtocol.cameraImageFlags(calibrationVerified: true, lensMatches: false, trackingNormal: true) == 2,
                "Mismatched lens remained verified or preview-eligible")
    try require(AtlasWireProtocol.cameraImageFlags(calibrationVerified: true, lensMatches: true, trackingNormal: false) == 5,
                "Tracking and calibration/lens bits were coupled")
    try require(AtlasWireProtocol.cameraImageFlags(calibrationVerified: true, lensMatches: true, trackingNormal: true) == 7,
                "Verified camera metadata changed")
    let model = PointCloudModel()
    let bytes = Data(repeating: 0, count: 16)
    model.update(data: bytes, pointCount: 1, sequence: 7, timestampNanoseconds: 1,
                 isWorldFrame: true, hasRgb: true, isProvisionalRgb: true)
    let first = model.snapshot(after: 0)!
    try require(first.isProvisionalRgb && first.hasRgb, "Provisional snapshot did not retain RGB metadata")
    model.clearProvisionalRgb() // Clear before queued UI publication executes.
    let cleared = model.snapshot(after: first.revision)!
    try require(cleared.pointCount == 0 && !cleared.isProvisionalRgb && !cleared.hasRgb,
                "Disconnected provisional pixels retained without their provenance")
    try observeFor(0.05, { !model.isProvisionalRgb && model.pointCount == 0 },
                   "Queued old publication resurrected disconnected provisional status")
    model.update(data: bytes, pointCount: 1, sequence: 7, timestampNanoseconds: 2,
                 isWorldFrame: true, hasRgb: false)
    try require(model.snapshot(after: cleared.revision)?.pointCount == 1,
                "Reconnected server reusing sequence7 failed to update renderer revision")
    try waitUntil("Ordinary cloud metadata did not publish") { model.pointCount == 1 }
    model.clearProvisionalRgb()
    try require(model.snapshot(after: 0)?.pointCount == 1, "Disconnect erased ordinary geometric map")
    for (world, rgb, count) in [(false, true, 1), (true, false, 1), (true, true, 0)] {
        model.update(data: count > 0 ? bytes : Data(), pointCount: count, sequence: 8,
                     timestampNanoseconds: 3, isWorldFrame: world, hasRgb: rgb, isProvisionalRgb: true)
        try require(model.snapshot(after: 0)?.isProvisionalRgb == false,
                    "Malformed/empty metadata advertised a provisional world RGB cloud")
    }
    print("PASS camera lens bit is independent; provisional model reset and same-sequence reconnect remain coherent")
}

private final class LoopbackServer {
    private let queue = DispatchQueue(label: "atlas.tests.loopback")
    private let listener: NWListener
    private var connections: [Int: NWConnection] = [:]
    private var accepted = 0
    private var closed = Set<Int>()
    private var readyPort: UInt16?
    private var lastError: String?

    init() throws {
        let parameters = NWParameters.tcp
        parameters.requiredLocalEndpoint = .hostPort(host: "127.0.0.1", port: .any)
        listener = try NWListener(using: parameters)
        listener.stateUpdateHandler = { [weak self] state in
            guard let self else { return }
            switch state {
            case .ready: self.readyPort = self.listener.port?.rawValue
            case let .failed(error): self.lastError = "Listener failed: \(error)"
            default: break
            }
        }
        listener.newConnectionHandler = { [weak self] connection in self?.accept(connection) }
        listener.start(queue: queue)
    }

    var port: UInt16? { queue.sync { readyPort } }
    var count: Int { queue.sync { accepted } }
    var error: String? { queue.sync { lastError } }
    func didClose(_ session: Int) -> Bool { queue.sync { closed.contains(session) } }

    private func accept(_ connection: NWConnection) {
        accepted += 1
        let session = accepted
        connections[session] = connection
        connection.stateUpdateHandler = { [weak self, weak connection] state in
            guard let self, let connection else { return }
            if case .ready = state {
                // Deliberately split a header across two sends, then leave an
                // incomplete next message in session 1 before its remote close.
                let frame = telemetry(session)
                connection.send(content: Data(frame.prefix(11)), completion: .contentProcessed { error in
                    if let error { self.lastError = "Header send failed: \(error)"; return }
                    var remainder = Data(frame.dropFirst(11))
                    if session == 1 { remainder.append(frame.prefix(9)) }
                    connection.send(content: remainder, completion: .contentProcessed { error in
                        if let error { self.lastError = "Telemetry send failed: \(error)" }
                    })
                })
                self.receive(on: connection, session: session)
            }
        }
        connection.start(queue: queue)
    }

    private func receive(on connection: NWConnection, session: Int) {
        connection.receive(minimumIncompleteLength: 1, maximumLength: 1024) { [weak self, weak connection] _, _, done, error in
            guard let self, let connection else { return }
            if done || error != nil { self.closed.insert(session) }
            else { self.receive(on: connection, session: session) }
        }
    }

    func close(_ session: Int) {
        queue.async { [weak self] in
            guard let connection = self?.connections[session] else { return }
            connection.send(content: nil, contentContext: .finalMessage, isComplete: true,
                            completion: .contentProcessed { _ in connection.cancel() })
        }
    }

    func send(_ data: Data, to session: Int) {
        queue.async { [weak self] in
            guard let self, let connection = self.connections[session] else { return }
            connection.send(content: data, completion: .contentProcessed { [weak self] error in
                if let error { self?.lastError = "Point frame send failed: \(error)" }
            })
        }
    }

    func stop() {
        queue.sync {
            listener.cancel()
            connections.values.forEach { $0.cancel() }
            connections.removeAll()
        }
    }
}

@main
struct AtlasConnectionIntegrationTests {
    static func main() throws {
        let recoveryStatus = AtlasSlamStatus(state: .lost, fatalError: false, acceptedScans: 12,
            rejectedScans: 3, message: "RECOVERING: looking for local match", timestampNanoseconds: 123)
        try require(recoveryStatus.isRecovering, "Nonfatal recovery status must be recognized")
        let fatalStatus = AtlasSlamStatus(state: .lost, fatalError: true, acceptedScans: 12,
            rejectedScans: 3, message: "RECOVERING: stale message", timestampNanoseconds: 123)
        try require(!fatalStatus.isRecovering, "Fatal errors must never look recoverable")
        try testProvisionalMetadata()
        try testCameraSyncMetadata()
        let suiteName = "atlas.tests.connection.\(UUID().uuidString)"
        guard let preferences = UserDefaults(suiteName: suiteName) else {
            throw Failure.failed("Could not create isolated preferences")
        }
        defer { preferences.removePersistentDomain(forName: suiteName) }
        let server = try LoopbackServer()
        defer { server.stop() }
        try waitUntil("Loopback listener did not become ready (error: \(server.error ?? "none"))") {
            server.port != nil || server.error != nil
        }
        try require(server.error == nil, server.error ?? "Unknown listener error")
        guard let port = server.port else { throw Failure.failed("No loopback port") }
        let address = "127.0.0.1:\(port)"
        let cloud = PointCloudModel()
        let client = AtlasConnection(pointCloud: cloud, geometry: LiveGeometryModel(),
                                     preferences: preferences)
        defer { client.disconnect() }
        client.connect(host: address)
        try waitUntil("First ATLS telemetry did not arrive: \(client.statusText)") {
            client.isConnected && client.slamStatus?.acceptedScans == 1
        }
        try require(client.connectedHost == "127.0.0.1", "Resolved host was not published")
        try require(client.slamStatus?.state == .tracking, "Tracking telemetry was not decoded")
        try require(preferences.string(forKey: AtlasServerAddress.preferencesKey) == address,
                    "Working endpoint was not remembered in isolated preferences")
        print("PASS real TCP stream publishes independently encoded ATLS telemetry")

        server.close(1)
        try waitUntil("Client did not reconnect after remote EOF: \(client.statusText)") {
            server.count == 2 && client.isConnected && client.slamStatus?.acceptedScans == 2
        }
        try require(client.slamStatus?.message == "loopback session 2", "Stale stream data survived reconnect")
        try require(server.error == nil, server.error ?? "Unknown server error")
        print("PASS remote EOF reconnects and clears partial bytes from the previous session")

        server.send(pointFrame(flags: 7, sequence: 21), to: 2)
        try waitUntil("Provisional RGB stream flags did not reach visible model state") {
            cloud.sequence == 21 && cloud.isWorldFrame && cloud.hasRgb && cloud.isProvisionalRgb
        }
        try require(cloud.snapshot(after: 0)?.data.suffix(4) == Data([220, 120, 40, 1]),
                    "Packed RGB point bytes changed in the viewer")
        server.send(pointFrame(flags: 1, sequence: 22), to: 2)
        try waitUntil("Ordinary frame did not remove provisional RGB status") {
            cloud.sequence == 22 && !cloud.hasRgb && !cloud.isProvisionalRgb
        }
        server.send(pointFrame(flags: 4, sequence: 23), to: 2)
        try waitUntil("Standalone bit2 incorrectly advertised provisional world RGB") {
            cloud.sequence == 23 && !cloud.isWorldFrame && !cloud.hasRgb && !cloud.isProvisionalRgb
        }
        server.send(pointFrame(flags: 7, sequence: 24), to: 2)
        try waitUntil("Second provisional frame did not arrive") { cloud.sequence == 24 && cloud.isProvisionalRgb }
        print("PASS real TCP provisional RGB flag and packed colors; ordinary/invalid flags clear the notice state")

        server.send(loopRevision(1), to: 2)
        try waitUntil("Map revision left pre-correction coordinates visible") {
            client.liveLoopStatus?.loopCount == 1 && cloud.pointCount == 0
        }
        server.send(pointFrame(flags: 7, sequence: 51), to: 2)
        server.send(loopRevision(1) + cameraSyncFrame(), to: 2)
        try waitUntil("Repeated revision cleared the replacement map") {
            cloud.sequence == 51 && cloud.pointCount == 1 && client.cameraSyncStatus?.ready == true
        }

        server.send(cameraSyncFrame(flags: 15), to: 2)
        try waitUntil("Camera sync status did not reach the UI model") {
            client.cameraSyncStatus?.ready == true && client.cameraSyncStatus?.archiveError == true
        }
        try require(client.slamStatus?.acceptedScans == 2 && client.slamStatus?.state == .tracking,
                    "Camera sync replaced independent SLAM status")
        var badSync = cameraSyncFrame(); badSync[34] = 255
        server.send(badSync, to: 2)
        try waitUntil("Malformed camera status left a ready indication") { client.cameraSyncStatus == nil }
        server.send(cameraSyncFrame(), to: 2)
        try waitUntil("Camera sync did not recover after malformed status") { client.cameraSyncStatus?.ready == true }
        print("PASS camera sync and archive status remain independent of SLAM and clear on malformed updates")

        try testReferenceLifecycle(server, client, cloud)

        client.setObservedRgbOnly(true)
        server.send(pointFrame(flags: 1, sequence: 300) + pointFrame(flags: 7, sequence: 301), to: 2)
        try waitUntil("START did not clear the old geometry") { cloud.pointCount == 0 && cloud.observedRgbOnly }
        try observeFor(0.12, { cloud.pointCount == 0 }, "RGB became visible before a fresh synchronization")
        server.send(referenceFrame(sequence: 300, id: 9) + aimFrame(referenceSequence: 300, id: 9)
                    + emptyWorldCloud(sequence: 300), to: 2)
        server.send(slamPoseFrame(sequence: 301, timestamp: 300_000_000, x: 0)
                    + slamPoseFrame(sequence: 302, timestamp: 400_000_000, x: 0.5), to: 2)
        try waitUntil("No RGB coverage hid the current measured reference or trajectory") {
            guard let guide = client.structuralReferenceStatus else { return false }
            return guide.markerLabel == "Ref. 9" && guide.progress == 0.5 &&
                guide.guidance?.target == SIMD3<Double>(1.25, -2.5, 0.75) &&
                cloud.snapshotMotion(after: .max)?.trail.count == 2 && cloud.pointCount == 0
        }
        server.send(cameraSyncFrame() + pointFrame(flags: 7, sequence: 302), to: 2)
        try waitUntil("Synchronized RGB not drawn") { cloud.sequence == 302 && cloud.coloredPointCount == 1 }
        try require(client.structuralReferenceStatus?.markerLabel == "Ref. 9" &&
                    cloud.snapshotMotion(after: .max)?.trail.count == 2,
                    "Receiving valid RGB displaced the reference or trajectory")
        let wall = wallMaskFrame(cloud: 310, reference: 9, referenceTimestamp: 300_000_000)
        let rgb = pointFrame(flags: 7, sequence: 310)
        server.send(wall + rgb, to: 2)
        try waitUntil("Paired reference mask did not accompany the RGB cloud") { cloud.visibleWallMask?.referenceID == 9 }
        try require(cloud.snapshot(after: 0)?.data == Data(rgb.dropFirst(32)) &&
                    cloud.snapshot(after: 0)?.wallMask?.bits == Data([1]), "Reference tint changed the source RGB")
        let originalCloudRevision = cloud.snapshot(after: .max)?.cloudRevision
        server.send(referenceFrame(sequence: 311, id: 9), to: 2)
        try waitUntil("Reused ID with a newer observation kept the old sector highlighted") {
            cloud.visibleWallMask == nil && cloud.snapshot(after: .max)?.cloudRevision == originalCloudRevision
        }
        let resumed = wallMaskFrame(cloud: 316, reference: 9, referenceTimestamp: 311_000_000)
        server.send(resumed + pointFrame(flags: 7, sequence: 316), to: 2)
        try waitUntil("Current evidence with the reused ID was rejected") { cloud.visibleWallMask?.referenceID == 9 }
        server.send(referenceFrame(sequence: 312, stage: 1, id: 9), to: 2)
        try waitUntil("Pause did not restore source RGB without a new cloud") {
            cloud.visibleWallMask == nil && cloud.sequence == 316 && cloud.pointCount == 1
        }
        server.send(referenceFrame(sequence: 320, id: 10) + wall + rgb, to: 2)
        try waitUntil("New holding reference not received") { client.structuralReferenceStatus?.referenceID == 10 }
        try observeFor(0.10, { cloud.visibleWallMask?.referenceID == nil }, "Old mask reached the new reference")
        let freshMask = wallMaskFrame(cloud: 313, reference: 10, referenceTimestamp: 320_000_000)
        server.send(freshMask + pointFrame(flags: 7, sequence: 314), to: 2)
        try waitUntil("Mismatched cloud sequence not processed") { cloud.sequence == 314 }
        try require(cloud.visibleWallMask?.referenceID == nil, "Mask for a different point order was applied")
        server.send(freshMask + pointFrame(flags: 7, sequence: 313), to: 2)
        try waitUntil("New reference did not tint its own cloud") { cloud.visibleWallMask?.referenceID == 10 }
        server.send(referenceFrame(sequence: 321, stage: 3, id: 10), to: 2)
        try waitUntil("Saved reference did not restore original colors") {
            cloud.visibleWallMask?.referenceID == nil && cloud.sequence == 313
        }
        var noColor = pointFrame(flags: 7, sequence: 303)
        noColor[47] = 0
        server.send(noColor, to: 2)
        try waitUntil("An unobserved point remained on screen") { cloud.pointCount == 0 }
        server.send(cameraSyncFrame(state: 4, flags: 5) + pointFrame(flags: 7, sequence: 304), to: 2)
        try waitUntil("Missing reacquisition state") { client.cameraSyncStatus?.state == .reacquiring }
        try observeFor(0.12, { cloud.pointCount == 0 }, "RGB leaked through a clock reset")
        server.send(cameraSyncFrame() + pointFrame(flags: 0, sequence: 305) + pointFrame(flags: 1, sequence: 306), to: 2)
        try waitUntil("Transitional status did not reach UI") { client.cameraSyncStatus?.ready == true }
        try observeFor(0.12, { cloud.pointCount == 0 }, "Viewer fell back to raw or world reflectivity")
        server.send(pointFrame(flags: 7, sequence: 307), to: 2)
        try waitUntil("Fresh colored points after recovery were not drawn") { cloud.sequence == 307 && cloud.coloredPointCount == 1 }
        print("PASS controlled map only shows observed RGB, including startup, missing colors and sync reset")
        client.disconnect()
        try waitUntil("Deliberate disconnect did not close TCP / clear public state") {
            server.didClose(2) && !client.isConnected && client.statusText == "Desconectado"
                && client.connectedHost == nil && client.slamStatus == nil
                && client.cameraSyncStatus == nil
                && client.liveLoopStatus == nil
                && client.structuralReferenceStatus == nil
                && !cloud.isProvisionalRgb && !cloud.hasRgb && cloud.pointCount == 0
        }
        client.startBrowsingIfNeeded()
        client.startBrowsingIfNeeded()
        try observeFor(2.5, { server.count == 2 && !client.isConnected && client.statusText == "Desconectado" },
                       "View appearance restarted a deliberately disconnected connection")
        print("PASS explicit disconnect stays disconnected when the map view appears again")

        client.connect(host: address)
        try waitUntil("Explicit Connect did not resume after deliberate Disconnect") {
            server.count == 3 && client.isConnected && client.slamStatus?.acceptedScans == 3
        }
        server.send(referenceFrame(sequence: 4), to: 3)
        try waitUntil("Reconnect failed to reset structural reference ordering") {
            client.structuralReferenceStatus?.sequence == 4
        }
        server.close(3)
        try waitUntil("Remote close did not schedule a retry") {
            !client.isConnected && client.statusText.contains("Reintento")
        }
        client.disconnect()
        try waitUntil("Disconnect did not cancel retry intent") { client.statusText == "Desconectado" }
        client.startBrowsingIfNeeded()
        try observeFor(2.5, { server.count == 3 && !client.isConnected && client.statusText == "Desconectado" },
                       "A pending reconnect fired after explicit Disconnect")
        print("PASS explicit Connect resumes and Disconnect cancels an already scheduled retry")
        client.connect(host: address)
        try waitUntil("Final test connection did not open") {
            server.count == 4 && client.slamStatus?.acceptedScans == 4
        }
        let fatalReason = "Structural reference worker failed to read its model"
        server.send(telemetry(4, fatalReason: fatalReason), to: 4)
        try waitUntil("Original fatal reason did not reach the map view") {
            client.slamStatus?.fatalError == true && client.slamStatus?.message == fatalReason
        }
        server.stop()
        try waitUntil("Fatal server shutdown left the viewer connected") { !client.isConnected }
        try observeFor(2.5, { client.slamStatus?.message == fatalReason },
                       "Automatic reconnection erased the fatal capture reason")
        print("PASS original fatal capture reason remains visible after TCP shutdown and retries")
        try require(server.error == nil, server.error ?? "Unknown server error")
        print("AtlasConnectionIntegrationTests: metadata/model checks and5 real-network regressions passed")
    }
}
