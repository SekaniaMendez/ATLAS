import Foundation
import simd

enum AtlasMessageType: UInt16 {
    case hello = 1
    case sensorStatus = 2
    case sensorWarning = 3
    case pointCloud = 10
    case slamPose = 11
    case control = 20
    case arkitPose = 30
}

enum AtlasStreamSourceKind: UInt8 {
    case unknown = 0
    case liveLidar = 1
    case recorded = 2
}

enum AtlasSensorWarningCode: UInt16 {
    case abruptAcceleration = 1
    case abruptRotation = 2
    case excessiveSpeed = 3
}

enum AtlasSensorWarningSeverity: UInt8 {
    case information = 0
    case caution = 1
    case critical = 2
}

struct AtlasSensorWarning {
    let sequence: UInt32
    let sensorID: UInt32
    let timestampNanoseconds: UInt64
    let code: AtlasSensorWarningCode
    let severity: AtlasSensorWarningSeverity
    let measuredValue: Float
    let threshold: Float
}

enum AtlasSlamTrackingState: UInt8 {
    case uninitialized = 0
    case initializing = 1
    case tracking = 2
    case lost = 3

    var title: String {
        switch self {
        case .uninitialized: "SLAM · Esperando datos"
        case .initializing: "SLAM · Inicializando"
        case .tracking: "SLAM · Seguimiento activo"
        case .lost: "SLAM · Seguimiento perdido"
        }
    }
}

struct AtlasSlamStatus {
    let state: AtlasSlamTrackingState
    let fatalError: Bool
    let acceptedScans: UInt64
    let rejectedScans: UInt64
    let message: String
    let timestampNanoseconds: UInt64

    // Compatible with existing ATLS clients: recovery remains a nonfatal lost state.
    var isRecovering: Bool {
        state == .lost && !fatalError && message.hasPrefix("RECOVERING:")
    }
}

struct AtlasLiveLoopStatus {
    let revision: UInt64
    let loopCount: UInt64
    let message: String
}

enum AtlasStructuralReferenceStage: UInt16 {
    case searching = 0, candidate = 1, holding = 2, confirmed = 3, revisit = 4, suspended = 5
}

struct AtlasReferenceGuidance: Equatable {
    enum Kind: UInt8 { case secondWall = 1, floor = 2, floorAndWall = 3 }
    let kind: Kind
    let secondaryViews: UInt32
    let referenceID: UInt32
    let referenceSequence: UInt32
    let timestampNanoseconds: UInt64
    let target: SIMD3<Double>?
}

/// An automatically proposed local frame, never a surveyed/GNSS control point.
struct AtlasStructuralReferenceStatus: Equatable {
    let sequence: UInt32
    let timestampNanoseconds: UInt64
    let stage: AtlasStructuralReferenceStage
    let referenceID: UInt32
    let referenceCount: UInt32
    let observabilityRank: UInt32
    let heldSeconds: Float
    let requiredSeconds: Float
    let wallProbability: Float
    let message: String
    /// Metres and right-handed column axes in the displayed SLAM map.
    let origin: SIMD3<Double>
    let axes: [SIMD3<Double>]
    var guidance: AtlasReferenceGuidance?

    /// The Mac knows the physical front of this mount and the current SLAM attitude.
    /// It puts the immediate action on the first line; older hosts send a single message.
    var compactInstruction: String {
        message.split(separator: "\n", maxSplits: 1).first.map(String.init) ?? ""
    }

    var compactTitle: String {
        switch stage {
        case .confirmed: return "Ref. \(referenceID) guardada · \(observabilityRank)/3"
        case .revisit: return "Ref. \(referenceID) reobservada · \(observabilityRank)/3"
        default: return title
        }
    }

    var progress: Double {
        if isSaved { return 1 }
        guard stage == .holding || isPausedCapture, requiredSeconds > 0 else { return 0 }
        return min(1, max(0, Double(heldSeconds / requiredSeconds)))
    }
    var isBuilding: Bool { (stage == .candidate && referenceID > 0) || stage == .holding || isPausedForTracking }
    var isPausedForTracking: Bool { stage == .suspended && referenceID > 0 && timestampNanoseconds > 0 }
    var isPausedCapture: Bool { (stage == .candidate && referenceID > 0 && heldSeconds > 0) || isPausedForTracking }
    var isSaved: Bool { stage == .confirmed || stage == .revisit }
    /// Shared by the map marker and its status card; creation has its own color.
    var markerColor: SIMD4<Float> {
        if isBuilding { return SIMD4(1, 0.2, 0.85, 1) }
        if isSaved { return observabilityRank == 3 ? SIMD4(0.25, 1, 0.65, 1) : SIMD4(1, 0.7, 0.2, 1) }
        return SIMD4(0.65, 0.7, 0.75, 1)
    }
    var isDisabled: Bool { stage == .suspended && timestampNanoseconds == 0 }
    var hasVisibleFrame: Bool {
        !isPausedForTracking && observabilityRank > 0 && (isBuilding || isSaved)
    }
    var markerLabel: String? { hasVisibleFrame && referenceID > 0 ? "Ref. \(referenceID)" : nil }
    /// Uses the same LiDAR-to-view axis convention as the Metal geometry shader.
    func markerAnchor(viewProjection: simd_float4x4, worldScale: Float, viewport: CGSize) -> CGPoint? {
        guard markerLabel != nil else { return nil }
        return Self.project(origin, viewProjection: viewProjection, worldScale: worldScale, viewport: viewport)
    }
    func aimAnchor(viewProjection: simd_float4x4, worldScale: Float, viewport: CGSize) -> CGPoint? {
        guard let target = guidance?.target, hasVisibleFrame, !isPausedCapture else { return nil }
        return Self.project(target, viewProjection: viewProjection, worldScale: worldScale, viewport: viewport)
    }
    private static func project(_ point: SIMD3<Double>, viewProjection: simd_float4x4,
                                worldScale: Float, viewport: CGSize) -> CGPoint? {
        guard viewport.width > 0, viewport.height > 0 else { return nil }
        let world = SIMD3<Float>(-Float(point.y), Float(point.z), -Float(point.x)) * worldScale
        let clip = viewProjection * SIMD4<Float>(world, 1)
        guard clip.w > 0, abs(clip.x) <= clip.w, abs(clip.y) <= clip.w, (0...clip.w).contains(clip.z)
        else { return nil }
        return CGPoint(x: CGFloat(1 + clip.x / clip.w) * viewport.width / 2,
                       y: CGFloat(1 - clip.y / clip.w) * viewport.height / 2)
    }
    func accepting(_ update: AtlasReferenceGuidance) -> Self? {
        guard hasVisibleFrame, !isPausedCapture, !(isSaved && observabilityRank == 3), referenceID == update.referenceID,
              sequence == update.referenceSequence, timestampNanoseconds == update.timestampNanoseconds
        else { return nil }
        var result = self
        result.guidance = update
        return result
    }
    var title: String {
        switch stage {
        case .searching: return "Busca una referencia"
        case .candidate:
            if let markerLabel { return isPausedCapture ? "\(markerLabel) en pausa" : "\(markerLabel) candidata" }
            return "Superficie detectada"
        case .holding:
            guard let markerLabel else { return "Captando referencia" }
            return referenceID <= referenceCount ? "Ampliando \(markerLabel)" : "Captando \(markerLabel)"
        case .confirmed: return observabilityRank < 3 ? "Referencia parcial guardada" : "Referencia local guardada"
        case .revisit: return "Referencia reobservada"
        case .suspended: return isPausedForTracking ? "Ref. \(referenceID) en pausa" : "Guía en pausa"
        }
    }
}

/// One bit per displayed point, matched to the following world cloud and its holding reference.
struct AtlasReferenceWallMask {
    let cloudSequence: UInt32
    let cloudTimestamp: UInt64
    let pointCount: Int
    let referenceID: UInt32
    let referenceTimestamp: UInt64
    let bits: Data

    func matches(_ status: AtlasStructuralReferenceStatus?) -> Bool {
        status?.stage == .holding && status?.referenceID == referenceID &&
            status?.timestampNanoseconds == referenceTimestamp
    }
}

/// Ordering is local to one TCP session. Old geometry jobs cannot restore a
/// reference after tracking loss, an empty map or a newer accepted guide state.
struct AtlasStructuralReferenceOrdering {
    private var invalidatedThrough: UInt64?
    private var lastTimestamp: UInt64?
    private var lastSequence: UInt32?

    mutating func reset() { self = Self() }
    mutating func invalidate(at timestamp: UInt64) {
        invalidatedThrough = max(invalidatedThrough ?? 0, timestamp)
    }
    mutating func accept(_ status: AtlasStructuralReferenceStatus) -> Bool {
        if let invalidatedThrough {
            // A pause can share the timestamp of the tracking-loss notice.
            // This stage only updates the text; it cannot restore geometry.
            if status.timestampNanoseconds < invalidatedThrough ||
                (status.timestampNanoseconds == invalidatedThrough && status.stage != .suspended) { return false }
        }
        if let lastTimestamp {
            guard status.timestampNanoseconds >= lastTimestamp else { return false }
            if status.timestampNanoseconds == lastTimestamp, let lastSequence {
                let delta = status.sequence &- lastSequence
                guard delta > 0 && delta < 0x8000_0000 else { return false }
            }
        }
        lastTimestamp = status.timestampNanoseconds
        lastSequence = status.sequence
        return true
    }
}

/// Last accepted SLAM position. It is never derived from the phone camera/IMU.
struct AtlasSlamPose {
    let sequence: UInt32
    let timestampNanoseconds: UInt64
    let segmentID: UInt64
    let position: SIMD3<Float>?
    let isTracking: Bool
}

enum AtlasCameraSyncState: UInt8 {
    case disabled = 0, waitingMotion = 1, synchronized = 2, stale = 3, reacquiring = 4, error = 5
}

struct AtlasCameraSyncStatus {
    let state: AtlasCameraSyncState
    let continuous: Bool
    let ready: Bool
    let provisional: Bool
    let archiveError: Bool
    let offsetNanoseconds: Int64
    let uncertaintyNanoseconds: UInt64
    let ageNanoseconds: UInt64
    let driftPpm: Double
    let validationCorrelation: Double
    let displayColored: UInt64
    let mapVoxels: UInt64
    let archiveColored: UInt64
    let displayDrops: UInt64
    let reason: String
    let timestampNanoseconds: UInt64

    var title: String {
        let prefix = provisional ? "RGB provisional" : "RGB"
        switch state {
        case .disabled: return "\(prefix) · Sin sincronización activa"
        case .waitingMotion: return "\(prefix) · Esperando movimiento para sincronizar"
        case .synchronized: return ready ? "\(prefix) · Sincronización activa" : "\(prefix) · Esperando cámara"
        case .stale: return "\(prefix) · Sincronización vencida"
        case .reacquiring: return "\(prefix) · Recuperando sincronización"
        case .error: return "\(prefix) · Error de sincronización"
        }
    }
}

struct AtlasMessageHeader {
    let version: UInt16
    let type: AtlasMessageType
    let payloadSize: Int
    let sequence: UInt32
    let timestampNanoseconds: UInt64
    let elementCount: Int
    let flags: UInt32
}

enum LiveGeometryKind: UInt32 {
    case horizontal = 1
    case vertical = 2
    case inclined = 3
    case freeform = 4
}

struct LiveGeometrySurface {
    let id: UInt32
    let kind: LiveGeometryKind
    let origin: SIMD3<Float>
    /// Three orthonormal, right-handed columns in the unchanged SLAM map.
    let axes: [SIMD3<Float>]
    let areaSquareMeters: Float
    let rmseMeters: Float
    let supportPointCount: Int
    /// Positions already expressed in the SLAM map, never camera coordinates.
    let vertices: [SIMD3<Float>]
    let indices: [UInt32]
}

struct LiveGeometrySnapshot {
    // Local generations also advance on clearing; server sequence may restart.
    var generation: UInt64 = 0
    let sourceRevision: UInt64
    let sequence: UInt32
    let timestampNanoseconds: UInt64
    let inputPointCount: Int
    let processingMilliseconds: Float
    let truncated: Bool
    var receivedAt: Date? = nil
    let surfaces: [LiveGeometrySurface]
}

enum ControlPointFrame: UInt32 { case slamLocal = 1, enuLocal = 2 }
enum ControlPointState: UInt32 { case accepted = 1, validation = 2, rejected = 4 }
struct GnssControlPoint {
    let id: UInt32
    let state: ControlPointState
    let rtkFixed: Bool
    let timestampNanoseconds: UInt64
    let position: SIMD3<Float>
    let sigmaHorizontalM: Float
    let sigmaVerticalM: Float
    let residualM: Float
}
struct GnssControlSnapshot {
    var generation: UInt64 = 0
    let sequence: UInt32
    let timestampNanoseconds: UInt64
    let coordinateFrame: ControlPointFrame
    let points: [GnssControlPoint]
}

enum AtlasWireProtocol {
    static let magic: UInt32 = 0x534C_5441
    static let version: UInt16 = 1
    static let headerSize = 32
    static let pointSize = 16
    static let sensorWarningSize = 12
    static let sourceHelloVersion: UInt16 = 1
    static let sourceHelloSize = 4
    static let pointCloudRgb: UInt32 = 1 << 1
    static let pointCloudWorldFrame: UInt32 = 1 << 0
    static let pointCloudRgbProvisional: UInt32 = 1 << 2
    static let sensorStatusSlam: UInt32 = 1
    // A reserved subtype keeps old viewers compatible: they ignore this status.
    static let sensorStatusGeometry: UInt32 = 2
    static let sensorStatusGnss: UInt32 = 3
    static let sensorStatusCameraSync: UInt32 = 4
    static let sensorStatusSlamPose: UInt32 = 5
    static let sensorStatusStructuralReference: UInt32 = 6
    static let sensorStatusLiveLoop: UInt32 = 7
    static let sensorStatusReferenceGuidance: UInt32 = 8
    static let sensorStatusReferenceWallMask: UInt32 = 9
    static let wallMaskPrefixSize = 24
    static let liveLoopFixedSize = 28
    static let structuralReferenceFixedSize = 128
    static let maximumStructuralReferenceMessageSize = 512
    static let slamPoseSize = 40
    static let cameraSyncFixedSize = 80
    static let maximumCameraSyncReasonSize = 512
    static let gnssPrefixSize = 16
    static let gnssPointSize = 40
    static let maximumControlPoints = 10_000
    static let geometryVersion: UInt16 = 1
    static let geometryFixedSize = 32
    static let geometrySurfaceSize = 84
    static let maximumGeometrySurfaces = 32
    static let maximumGeometryVertices = 30_000
    static let maximumGeometryIndices = 90_000
    static let maximumGeometryPayloadSize = 1_048_576
    static let slamStatusVersion: UInt16 = 1
    static let slamStatusFixedSize = 24
    static let maximumPayloadSize = 16 * 1024 * 1024

    /// ATCR image metadata: lens agreement does not certify the calibration.
    static func cameraImageFlags(calibrationVerified: Bool, lensMatches: Bool, trackingNormal: Bool) -> UInt32 {
        (calibrationVerified && lensMatches ? 1 : 0) | (trackingNormal ? 2 : 0) | (lensMatches ? 4 : 0)
    }

    static func decodeSourceHello(_ data: Data, header: AtlasMessageHeader) -> AtlasStreamSourceKind? {
        guard header.version == version, header.type == .hello,
              header.payloadSize == sourceHelloSize, data.count == sourceHelloSize,
              header.elementCount == 1, header.flags == 0,
              readUInt16(data, at: 0) == sourceHelloVersion, data[3] == 0 else { return nil }
        return AtlasStreamSourceKind(rawValue: data[2])
    }

    static func decodeHeader(_ data: Data) -> AtlasMessageHeader? {
        guard data.count >= headerSize,
              readUInt32(data, at: 0) == magic,
              let type = AtlasMessageType(rawValue: readUInt16(data, at: 6))
        else { return nil }

        let payloadSize = Int(readUInt32(data, at: 8))
        let elementCount = Int(readUInt32(data, at: 24))
        let flags = readUInt32(data, at: 28)
        guard payloadSize >= 0, payloadSize <= maximumPayloadSize else { return nil }
        if type == .sensorStatus && flags == sensorStatusGeometry {
            guard payloadSize >= geometryFixedSize, payloadSize <= maximumGeometryPayloadSize,
                  elementCount <= maximumGeometrySurfaces else { return nil }
        }
        if type == .sensorStatus && flags == sensorStatusGnss {
            guard elementCount <= maximumControlPoints,
                  payloadSize == gnssPrefixSize + elementCount * gnssPointSize else { return nil }
        }
        if type == .sensorStatus && flags == sensorStatusCameraSync {
            guard elementCount == 1, payloadSize >= cameraSyncFixedSize,
                  payloadSize <= cameraSyncFixedSize + maximumCameraSyncReasonSize else { return nil }
        }
        if type == .sensorStatus && flags == sensorStatusSlamPose {
            guard elementCount == 1, payloadSize == slamPoseSize else { return nil }
        }
        if type == .sensorStatus && flags == sensorStatusStructuralReference {
            guard elementCount == 1, payloadSize >= structuralReferenceFixedSize,
                  payloadSize <= structuralReferenceFixedSize + maximumStructuralReferenceMessageSize else { return nil }
        }
        if type == .sensorStatus && flags == sensorStatusLiveLoop {
            guard elementCount == 1, payloadSize >= liveLoopFixedSize,
                  payloadSize <= liveLoopFixedSize + 512 else { return nil }
        }
        if type == .sensorStatus && flags == sensorStatusReferenceGuidance {
            guard elementCount == 1, payloadSize == 16 || payloadSize == 40 else { return nil }
        }
        if type == .sensorStatus && flags == sensorStatusReferenceWallMask {
            guard elementCount > 0, elementCount <= maximumPayloadSize / pointSize,
                  payloadSize == wallMaskPrefixSize + (elementCount + 7) / 8 else { return nil }
        }
        return AtlasMessageHeader(
            version: readUInt16(data, at: 4),
            type: type,
            payloadSize: payloadSize,
            sequence: readUInt32(data, at: 12),
            timestampNanoseconds: readUInt64(data, at: 16),
            elementCount: elementCount,
            flags: flags
        )
    }

    static func decodeReferenceWallMask(_ data: Data, header: AtlasMessageHeader) -> AtlasReferenceWallMask? {
        let count = header.elementCount
        guard header.version == version, header.type == .sensorStatus, header.flags == sensorStatusReferenceWallMask,
              count > 0, count <= maximumPayloadSize / pointSize, header.payloadSize == data.count,
              data.count == wallMaskPrefixSize + (count + 7) / 8, readUInt16(data, at: 0) == 1,
              readUInt16(data, at: 2) == 0, readUInt32(data, at: 12) == 0 else { return nil }
        let id = readUInt32(data, at: 8), time = readUInt64(data, at: 16)
        let bits = data.subdata(in: wallMaskPrefixSize..<data.count)
        let remainder = count % 8
        guard id > 0, time > 0, bits.contains(where: { $0 != 0 }),
              remainder == 0 || (bits.last! >> remainder) == 0 else { return nil }
        return AtlasReferenceWallMask(cloudSequence: readUInt32(data, at: 4),
                cloudTimestamp: header.timestampNanoseconds, pointCount: count,
                referenceID: id, referenceTimestamp: time, bits: bits)
    }

    static func decodeControlPoints(_ data: Data, header: AtlasMessageHeader) -> GnssControlSnapshot? {
        guard header.version == version, header.type == .sensorStatus, header.flags == sensorStatusGnss,
              header.elementCount >= 0, header.elementCount <= maximumControlPoints,
              data.count == gnssPrefixSize + header.elementCount * gnssPointSize,
              data.count == header.payloadSize, readUInt16(data, at: 0) == 1,
              readUInt16(data, at: 2) == 1,
              let frame = ControlPointFrame(rawValue: readUInt32(data, at: 4)),
              Int(readUInt32(data, at: 8)) == header.elementCount,
              readUInt32(data, at: 12) == 0 else { return nil }
        var ids = Set<UInt32>(), points = [GnssControlPoint]()
        points.reserveCapacity(header.elementCount)
        for index in 0..<header.elementCount {
            let offset = gnssPrefixSize + index * gnssPointSize
            let id = readUInt32(data, at: offset), flags = readUInt32(data, at: offset + 4)
            let position = readVector(data, at: offset + 16)
            let horizontal = readFloat(data, at: offset + 28), vertical = readFloat(data, at: offset + 32)
            let residual = readFloat(data, at: offset + 36)
            guard id > 0, ids.insert(id).inserted, flags & ~UInt32(15) == 0,
                  let state = ControlPointState(rawValue: flags & 7), finite(position),
                  horizontal.isFinite, horizontal >= 0, vertical.isFinite, vertical >= 0,
                  residual.isFinite, residual >= 0 else { return nil }
            points.append(GnssControlPoint(id: id, state: state, rtkFixed: flags & 8 != 0,
                timestampNanoseconds: readUInt64(data, at: offset + 8), position: position,
                sigmaHorizontalM: horizontal, sigmaVerticalM: vertical, residualM: residual))
        }
        return GnssControlSnapshot(sequence: header.sequence, timestampNanoseconds: header.timestampNanoseconds,
                                   coordinateFrame: frame, points: points)
    }

    static func decodeSensorWarning(
        _ data: Data,
        header: AtlasMessageHeader
    ) -> AtlasSensorWarning? {
        guard data.count == sensorWarningSize,
              header.payloadSize == sensorWarningSize,
              let code = AtlasSensorWarningCode(rawValue: readUInt16(data, at: 0)),
              let severity = AtlasSensorWarningSeverity(rawValue: data[2])
        else { return nil }

        return AtlasSensorWarning(
            sequence: header.sequence,
            sensorID: header.flags,
            timestampNanoseconds: header.timestampNanoseconds,
            code: code,
            severity: severity,
            measuredValue: Float(bitPattern: readUInt32(data, at: 4)),
            threshold: Float(bitPattern: readUInt32(data, at: 8))
        )
    }

    static func decodeSlamStatus(_ data: Data, header: AtlasMessageHeader) -> AtlasSlamStatus? {
        guard header.type == .sensorStatus,
              header.flags == sensorStatusSlam,
              header.elementCount == 1,
              header.payloadSize == data.count,
              data.count >= slamStatusFixedSize,
              readUInt16(data, at: 0) == slamStatusVersion,
              let state = AtlasSlamTrackingState(rawValue: data[2]),
              data[3] & ~UInt8(1) == 0,
              Int(readUInt32(data, at: 20)) == data.count - slamStatusFixedSize,
              let message = String(data: data.dropFirst(slamStatusFixedSize), encoding: .utf8)
        else { return nil }
        return AtlasSlamStatus(
            state: state,
            fatalError: data[3] & 1 != 0,
            acceptedScans: readUInt64(data, at: 4),
            rejectedScans: readUInt64(data, at: 12),
            message: message,
            timestampNanoseconds: header.timestampNanoseconds
        )
    }

    static func decodeStructuralReference(_ data: Data, header: AtlasMessageHeader) -> AtlasStructuralReferenceStatus? {
        guard header.version == version, header.type == .sensorStatus,
              header.flags == sensorStatusStructuralReference, header.elementCount == 1,
              header.payloadSize == data.count, data.count >= structuralReferenceFixedSize,
              data.count <= structuralReferenceFixedSize + maximumStructuralReferenceMessageSize,
              readUInt16(data, at: 0) == 1,
              let stage = AtlasStructuralReferenceStage(rawValue: readUInt16(data, at: 2)),
              Int(readUInt32(data, at: 28)) == data.count - structuralReferenceFixedSize,
              let message = String(data: data.dropFirst(structuralReferenceFixedSize), encoding: .utf8)
        else { return nil }
        let rank = readUInt32(data, at: 12)
        let held = readFloat(data, at: 16), required = readFloat(data, at: 20)
        let probability = readFloat(data, at: 24)
        let origin = readDoubleVector(data, at: 32)
        let axes = (0..<3).map { readDoubleVector(data, at: 56 + $0 * 24) }
        let renderOrigin = SIMD3<Float>(Float(origin.x), Float(origin.y), Float(origin.z))
        let renderAxes = axes.map { SIMD3<Float>(Float($0.x), Float($0.y), Float($0.z)) }
        guard rank <= 3, held.isFinite, held >= 0, required.isFinite, required >= 0,
              probability.isFinite, (0...1).contains(probability),
              origin.x.isFinite, origin.y.isFinite, origin.z.isFinite, finite(renderOrigin),
              axes.allSatisfy({ $0.x.isFinite && $0.y.isFinite && $0.z.isFinite }), validAxes(renderAxes)
        else { return nil }
        let identifier = readUInt32(data, at: 4), count = readUInt32(data, at: 8)
        guard (stage != .confirmed && stage != .revisit) || (identifier > 0 && count > 0 && rank > 0),
              stage != .holding || required > 0 else { return nil }
        return AtlasStructuralReferenceStatus(sequence: header.sequence,
            timestampNanoseconds: header.timestampNanoseconds, stage: stage,
            referenceID: identifier, referenceCount: count, observabilityRank: rank,
            heldSeconds: held, requiredSeconds: required, wallProbability: probability,
            message: message, origin: origin, axes: axes)
    }

    static func decodeReferenceGuidance(_ data: Data, header: AtlasMessageHeader) -> AtlasReferenceGuidance? {
        guard header.version == version, header.type == .sensorStatus, header.flags == sensorStatusReferenceGuidance,
              header.elementCount == 1, data.count == header.payloadSize, data.count == 16 || data.count == 40,
              readUInt16(data, at: 0) == 1, let kind = AtlasReferenceGuidance.Kind(rawValue: data[2]),
              data[3] == (data.count == 40 ? 1 : 0), header.timestampNanoseconds > 0 else { return nil }
        let id = readUInt32(data, at: 4), views = readUInt32(data, at: 12)
        guard id > 0, views <= 3 else { return nil }
        let target = data.count == 40 ? readDoubleVector(data, at: 16) : nil
        if let target, !finite(SIMD3<Float>(target)) { return nil }
        return AtlasReferenceGuidance(kind: kind, secondaryViews: views, referenceID: id,
            referenceSequence: readUInt32(data, at: 8), timestampNanoseconds: header.timestampNanoseconds,
            target: target)
    }

    static func decodeLiveLoopStatus(_ data: Data, header: AtlasMessageHeader) -> AtlasLiveLoopStatus? {
        guard header.version == version, header.type == .sensorStatus, header.flags == sensorStatusLiveLoop,
              header.elementCount == 1, header.payloadSize == data.count,
              data.count >= liveLoopFixedSize, data.count <= liveLoopFixedSize + 512,
              readUInt16(data, at: 0) == 1, readUInt16(data, at: 2) <= 1,
              Int(readUInt32(data, at: 24)) == data.count - liveLoopFixedSize,
              let message = String(data: data.dropFirst(liveLoopFixedSize), encoding: .utf8) else { return nil }
        return AtlasLiveLoopStatus(revision: readUInt64(data, at: 4), loopCount: readUInt64(data, at: 12),
                                   message: message)
    }

    static func decodeSlamPose(_ data: Data, header: AtlasMessageHeader) -> AtlasSlamPose? {
        guard header.version == version, header.type == .sensorStatus,
              header.flags == sensorStatusSlamPose, header.elementCount == 1,
              header.payloadSize == slamPoseSize, data.count == slamPoseSize,
              readUInt16(data, at: 0) == 1, readUInt32(data, at: 4) == 0 else { return nil }
        let flags = readUInt16(data, at: 2)
        guard flags & ~UInt16(3) == 0, flags & 2 == 0 || flags & 1 != 0 else { return nil }
        let coordinates = (0..<3).map { Double(bitPattern: readUInt64(data, at: 16 + $0 * 8)) }
        guard coordinates.allSatisfy({ $0.isFinite }) else { return nil }
        let position = SIMD3<Float>(Float(coordinates[0]), Float(coordinates[1]), Float(coordinates[2]))
        guard finite(position) else { return nil }
        return AtlasSlamPose(sequence: header.sequence, timestampNanoseconds: header.timestampNanoseconds,
            segmentID: readUInt64(data, at: 8), position: flags & 1 != 0 ? position : nil,
            isTracking: flags & 2 != 0)
    }

    static func decodeCameraSyncStatus(_ data: Data, header: AtlasMessageHeader) -> AtlasCameraSyncStatus? {
        guard header.version == version, header.type == .sensorStatus, header.flags == sensorStatusCameraSync,
              header.elementCount == 1, header.payloadSize == data.count,
              data.count >= cameraSyncFixedSize,
              data.count <= cameraSyncFixedSize + maximumCameraSyncReasonSize,
              readUInt16(data, at: 0) == 1, let state = AtlasCameraSyncState(rawValue: data[2]),
              data[3] & ~UInt8(15) == 0,
              Int(readUInt32(data, at: 76)) == data.count - cameraSyncFixedSize,
              let reason = String(data: data.dropFirst(cameraSyncFixedSize), encoding: .utf8)
        else { return nil }
        let flags = data[3], ready = flags & 2 != 0
        let drift = Double(bitPattern: readUInt64(data, at: 28))
        let correlation = Double(bitPattern: readUInt64(data, at: 36))
        guard drift.isFinite, correlation.isFinite, (-1...1).contains(correlation),
              !ready || state == .synchronized else { return nil }
        return AtlasCameraSyncStatus(state: state, continuous: flags & 1 != 0, ready: ready,
            provisional: flags & 4 != 0, archiveError: flags & 8 != 0,
            offsetNanoseconds: Int64(bitPattern: readUInt64(data, at: 4)),
            uncertaintyNanoseconds: readUInt64(data, at: 12), ageNanoseconds: readUInt64(data, at: 20),
            driftPpm: drift, validationCorrelation: correlation,
            displayColored: readUInt64(data, at: 44), mapVoxels: readUInt64(data, at: 52),
            archiveColored: readUInt64(data, at: 60), displayDrops: readUInt64(data, at: 68),
            reason: reason, timestampNanoseconds: header.timestampNanoseconds)
    }

    static func decodeGeometry(_ data: Data, header: AtlasMessageHeader) -> LiveGeometrySnapshot? {
        guard header.version == version, header.type == .sensorStatus,
              header.flags == sensorStatusGeometry, header.payloadSize == data.count,
              data.count >= geometryFixedSize, data.count <= maximumGeometryPayloadSize,
              readUInt16(data, at: 0) == geometryVersion
        else { return nil }
        let flags = readUInt16(data, at: 2)
        let surfaceCount = Int(readUInt32(data, at: 4))
        let vertexCount = Int(readUInt32(data, at: 8))
        let indexCount = Int(readUInt32(data, at: 12))
        let inputPointCount = Int(readUInt32(data, at: 24))
        let processingTime = readFloat(data, at: 28)
        guard flags & 1 == 1, flags & ~UInt16(3) == 0,
              surfaceCount == header.elementCount,
              surfaceCount <= maximumGeometrySurfaces,
              vertexCount <= maximumGeometryVertices, indexCount <= maximumGeometryIndices,
              indexCount % 3 == 0, processingTime.isFinite, processingTime >= 0
        else { return nil }
        // All operands are bounded before arithmetic or allocation.
        let verticesOffset = geometryFixedSize + surfaceCount * geometrySurfaceSize
        let indicesOffset = verticesOffset + vertexCount * 12
        guard data.count == indicesOffset + indexCount * 4,
              surfaceCount > 0 || (vertexCount == 0 && indexCount == 0)
        else { return nil }

        var surfaces: [LiveGeometrySurface] = []
        var identifiers = Set<UInt32>()
        var expectedVertexOffset = 0
        var expectedIndexOffset = 0
        surfaces.reserveCapacity(surfaceCount)
        for surfaceIndex in 0..<surfaceCount {
            let offset = geometryFixedSize + surfaceIndex * geometrySurfaceSize
            let identifier = readUInt32(data, at: offset)
            guard identifier > 0, identifiers.insert(identifier).inserted,
                  let kind = LiveGeometryKind(rawValue: readUInt32(data, at: offset + 4))
            else { return nil }
            let origin = readVector(data, at: offset + 8)
            let axes = (0..<3).map { readVector(data, at: offset + 20 + $0 * 12) }
            let area = readFloat(data, at: offset + 56)
            let rmse = readFloat(data, at: offset + 60)
            let supportCount = Int(readUInt32(data, at: offset + 64))
            let firstVertex = Int(readUInt32(data, at: offset + 68))
            let surfaceVertices = Int(readUInt32(data, at: offset + 72))
            let firstIndex = Int(readUInt32(data, at: offset + 76))
            let surfaceIndices = Int(readUInt32(data, at: offset + 80))
            guard finite(origin), validAxes(axes), area.isFinite, area > 0,
                  rmse.isFinite, rmse >= 0, supportCount >= 3, supportCount <= inputPointCount,
                  firstVertex == expectedVertexOffset, firstIndex == expectedIndexOffset,
                  surfaceVertices >= 3, surfaceVertices <= vertexCount - firstVertex,
                  surfaceIndices >= 3, surfaceIndices % 3 == 0,
                  surfaceIndices <= indexCount - firstIndex
            else { return nil }
            var vertices: [SIMD3<Float>] = []
            vertices.reserveCapacity(surfaceVertices)
            for index in 0..<surfaceVertices {
                let vertex = readVector(data, at: verticesOffset + (firstVertex + index) * 12)
                guard finite(vertex) else { return nil }
                vertices.append(vertex)
            }
            var indices: [UInt32] = []
            indices.reserveCapacity(surfaceIndices)
            for index in 0..<surfaceIndices {
                let value = readUInt32(data, at: indicesOffset + (firstIndex + index) * 4)
                guard value < UInt32(surfaceVertices) else { return nil }
                indices.append(value)
            }
            for index in stride(from: 0, to: surfaceIndices, by: 3) {
                guard indices[index] != indices[index + 1],
                      indices[index] != indices[index + 2],
                      indices[index + 1] != indices[index + 2] else { return nil }
                guard validTriangle(vertices[Int(indices[index])],
                                    vertices[Int(indices[index + 1])],
                                    vertices[Int(indices[index + 2])]) else { return nil }
            }
            surfaces.append(LiveGeometrySurface(
                id: identifier, kind: kind, origin: origin, axes: axes,
                areaSquareMeters: area, rmseMeters: rmse, supportPointCount: supportCount,
                vertices: vertices, indices: indices
            ))
            expectedVertexOffset += surfaceVertices
            expectedIndexOffset += surfaceIndices
        }
        guard expectedVertexOffset == vertexCount, expectedIndexOffset == indexCount else { return nil }
        return LiveGeometrySnapshot(
            sourceRevision: readUInt64(data, at: 16), sequence: header.sequence,
            timestampNanoseconds: header.timestampNanoseconds,
            inputPointCount: inputPointCount,
            processingMilliseconds: processingTime, truncated: flags & 2 != 0,
            surfaces: surfaces
        )
    }

    private static func finite(_ vector: SIMD3<Float>) -> Bool {
        vector.x.isFinite && vector.y.isFinite && vector.z.isFinite
    }

    private static func validTriangle(_ a: SIMD3<Float>, _ b: SIMD3<Float>, _ c: SIMD3<Float>) -> Bool {
        // Validate the actual Float32 positions sent to Metal. Distinct indices
        // can still become coincident or collinear after coordinate conversion.
        let ux = Double(b.x) - Double(a.x), uy = Double(b.y) - Double(a.y), uz = Double(b.z) - Double(a.z)
        let vx = Double(c.x) - Double(a.x), vy = Double(c.y) - Double(a.y), vz = Double(c.z) - Double(a.z)
        let x = uy * vz - uz * vy, y = uz * vx - ux * vz, z = ux * vy - uy * vx
        let crossSquared = x * x + y * y + z * z
        return crossSquared.isFinite && crossSquared > 1e-16
    }

    private static func validAxes(_ axes: [SIMD3<Float>]) -> Bool {
        func dot(_ a: SIMD3<Float>, _ b: SIMD3<Float>) -> Float {
            a.x * b.x + a.y * b.y + a.z * b.z
        }
        guard axes.allSatisfy(finite), axes.allSatisfy({ abs(dot($0, $0) - 1) < 0.002 }),
              abs(dot(axes[0], axes[1])) < 0.002,
              abs(dot(axes[0], axes[2])) < 0.002,
              abs(dot(axes[1], axes[2])) < 0.002 else { return false }
        let a = axes[0], b = axes[1]
        let cross = SIMD3<Float>(a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x)
        return dot(cross, axes[2]) > 0.998
    }

    private static func readFloat(_ data: Data, at offset: Int) -> Float {
        Float(bitPattern: readUInt32(data, at: offset))
    }

    private static func readDoubleVector(_ data: Data, at offset: Int) -> SIMD3<Double> {
        SIMD3<Double>(Double(bitPattern: readUInt64(data, at: offset)),
                      Double(bitPattern: readUInt64(data, at: offset + 8)),
                      Double(bitPattern: readUInt64(data, at: offset + 16)))
    }

    private static func readVector(_ data: Data, at offset: Int) -> SIMD3<Float> {
        SIMD3<Float>(readFloat(data, at: offset), readFloat(data, at: offset + 4),
                     readFloat(data, at: offset + 8))
    }

    private static func readUInt16(_ data: Data, at offset: Int) -> UInt16 {
        UInt16(data[offset]) | (UInt16(data[offset + 1]) << 8)
    }

    private static func readUInt32(_ data: Data, at offset: Int) -> UInt32 {
        UInt32(data[offset]) |
            (UInt32(data[offset + 1]) << 8) |
            (UInt32(data[offset + 2]) << 16) |
            (UInt32(data[offset + 3]) << 24)
    }

    private static func readUInt64(_ data: Data, at offset: Int) -> UInt64 {
        var value: UInt64 = 0
        for index in 0..<8 {
            value |= UInt64(data[offset + index]) << UInt64(index * 8)
        }
        return value
    }
}
