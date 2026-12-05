import Combine
import Foundation

struct LiveFloorLevel: Identifiable, Equatable {
    let id: UUID
    var name: String
    /// Absolute local-map elevation of the horizontal wall section, not sensor height or surveyed elevation.
    var sectionZ: Float
}

struct LiveFloorSegment: Equatable {
    var a: SIMD2<Float>
    var b: SIMD2<Float>
}

/// Intersects measured wall triangles. No convex hull, room completion, or Manhattan snapping.
enum LiveFloorSection {
    static func segments(surfaces: [LiveGeometrySurface], height: Float) -> [LiveFloorSegment] {
        guard height.isFinite else { return [] }
        var result = [LiveFloorSegment]()
        for surface in surfaces where surface.kind == .vertical && surface.axes.count == 3 {
            var pieces = [LiveFloorSegment]()
            guard surface.indices.count >= 3 else { continue }
            for index in stride(from: 0, through: surface.indices.count - 3, by: 3) {
                let ids = Array(surface.indices[index..<index + 3]).map(Int.init)
                guard ids.allSatisfy({ $0 >= 0 && $0 < surface.vertices.count }) else { continue }
                let vertices = ids.map { surface.vertices[$0] }
                guard vertices.allSatisfy({ $0.x.isFinite && $0.y.isFinite && $0.z.isFinite }) else { continue }
                // A horizontal triangle coincident with the cut is not a wall section.
                guard vertices.contains(where: { abs($0.z - height) > 0.00001 }) else { continue }
                var crossings = [SIMD2<Float>]()
                func append(_ point: SIMD3<Float>) {
                    let xy = SIMD2(point.x, point.y)
                    if !crossings.contains(where: { lengthSquared($0 - xy) < 0.00000001 }) { crossings.append(xy) }
                }
                for edge in 0..<3 {
                    let a = vertices[edge], b = vertices[(edge + 1) % 3]
                    let da = a.z - height, db = b.z - height
                    if abs(da) < 0.00001 { append(a) }
                    if (da < 0 && db > 0) || (da > 0 && db < 0) { append(a + (b - a) * (-da / (db - da))) }
                }
                guard crossings.count == 2, lengthSquared(crossings[1] - crossings[0]) > 0.000001 else { continue }
                pieces.append(LiveFloorSegment(a: crossings[0], b: crossings[1]))
            }
            // Triangle seams on the same measured patch are merged, but gaps >1 mm remain.
            // A shared plane's horizontal tangent defines a consistent one-dimensional order.
            let normal = surface.axes[2]
            let tangent = SIMD2(-normal.y, normal.x)
            let magnitude = sqrt(lengthSquared(tangent))
            guard magnitude > 0.5 else { result.append(contentsOf: pieces); continue }
            let direction = tangent / magnitude
            var lines = [(offset: Float, ranges: [(Float, Float)])]()
            let perpendicular = SIMD2(-direction.y, direction.x)
            for piece in pieces {
                let offset = dot(piece.a, perpendicular)
                let a = dot(piece.a, direction), b = dot(piece.b, direction)
                guard abs(dot(piece.b, perpendicular) - offset) < 0.002 else {
                    result.append(piece); continue
                }
                if let group = lines.firstIndex(where: { abs($0.offset - offset) < 0.001 }) {
                    lines[group].ranges.append((min(a, b), max(a, b)))
                } else {
                    lines.append((offset, [(min(a, b), max(a, b))]))
                }
            }
            for line in lines {
                let ranges = line.ranges.sorted { $0.0 < $1.0 }
                guard var active = ranges.first else { continue }
                func emit(_ range: (Float, Float)) {
                    result.append(LiveFloorSegment(a: direction * range.0 + perpendicular * line.offset,
                                                   b: direction * range.1 + perpendicular * line.offset))
                }
                for range in ranges.dropFirst() {
                    if range.0 <= active.1 + 0.001 { active.1 = max(active.1, range.1) }
                    else { emit(active); active = range }
                }
                emit(active)
            }
        }
        return result
    }

    private static func lengthSquared(_ value: SIMD2<Float>) -> Float { value.x * value.x + value.y * value.y }
    private static func dot(_ a: SIMD2<Float>, _ b: SIMD2<Float>) -> Float { a.x * b.x + a.y * b.y }
}

/// The plan is rebuilt from each complete snapshot, including removals and loop corrections.
/// Manual cut elevations survive map replacements; no old wall is appended to a corrected map.
final class LiveFloorPlanModel: ObservableObject {
    @Published private(set) var levels: [LiveFloorLevel] = [
        LiveFloorLevel(id: UUID(), name: "Nivel 1", sectionZ: 0)
    ]
    @Published private(set) var sections: [UUID: [LiveFloorSegment]] = [:]
    @Published private(set) var isTruncated = false
    @Published private(set) var receivedAt: Date?
    private var surfaces: [LiveGeometrySurface] = []
    private(set) var generation: UInt64 = .max

    func replace(with snapshot: LiveGeometrySnapshot) {
        generation = snapshot.generation
        surfaces = snapshot.surfaces
        isTruncated = snapshot.truncated
        receivedAt = snapshot.receivedAt
        rebuild()
    }

    @discardableResult
    func addLevel() -> UUID {
        let level = LiveFloorLevel(id: UUID(), name: "Nivel \(levels.count + 1)",
                                   sectionZ: min(10_000, (levels.map(\.sectionZ).max() ?? 0) + 3))
        levels.append(level); rebuild()
        return level.id
    }

    func updateLevel(id: UUID, name: String, sectionZ: Float) {
        guard sectionZ.isFinite, abs(sectionZ) <= 10_000,
              let index = levels.firstIndex(where: { $0.id == id }) else { return }
        levels[index].name = name.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty
            ? "Nivel \(index + 1)" : String(name.prefix(40))
        levels[index].sectionZ = sectionZ
        rebuild()
    }

    func removeLevel(id: UUID) {
        guard levels.count > 1 else { return }
        levels.removeAll { $0.id == id }; rebuild()
    }

    private func rebuild() {
        sections = Dictionary(uniqueKeysWithValues: levels.map {
            ($0.id, LiveFloorSection.segments(surfaces: surfaces, height: $0.sectionZ))
        })
    }
}
