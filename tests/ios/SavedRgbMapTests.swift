import Foundation

@main
private struct SavedRgbMapTests {
    static func main() throws {
        let directory = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
        try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: false)
        defer { try? FileManager.default.removeItem(at: directory) }
        let name = "mapa.ply"
        let file = directory.appendingPathComponent(name)
        let header = """
        ply
        format binary_little_endian 1.0
        comment RGB provisional
        element vertex 2
        property float x
        property float y
        property float z
        property uchar red
        property uchar green
        property uchar blue
        property uchar has_color
        end_header

        """
        var payload = Data()
        for (coordinates, color) in [([Float(4), 0, -2], [UInt8(0), 0, 0, 1]),
                                     ([Float(-3), 6, -1], [UInt8(50), 60, 70, 1])] {
            for value in coordinates {
                var bits = value.bitPattern.littleEndian
                withUnsafeBytes(of: &bits) { payload.append(contentsOf: $0) }
            }
            payload.append(contentsOf: color)
        }
        let valid = Data(header.utf8) + payload
        func rejects(_ name: String) {
            do {
                _ = try SavedRgbMap.load(name: name, in: directory)
                preconditionFailure("Invalid fixture accepted: \(name)")
            } catch {}
        }
        try valid.write(to: file)
        let map = try SavedRgbMap.load(name: name, in: directory)
        precondition(map.count == 2 && map.data == payload)
        precondition(map.minimum == SIMD3(-3, 0, -2) && map.maximum == SIMD3(4, 6, -1))
        rejects("../" + directory.lastPathComponent + "/" + name)
        rejects(file.path)
        let link = directory.appendingPathComponent("alias.ply")
        try FileManager.default.createSymbolicLink(at: link, withDestinationURL: file)
        rejects(link.lastPathComponent)
        // Atomic replacement preserves the inode behind the first map's mapping.
        try valid.dropLast().write(to: file, options: .atomic)
        rejects(name)
        var invalid = valid
        invalid[invalid.count - 1] = 0
        try invalid.write(to: file, options: .atomic)
        rejects(name)
        invalid = valid
        invalid.replaceSubrange((invalid.count - 16)..<(invalid.count - 12), with: [0, 0, 128, 127])
        try invalid.write(to: file, options: .atomic)
        rejects(name)
        try (Data(header.replacingOccurrences(of: "uchar red", with: "uchar blue").utf8) + payload)
            .write(to: file, options: .atomic)
        rejects(name)
        precondition(map.data == payload)
        if CommandLine.arguments.count == 2 {
            let url = URL(fileURLWithPath: CommandLine.arguments[1])
            let capture = try SavedRgbMap.load(name: url.lastPathComponent, in: url.deletingLastPathComponent())
            print("PLY validado: \(capture.count) puntos RGB, \(capture.data.count) bytes, \(capture.minimum)…\(capture.maximum)")
        }
        print("Saved RGB map tests passed")
    }
}
