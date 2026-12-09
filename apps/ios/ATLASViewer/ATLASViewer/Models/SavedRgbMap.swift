import Foundation
import Darwin

/// The ATLAS offline PLY vertex layout is also the renderer's 16-byte point layout.
struct SavedRgbMap: Sendable {
    let data: Data
    let count: Int
    let minimum: SIMD3<Float>
    let maximum: SIMD3<Float>

    private static let stride = 16
    private static let maxPoints = 8_000_000
    private static let maxHeader = 65_536

    private struct InvalidMap: LocalizedError {
        let errorDescription: String?
        init(_ message: String) { errorDescription = message }
    }

    static func load(name: String, in directory: URL, deliveredWithApp: URL? = nil) throws -> Self {
        guard !name.isEmpty, (name as NSString).lastPathComponent == name,
              (name as NSString).pathExtension.lowercased() == "ply",
              !name.contains("/"), !name.contains("\\"), !name.utf8.contains(0) else {
            throw InvalidMap("Elige un archivo .ply de la carpeta de documentos de ATLAS.")
        }
        let fileURL = directory.appendingPathComponent(name)
        // A USB installation can deliver a map as a signed resource while a
        // long transfer from another device is using the file-copy service.
        // Keep it in Documents so the next ordinary app update preserves it.
        if let packaged = deliveredWithApp?.appendingPathComponent(name),
           !FileManager.default.fileExists(atPath: fileURL.path),
           FileManager.default.fileExists(atPath: packaged.path) {
            do {
                try FileManager.default.copyItem(at: packaged, to: fileURL)
            } catch let error as CocoaError where error.code == .fileWriteFileExists {
                // A concurrent transfer may already have delivered this file.
            }
        }
        // Bind validation and reading to the same file. O_NONBLOCK avoids waiting
        // on special files, and O_NOFOLLOW rejects links outside Documents.
        let fd = fileURL.withUnsafeFileSystemRepresentation { path in
            path.map { open($0, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK) } ?? -1
        }
        guard fd >= 0 else { throw InvalidMap("No se pudo abrir \(name) en los documentos de ATLAS.") }
        defer { close(fd) }
        var info = stat()
        guard fstat(fd, &info) == 0, (info.st_mode & S_IFMT) == S_IFREG,
              info.st_size > 0, info.st_size <= maxHeader + maxPoints * stride else {
            throw InvalidMap("El archivo RGB está vacío, supera el límite de tamaño o no es un archivo regular.")
        }
        let size = Int(info.st_size)
        guard let mapping = mmap(nil, size, PROT_READ, MAP_PRIVATE, fd, 0), mapping != MAP_FAILED else {
            throw InvalidMap("No se pudo leer el archivo RGB en memoria.")
        }
        var handoff = false
        defer { if !handoff { munmap(mapping, size) } }
        let bytes = UnsafeRawBufferPointer(start: mapping, count: size)
        let (count, offset) = try readHeader(bytes)
        guard size - offset == count * stride else {
            throw InvalidMap("El número de puntos del encabezado no coincide con el tamaño del PLY.")
        }
        var minimum = SIMD3<Float>(repeating: .infinity)
        var maximum = SIMD3<Float>(repeating: -.infinity)
        for point in 0..<count {
            let start = offset + point * stride
            guard bytes[start + 15] == 1 else {
                throw InvalidMap("El punto \(point + 1) carece de RGB válido.")
            }
            for axis in 0..<3 {
                let bits = bytes.loadUnaligned(fromByteOffset: start + axis * 4, as: UInt32.self)
                let coordinate = Float(bitPattern: UInt32(littleEndian: bits))
                guard coordinate.isFinite else {
                    throw InvalidMap("El punto \(point + 1) contiene una coordenada no válida.")
                }
                minimum[axis] = min(minimum[axis], coordinate)
                maximum[axis] = max(maximum[axis], coordinate)
            }
        }
        // Release the entire mapping when the final reference to the payload goes away.
        // The payload itself starts at index zero even when the PLY header is unaligned.
        handoff = true
        let data = Data(bytesNoCopy: mapping.advanced(by: offset), count: size - offset,
                        deallocator: .custom { payload, _ in munmap(payload.advanced(by: -offset), size) })
        return SavedRgbMap(data: data, count: count, minimum: minimum, maximum: maximum)
    }

    private static func readHeader(_ bytes: UnsafeRawBufferPointer) throws -> (count: Int, offset: Int) {
        let schema = ["float x", "float y", "float z", "uchar red", "uchar green", "uchar blue", "uchar has_color"]
        let limit = min(bytes.count, maxHeader)
        var start = 0, declarations = 0, count = 0, properties = 0
        while start < limit, let newline = bytes[start..<limit].firstIndex(of: 10) {
            let end = newline > start && bytes[newline - 1] == 13 ? newline - 1 : newline
            guard let line = String(bytes: bytes[start..<end], encoding: .ascii) else { break }
            start = newline + 1
            let words = line.split(whereSeparator: { $0 == " " || $0 == "\t" })
            if declarations == 0 {
                guard words == ["ply"] else { break }
            } else if words.first == "comment" {
                continue
            } else if declarations == 1 {
                guard words == ["format", "binary_little_endian", "1.0"] else { break }
            } else if declarations == 2 {
                guard words.count == 3, words[0] == "element", words[1] == "vertex",
                      let value = Int(words[2]), (1...maxPoints).contains(value) else { break }
                count = value
            } else if properties < schema.count {
                guard words.count == 3, words[0] == "property",
                      words[1...].joined(separator: " ") == schema[properties] else { break }
                properties += 1
            } else if words == ["end_header"] {
                return (count, start)
            } else { break }
            declarations += 1
        }
        throw InvalidMap("Encabezado PLY incompatible. Se requiere un mapa binario ATLAS con XYZ y RGB válido.")
    }
}
