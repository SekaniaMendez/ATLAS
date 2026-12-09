import Accelerate
import Foundation

/// ATCR uses the native camera axes and accepts up to 640 × 480 RGB pixels.
struct CameraUplinkRaster {
    let width: Int
    let height: Int
    let scaleX: Double
    let scaleY: Double

    init?(sourceWidth: Int, sourceHeight: Int) {
        guard sourceWidth > 0, sourceHeight > 0 else { return nil }
        let scale = min(1.0, 640.0 / Double(sourceWidth), 480.0 / Double(sourceHeight))
        width = max(1, Int((Double(sourceWidth) * scale).rounded()))
        height = max(1, Int((Double(sourceHeight) * scale).rounded()))
        scaleX = Double(width) / Double(sourceWidth)
        scaleY = Double(height) / Double(sourceHeight)
    }

    /// Append packed RGB straight into the pre-sized packet, skipping BGRA row padding.
    func appendRGB(fromBGRA base: UnsafeMutableRawPointer, rowBytes: Int, to packet: inout Data) -> Bool {
        guard rowBytes >= width * 4 else { return false }
        let offset = packet.count
        packet.count += width * height * 3
        var source = vImage_Buffer(data: base, height: vImagePixelCount(height),
                                   width: vImagePixelCount(width), rowBytes: rowBytes)
        let error = packet.withUnsafeMutableBytes { (bytes: UnsafeMutableRawBufferPointer) in
            var destination = vImage_Buffer(data: bytes.baseAddress!.advanced(by: offset),
                                            height: source.height, width: source.width, rowBytes: width * 3)
            return vImageConvert_BGRA8888toRGB888(&source, &destination, vImage_Flags(kvImageNoFlags))
        }
        if error != kvImageNoError { packet.count = offset }
        return error == kvImageNoError
    }
}

/// Bounded full-rate motion history, shared by successive lower-rate RGB packets.
/// A false tracking sample separates ARKit local worlds after resetTracking.
struct CameraMotionHistory {
    struct Sample {
        let timestampNs: UInt64
        let rotationXYZW: [Double]
        let trackingNormal: Bool
    }
    static let maximumSamples = 64
    static let maximumAgeNs: UInt64 = 1_500_000_000
    private(set) var samples: [Sample] = []
    private var needsTrackingBoundary = true

    mutating func reset() {
        samples.removeAll(keepingCapacity: true)
        needsTrackingBoundary = true
    }

    mutating func append(timestampNs: UInt64, rotationXYZW: [Double], trackingNormal: Bool) {
        let norm2 = rotationXYZW.reduce(0) { $0 + $1 * $1 }
        guard timestampNs > 0, rotationXYZW.count == 4, rotationXYZW.allSatisfy({ $0.isFinite }),
              norm2.isFinite, abs(norm2 - 1) <= 1e-4 else { reset(); return }
        if let previous = samples.last?.timestampNs {
            if timestampNs == previous { return }
            if timestampNs < previous { reset() }
        }
        samples.append(Sample(timestampNs: timestampNs, rotationXYZW: rotationXYZW,
                              trackingNormal: trackingNormal && !needsTrackingBoundary))
        needsTrackingBoundary = false
        samples.removeAll { timestampNs - $0.timestampNs > Self.maximumAgeNs }
        if samples.count > Self.maximumSamples { samples.removeFirst(samples.count - Self.maximumSamples) }
    }

    /// ATCR v2 section: u32 count, then 44 bytes per sample; little endian.
    func wireSection() -> Data {
        var data = Data(capacity: 4 + samples.count * 44)
        func append<T: FixedWidthInteger>(_ value: T) {
            var little = value.littleEndian
            withUnsafeBytes(of: &little) { data.append(contentsOf: $0) }
        }
        append(UInt32(samples.count))
        for sample in samples {
            append(sample.timestampNs)
            for value in sample.rotationXYZW { append(value.bitPattern) }
            append(UInt32(sample.trackingNormal ? 1 : 0))
        }
        return data
    }
}

#if os(iOS)
import ARKit
import CoreImage
import simd

/// Native sensor orientation, top row first. No portrait/display transforms.
/// One frame in flight, including network delivery; slow Wi-Fi drops frames.
final class CameraFusionEncoder {
    typealias Sender = (Data, @escaping () -> Void) -> Void
    private let queue = DispatchQueue(label: "atlas.camera.fusion", qos: .utility)
    private let context = CIContext(options: [.cacheIntermediates: false])
    private let lock = NSLock()
    private var inFlight = false
    private var lastTimestamp = -Double.infinity
    private var profile: DeviceCalibrationProfile?
    private var actualLens = "wide"
    private var enabled = true
    private var sender: Sender?
    private var configurationGeneration: UInt64 = 0
    private var motionHistory = CameraMotionHistory()
#if DEBUG
    private var savedUplinkDiagnostic = false // confined to encoder queue
#endif

    func configure(profile: DeviceCalibrationProfile, sender: @escaping Sender) {
        // All profile selection occurs on the main queue, as does final send
        // admission below. Work encoded for an older selection is discarded.
        precondition(Thread.isMainThread)
        lock.lock(); defer { lock.unlock() }
        configurationGeneration &+= 1
        self.profile = profile
        self.sender = sender
    }

    func setActive(enabled: Bool, lens: String) {
        lock.lock(); defer { lock.unlock() }
        self.enabled = enabled
        actualLens = lens
    }

    func resetMotionHistory() {
        lock.lock(); defer { lock.unlock() }
        motionHistory.reset()
        // Also discard queued RGB containing poses from the previous ARKit world.
        configurationGeneration &+= 1
    }

    func submit(_ frame: ARFrame) {
        lock.lock()
        // This runs for EVERY ARFrame, before the image cadence/backpressure gate.
        if frame.timestamp.isFinite, frame.timestamp > 0, frame.timestamp < Double(UInt64.max) / 1e9 {
            let q = simd_quatf(frame.camera.transform).normalized.vector
            let normal: Bool
            if case .normal = frame.camera.trackingState { normal = true } else { normal = false }
            motionHistory.append(timestampNs: UInt64(frame.timestamp * 1e9),
                                 rotationXYZW: [Double(q.x), Double(q.y), Double(q.z), Double(q.w)],
                                 trackingNormal: normal)
        } else { motionHistory.reset() }
        guard enabled, !inFlight, frame.timestamp - lastTimestamp >= 0.2,
              let profile, let sender else { lock.unlock(); return }
        let lens = actualLens
        let generation = configurationGeneration
        let motionSection = motionHistory.wireSection()
        inFlight = true
        lastTimestamp = frame.timestamp
        lock.unlock()
        queue.async { [weak self] in
            guard let self else { return }
            guard let data = self.encode(frame, profile: profile, lens: lens, motionSection: motionSection) else {
                self.complete(); return
            }
            DispatchQueue.main.async { [weak self] in
                guard let self else { return }
                self.lock.lock()
                let current = self.enabled && self.configurationGeneration == generation
                self.lock.unlock()
                guard current else { self.complete(); return }
                sender(data) { [weak self] in self?.complete() }
            }
        }
    }

    private func complete() {
        lock.lock(); inFlight = false; lock.unlock()
    }

    private func encode(_ frame: ARFrame, profile: DeviceCalibrationProfile, lens: String,
                        motionSection: Data) -> Data? {
        let source = frame.capturedImage
        let sourceWidth = CVPixelBufferGetWidth(source), sourceHeight = CVPixelBufferGetHeight(source)
        guard let raster = CameraUplinkRaster(sourceWidth: sourceWidth, sourceHeight: sourceHeight),
              profile.lidarToCamera.isValid,
              frame.camera.imageResolution.width == CGFloat(sourceWidth),
              frame.camera.imageResolution.height == CGFloat(sourceHeight),
              frame.timestamp.isFinite, frame.timestamp > 0,
              frame.timestamp < Double(UInt64.max) / 1e9 else { return nil }
        let width = raster.width, height = raster.height
        let sx = raster.scaleX, sy = raster.scaleY
        var target: CVPixelBuffer?
        guard CVPixelBufferCreate(kCFAllocatorDefault, width, height, kCVPixelFormatType_32BGRA,
                                  [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary,
                                  &target) == kCVReturnSuccess, let target else { return nil }
        let image = CIImage(cvPixelBuffer: source).transformed(by: CGAffineTransform(scaleX: sx, y: sy))
        context.render(image, to: target, bounds: CGRect(x: 0, y: 0, width: width, height: height),
                       colorSpace: CGColorSpace(name: CGColorSpace.sRGB)!)
        guard CVPixelBufferLockBaseAddress(target, .readOnly) == kCVReturnSuccess else { return nil }
        defer { CVPixelBufferUnlockBaseAddress(target, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddress(target) else { return nil }
        let rowBytes = CVPixelBufferGetBytesPerRow(target)
        var data = Data(capacity: 160 + motionSection.count + width * height * 3)
        func append<T: FixedWidthInteger>(_ value: T) {
            var little = value.littleEndian
            withUnsafeBytes(of: &little) { data.append(contentsOf: $0) }
        }
        append(UInt32(0x52435441)); append(UInt32(2)); append(UInt32(148 + motionSection.count + width * height * 3))
        append(UInt32(width)); append(UInt32(height))
        // Lens agreement permits an explicitly provisional display path, while
        // calibration verification remains a separate, stricter metadata bit.
        let trackingNormal: Bool
        if case .normal = frame.camera.trackingState { trackingNormal = true }
        else { trackingNormal = false }
        let flags = AtlasWireProtocol.cameraImageFlags(calibrationVerified: profile.verified,
            lensMatches: profile.cameraLens == lens, trackingNormal: trackingNormal)
        append(flags); append(UInt64(frame.timestamp * 1e9))
        let k = frame.camera.intrinsics
        let intrinsics = [Double(k[0, 0]) * sx, Double(k[1, 1]) * sy,
                          Double(k[2, 0]) * sx, Double(k[2, 1]) * sy]
        for value in intrinsics { append(value.bitPattern) }
        for value in profile.lidarToCamera.rotationMatrixRowMajor { append(Double(value).bitPattern) }
        for value in profile.lidarToCamera.translationM { append(Double(value).bitPattern) }
        data.append(motionSection)
        guard raster.appendRGB(fromBGRA: base, rowBytes: rowBytes, to: &data) else { return nil }
#if DEBUG
        if !savedUplinkDiagnostic && ProcessInfo.processInfo.arguments.contains("--atlas-check-camera-projection") {
            // Inspect precisely the RGB bytes sent over ATCR, not a separately
            // converted JPEG. PPM stores rows unchanged and preserves black RGB.
            if let folder = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first {
                var ppm = Data("P6\n\(width) \(height)\n255\n".utf8)
                ppm.append(data.suffix(width * height * 3))
                do {
                    try ppm.write(to: folder.appendingPathComponent("ATLASCameraUplink.ppm"), options: .atomic)
                    savedUplinkDiagnostic = true
                } catch { /* Diagnostics must never interrupt the uplink. */ }
            }
        }
#endif
        return data
    }
}
#endif
