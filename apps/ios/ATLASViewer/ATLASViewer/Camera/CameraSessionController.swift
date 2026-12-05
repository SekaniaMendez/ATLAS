import ARKit
import AVFoundation
import Foundation

enum CameraDisplayMode: String {
    case rgbCloud
    case calibrationOverlay

    var title: String {
        switch self {
        case .rgbCloud: "Nube RGB"
        case .calibrationOverlay: "Calibración"
        }
    }
}

enum CameraLensPreference: String, CaseIterable, Identifiable {
    case ultraWide
    case wide

    var id: String { rawValue }

    var title: String {
        switch self {
        case .ultraWide: "0.5× Ultra gran angular"
        case .wide: "1× Gran angular"
        }
    }

    var captureDeviceType: AVCaptureDevice.DeviceType {
        switch self {
        case .ultraWide: .builtInUltraWideCamera
        case .wide: .builtInWideAngleCamera
        }
    }
}

final class CameraSessionController: NSObject, ObservableObject, ARSessionDelegate {
    @Published private(set) var isRunning = false
    @Published private(set) var statusText = "Cámara detenida"
    // Start with the actual camera image visible. A provisional rigid transform
    // can project every LiDAR point outside the image, making rgbCloud black.
    @Published private(set) var displayMode: CameraDisplayMode = .calibrationOverlay
    @Published private(set) var cameraPreviewRequested = false
    @Published private(set) var lensPreference: CameraLensPreference = .wide
    @Published private(set) var activeLensName = "1×"
    @Published private(set) var isControlledCapturePending = false
    @Published private(set) var controlledCaptureError: String?
    private(set) var controlledCaptureSessionID: UUID?
    private var pendingCaptureProfile: DeviceCalibrationProfile?
    private var pendingStreamOnly = false
    private var pendingAfterFrameTimestamp = -Double.infinity
    private var pendingCaptureTimeout: DispatchWorkItem?

    let session = ARSession()
    let captureRecorder = CameraCaptureRecorder()
    let fusionEncoder = CameraFusionEncoder()
    @Published var fusionEnabled = true { didSet { updateFusionState() } }
    private var activeLensKey = "wide"
    var activeLensIdentifier: String { activeLensKey }

    private func updateFusionState() {
        fusionEncoder.setActive(enabled: fusionEnabled && shouldRenderCamera, lens: activeLensKey)
    }

    private let stateLock = NSLock()
    private var requestedRunning = false
    private var ultraWideFallback = false
#if DEBUG
    private let formatDiagnosticQueue = DispatchQueue(label: "atlas.camera.format-check")
#endif

    override init() {
        super.init()
        session.delegate = self
        session.delegateQueue = .main
    }

    var shouldRenderCamera: Bool {
        stateLock.lock()
        defer { stateLock.unlock() }
        return requestedRunning
    }

    func start() {
        cancelControlledCapture(error: "Se cambió la cámara antes de iniciar la grabación")
        startSession()
    }

    private func startSession() {
        captureRecorder.stop()
        guard ARWorldTrackingConfiguration.isSupported else {
            setRequestedRunning(false)
            publish(running: false, status: "ARKit no disponible en este dispositivo")
            return
        }

        let configuration = ARWorldTrackingConfiguration()
        configuration.worldAlignment = .gravity
        configuration.planeDetection = []
        configuration.environmentTexturing = .none

        let formats = ARWorldTrackingConfiguration.supportedVideoFormats
        let requestedFormat = preferredFormat(formats, deviceType: lensPreference.captureDeviceType)
        let wideFallback = preferredFormat(formats, deviceType: .builtInWideAngleCamera)
        if let format = requestedFormat ?? wideFallback {
            configuration.videoFormat = format
        }

        let selectedType = configuration.videoFormat.captureDeviceType
        activeLensKey = selectedType == .builtInUltraWideCamera ? "ultraWide" : "wide"
        activeLensName = selectedType == .builtInUltraWideCamera ? "0.5×" : "1×"
        ultraWideFallback = lensPreference == .ultraWide
            && selectedType != .builtInUltraWideCamera
#if DEBUG
        recordFormatDiagnostic(available: formats, selected: configuration.videoFormat)
#endif

        setRequestedRunning(true)
        publish(running: true, status: "Iniciando cámara \(activeLensName)…")
        fusionEncoder.resetMotionHistory()
        session.run(configuration, options: [.resetTracking, .removeExistingAnchors])
    }

    private func preferredFormat(_ formats: [ARConfiguration.VideoFormat], deviceType: AVCaptureDevice.DeviceType) -> ARConfiguration.VideoFormat? {
        let matching = formats.filter { $0.captureDevicePosition == .back && $0.captureDeviceType == deviceType }
        let sixty = matching.filter { $0.framesPerSecond == 60 }
        let thirty = matching.filter { $0.framesPerSecond == 30 }
        let candidates = !sixty.isEmpty ? sixty : (!thirty.isEmpty ? thirty : matching)
        // Keep useful image detail at <=1920 pixels on the long edge. If the
        // requested rate only offers larger images, choose its smallest format.
        let moderate = candidates.filter { max($0.imageResolution.width, $0.imageResolution.height) <= 1920 }
        let pool = moderate.isEmpty ? candidates : moderate
        return pool.sorted {
            let firstArea = $0.imageResolution.width * $0.imageResolution.height
            let secondArea = $1.imageResolution.width * $1.imageResolution.height
            return moderate.isEmpty ? firstArea < secondArea : firstArea > secondArea
        }.first
    }

#if DEBUG
    private func recordFormatDiagnostic(available: [ARConfiguration.VideoFormat], selected: ARConfiguration.VideoFormat) {
        guard ProcessInfo.processInfo.arguments.contains("--atlas-check-camera-projection") else { return }
        func describe(_ format: ARConfiguration.VideoFormat) -> [String: Any] {
            ["capture_device_type": format.captureDeviceType.rawValue,
             "capture_device_position": format.captureDevicePosition.rawValue,
             "width_px": Int(format.imageResolution.width), "height_px": Int(format.imageResolution.height),
             "frames_per_second": format.framesPerSecond]
        }
        let document: [String: Any] = [
            "schema_version": 1, "configured_unix_s": Date().timeIntervalSince1970,
            "requested_lens": lensPreference.rawValue, "selected_lens": activeLensKey,
            "ultra_wide_fallback": ultraWideFallback, "selected_format": describe(selected),
            "available_formats": available.map(describe),
            "selection_policy": "Requested rear lens, else existing wide fallback; prefer60fps, else30fps. Within chosen rate prefer largest format with long edge<=1920px, else smallest available.",
            "actual_frame_rate_measured": false,
            "note": "Configured ARKit format only. Measure emitted ARFrame/pose timestamps to verify achieved cadence; no clock alignment or calibration flag changed.",
        ]
        guard let data = try? JSONSerialization.data(withJSONObject: document, options: [.prettyPrinted, .sortedKeys]),
              let directory = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first else { return }
        let destination = directory.appendingPathComponent("ATLASCameraFormats.json")
        formatDiagnosticQueue.async {
            do { try data.write(to: destination, options: .atomic) }
            catch { print("[ATLAS CAMERA] format diagnostic write failed: \(error)") }
        }
        print("[ATLAS CAMERA] configured \(activeLensKey) \(Int(selected.imageResolution.width))x\(Int(selected.imageResolution.height)) at \(selected.framesPerSecond)fps; available=\(available.count)")
    }
#endif

    func pause() {
        cancelControlledCapture(error: "Cámara detenida antes de iniciar la grabación")
        captureRecorder.stop()
        setRequestedRunning(false)
        session.pause()
        publish(running: false, status: "Cámara detenida")
    }

    func toggleDisplayMode() {
        displayMode = displayMode == .rgbCloud ? .calibrationOverlay : .rgbCloud
    }

    /// Changes presentation only; never restarts ARKit or interrupts recording.
    func showCameraView() {
        cameraPreviewRequested = true
        displayMode = .calibrationOverlay
    }

    func showMapView() {
        cameraPreviewRequested = false
    }

    /// Called only after a fresh private control command has been accepted.
    /// Waiting for a new normal-tracking ARFrame avoids recording an empty run.
    @discardableResult
    func beginControlledCapture(sessionID: UUID, profile: DeviceCalibrationProfile, streamOnly: Bool) -> Bool {
        precondition(Thread.isMainThread)
        guard !captureRecorder.isRecording, !captureRecorder.isFinishing,
              !isControlledCapturePending else { return false }
        controlledCaptureSessionID = sessionID
        controlledCaptureError = nil
        pendingCaptureProfile = profile
        pendingStreamOnly = streamOnly
        pendingAfterFrameTimestamp = session.currentFrame?.timestamp ?? -Double.infinity
        isControlledCapturePending = true
        let timeout = DispatchWorkItem { [weak self] in
            guard let self, self.isControlledCapturePending,
                  self.controlledCaptureSessionID == sessionID else { return }
            self.cancelControlledCapture(error: "No llegó una imagen con tracking normal en 30 segundos")
        }
        pendingCaptureTimeout = timeout
        DispatchQueue.main.asyncAfter(deadline: .now() + 30, execute: timeout)
        let activate = { [weak self] in
            guard let self, self.isControlledCapturePending,
                  self.controlledCaptureSessionID == sessionID else { return }
            self.lensPreference = .wide
            self.startSession()
            if !self.shouldRenderCamera || self.activeLensKey != "wide" {
                self.cancelControlledCapture(error: "No se pudo activar la cámara trasera 1×")
            }
        }
        switch AVCaptureDevice.authorizationStatus(for: .video) {
        case .authorized: activate()
        case .notDetermined:
            AVCaptureDevice.requestAccess(for: .video) { [weak self] allowed in
                DispatchQueue.main.async {
                    guard let self, self.isControlledCapturePending,
                          self.controlledCaptureSessionID == sessionID else { return }
                    if allowed { activate() }
                    else { self.cancelControlledCapture(error: "Permiso de cámara denegado") }
                }
            }
        default: cancelControlledCapture(error: "Permite Cámara en Ajustes → ATLAS Viewer")
        }
        return true
    }

    func cancelControlledCapture(error: String? = nil) {
        guard isControlledCapturePending else { return }
        pendingCaptureTimeout?.cancel(); pendingCaptureTimeout = nil
        pendingCaptureProfile = nil
        isControlledCapturePending = false
        controlledCaptureError = error
    }

    private func startControlledCaptureIfReady(_ frame: ARFrame) {
        guard isControlledCapturePending, let id = controlledCaptureSessionID,
              let profile = pendingCaptureProfile,
              frame.timestamp > pendingAfterFrameTimestamp,
              case .normal = frame.camera.trackingState else { return }
        cancelControlledCapture()
        if !captureRecorder.start(profile: profile, lens: activeLensKey, macSessionID: id, streamOnly: pendingStreamOnly) {
            controlledCaptureError = captureRecorder.statusText
        }
    }

    func selectLens(_ lens: CameraLensPreference) {
        guard lens != lensPreference else { return }
        lensPreference = lens
        if shouldRenderCamera {
            start()
        }
    }

    func session(_ session: ARSession, cameraDidChangeTrackingState camera: ARCamera) {
        let status: String
        switch camera.trackingState {
        case .normal:
            status = ultraWideFallback
                ? "Cámara RGB 1× activa · 0.5× no disponible"
                : "Cámara RGB \(activeLensName) activa"
        case .notAvailable:
            status = "Tracking ARKit no disponible"
        case let .limited(reason):
            switch reason {
            case .initializing:
                status = "Inicializando ARKit…"
            case .excessiveMotion:
                status = "Mueve el equipo más despacio"
            case .insufficientFeatures:
                status = "La cámara necesita más textura o luz"
            case .relocalizing:
                status = "Relocalizando ARKit…"
            @unknown default:
                status = "Tracking ARKit limitado"
            }
        }
        publish(running: shouldRenderCamera, status: status)
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        cancelControlledCapture(error: error.localizedDescription)
        DispatchQueue.main.async { [weak self] in self?.captureRecorder.stop() }
        setRequestedRunning(false)
        publish(running: false, status: "Error de cámara: \(error.localizedDescription)")
    }

    func sessionWasInterrupted(_ session: ARSession) {
        cancelControlledCapture(error: "iOS interrumpió la cámara antes de iniciar la grabación")
        DispatchQueue.main.async { [weak self] in self?.captureRecorder.stop() }
        fusionEncoder.setActive(enabled: false, lens: activeLensKey)
        publish(running: shouldRenderCamera, status: "Cámara interrumpida")
    }

    func sessionInterruptionEnded(_ session: ARSession) {
        DispatchQueue.main.async { [weak self] in
            guard let self, self.shouldRenderCamera else { return }
            self.start()
        }
    }

    private func setRequestedRunning(_ value: Bool) {
        stateLock.lock()
        requestedRunning = value
        stateLock.unlock()
        updateFusionState()
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        guard shouldRenderCamera else { return }
        startControlledCaptureIfReady(frame)
        captureRecorder.submit(frame)
        fusionEncoder.submit(frame)
    }

    private func publish(running: Bool, status: String) {
        DispatchQueue.main.async { [weak self] in
            self?.isRunning = running
            self?.statusText = status
        }
    }
}
