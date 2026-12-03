import Combine
import Foundation

/// Polls only the app's private Documents folder. No public URL can start a
/// camera. A paired Mac writes commands via devicectl appDataContainer access.
final class CameraCaptureControl: ObservableObject {
    @Published private(set) var statusText: String?
    @Published private(set) var rgbMapSessionID: UUID?
    private let camera: CameraSessionController
    private let calibration: CalibrationStore
    private let connection: AtlasConnection
    private let directoryOverride: URL?
    private let pollInterval: TimeInterval
    private var subscription: AnyCancellable?
    private var pollingTimer: Timer?
    private var root: URL?
    private var command: CaptureControlCommand?
    private var acceptedPreviewProfileID: String?
    private var streamOnly = false
    private var initialSentFrames = 0
    private var ownedSession: UUID?
    private var cancelledBeforeRecording = false
    private var forcedError: String?
    private var terminal = true
    private var rejection: [String: Any]?

    init(camera: CameraSessionController, calibration: CalibrationStore, connection: AtlasConnection,
         directory: URL? = nil, pollInterval: TimeInterval = 1) {
        precondition(pollInterval.isFinite && pollInterval > 0)
        self.camera = camera
        self.calibration = calibration
        self.connection = connection
        directoryOverride = directory
        self.pollInterval = pollInterval
        subscription = camera.captureRecorder.$isRecording
            .combineLatest(camera.captureRecorder.$isFinishing)
            .sink { [weak self] _, _ in
                // Published emits before assignment. Read the settled recorder
                // state next turn, including completion while the UI is inactive.
                DispatchQueue.main.async { [weak self] in self?.refreshStatus() }
            }
    }

    deinit { pollingTimer?.invalidate() }

    /// The app-owned coordinator retains this timer independently of SwiftUI
    /// body updates. Repeated activation must not postpone the next poll: image
    /// progress can redraw ContentView more often than the polling interval.
    func setForegroundActive(_ active: Bool) {
        precondition(Thread.isMainThread)
        guard active else {
            pollingTimer?.invalidate()
            pollingTimer = nil
            return
        }
        guard pollingTimer == nil else { return }
        let timer = Timer(timeInterval: pollInterval, repeats: true) { [weak self] _ in
            self?.poll()
        }
        timer.tolerance = pollInterval * 0.1
        pollingTimer = timer
        RunLoop.main.add(timer, forMode: .common)
        poll()
    }

    func poll() {
        precondition(Thread.isMainThread)
        do {
            try prepareDirectory()
            guard let root else { return }
            let request = root.appendingPathComponent("request.json")
            if let data = readSmallFile(request),
               let next = try? CaptureControlCommand.decode(data, now: Date().timeIntervalSince1970) {
                let receipt = root.appendingPathComponent("commands")
                    .appendingPathComponent(next.commandID.uuidString.lowercased() + ".json")
                if !FileManager.default.fileExists(atPath: receipt.path) {
                    // Consume before acting: repeated polls, relaunches and a
                    // rejected busy request must never start a later recording.
                    try data.write(to: receipt, options: .atomic)
                    try handle(next, originalData: data)
                }
            }
            refreshStatus()
        } catch {
            statusText = "Control de captura: \(error.localizedDescription)"
        }
    }

    func enteredBackground() {
        setForegroundActive(false)
        guard let ownedSession, !terminal else { return }
        forcedError = "La app pasó a segundo plano; mantén ATLAS abierto y el dispositivo desbloqueado"
        if camera.controlledCaptureSessionID == ownedSession {
            camera.cancelControlledCapture(error: forcedError)
        }
        if camera.captureRecorder.macSessionID == ownedSession { camera.captureRecorder.stop() }
        refreshStatus()
    }

    private func prepareDirectory() throws {
        guard root == nil else { return }
        let directory = try directoryOverride ?? FileManager.default.url(
            for: .documentDirectory, in: .userDomainMask, appropriateFor: nil, create: true)
            .appendingPathComponent("ATLASControl", isDirectory: true)
        try FileManager.default.createDirectory(at: directory.appendingPathComponent("commands"),
                                                withIntermediateDirectories: true)
        try FileManager.default.createDirectory(at: directory.appendingPathComponent("sessions"),
                                                withIntermediateDirectories: true)
        root = directory
        // An interrupted process cannot resume recording by replaying request.json.
        // Invalidate its old ACK so a supervisor cannot mistake it for a live camera.
        if let data = readSmallFile(directory.appendingPathComponent("status.json")),
           var previous = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any],
           let state = previous["state"] as? String, ["pending", "recording", "stopping"].contains(state) {
            previous["state"] = "failed"
            previous["error"] = "ATLAS se reinició; la captura anterior no se reanuda automáticamente"
            previous["updated_unix_s"] = Date().timeIntervalSince1970
            try writeStatus(previous)
        }
    }

    private func readSmallFile(_ url: URL) -> Data? {
        guard let handle = try? FileHandle(forReadingFrom: url) else { return nil }
        defer { try? handle.close() }
        guard let data = try? handle.read(upToCount: 8193), data.count <= 8192 else { return nil }
        return data
    }

    private func handle(_ next: CaptureControlCommand, originalData: Data) throws {
        guard let root else { return }
        let recorder = camera.captureRecorder
        switch next.action {
        case .start:
            guard !recorder.isRecording, !recorder.isFinishing,
                  !camera.isControlledCapturePending else {
                try reject(next, reason: "Ya hay una grabación o un inicio pendiente; no se modificó")
                return
            }
            let claim = root.appendingPathComponent("sessions")
                .appendingPathComponent(next.sessionID.uuidString.lowercased() + ".json")
            guard !FileManager.default.fileExists(atPath: claim.path) else {
                try reject(next, reason: "Esta sesión ya se utilizó; crea un UUID nuevo")
                return
            }
            let requestedProfile: DeviceCalibrationProfile?
            if let id = next.rgbPreviewProfileID {
                guard let profile = calibration.profiles.first(where: { $0.id == id }) else {
                    try reject(next, reason: "El perfil RGB solicitado no está instalado: \(id)")
                    return
                }
                requestedProfile = profile
            } else { requestedProfile = nil }
            try originalData.write(to: claim, options: .atomic)
            command = next; ownedSession = next.sessionID; terminal = false
            streamOnly = next.streamOnly
            initialSentFrames = connection.sentCameraFrames
            acceptedPreviewProfileID = nil
            rejection = nil
            cancelledBeforeRecording = false; forcedError = nil
            connection.setObservedRgbOnly(requestedProfile != nil)
            rgbMapSessionID = requestedProfile == nil ? nil : next.sessionID
            if let profile = requestedProfile {
                // The property setter persists the exact catalog ID. Configure
                // synchronously: SwiftUI onChange may run after the first frame.
                calibration.selectedProfileID = profile.id
                camera.fusionEncoder.configure(profile: profile) { [weak connection] data, done in
                    guard let connection else { done(); return }
                    connection.sendCameraImage(data, completion: done)
                }
                camera.fusionEnabled = true
                camera.showMapView()
            }
            if camera.beginControlledCapture(sessionID: next.sessionID, profile: calibration.selectedProfile, streamOnly: next.streamOnly) {
                acceptedPreviewProfileID = requestedProfile?.id
            } else {
                forcedError = "La cámara está ocupada; no se inició la grabación"
            }
            if let address = next.address { connection.connect(host: address.displayAddress) }
            else if !connection.isConnected { connection.startBrowsing() }
        case .stop:
            guard ownedSession == next.sessionID,
                  (camera.isControlledCapturePending && camera.controlledCaptureSessionID == next.sessionID)
                    || recorder.macSessionID == next.sessionID else {
                try reject(next, reason: "STOP no coincide con una captura de esta sesión; no se modificó")
                return
            }
            command = next
            rejection = nil
            terminal = false
            if camera.isControlledCapturePending {
                camera.cancelControlledCapture()
                cancelledBeforeRecording = true
            }
            if recorder.macSessionID == next.sessionID { recorder.stop() }
        }
    }

    private func reject(_ rejected: CaptureControlCommand, reason: String) throws {
        statusText = reason
        let value = statusObject(for: rejected, state: "rejected", directory: nil,
                                 keyframes: 0, poses: 0, error: reason)
        rejection = value
        try writeStatus(value)
    }

    private func refreshStatus() {
        // Keep the last command's negative ACK observable until a new command;
        // do not immediately overwrite it with another session's heartbeat.
        guard rejection == nil else { return }
        // Preserve a final ACK when the user later starts an unrelated manual
        // recording; only a new accepted command may replace that result.
        guard !terminal, let command, let ownedSession else { return }
        let recorder = camera.captureRecorder
        let matches = recorder.macSessionID == ownedSession
        let counts = matches ? recorder.recordedCounts() : (keyframes: 0, poses: 0)
        let state: String
        let error: String?
        if matches && recorder.isFinishing {
            state = "stopping"; error = forcedError
        } else if let forcedError {
            state = "failed"; error = forcedError
        } else if matches && recorder.isRecording {
            state = "recording"; error = nil
        } else if cancelledBeforeRecording {
            state = "complete"; error = nil
        } else if camera.isControlledCapturePending && camera.controlledCaptureSessionID == ownedSession {
            state = "pending"; error = nil
        } else if matches && recorder.completedSuccessfully {
            state = "complete"; error = nil
        } else {
            state = "failed"
            error = camera.controlledCaptureError ?? (matches ? recorder.statusText : "No se inició la grabación")
        }
        terminal = ["complete", "failed"].contains(state)
        if terminal && streamOnly && camera.controlledCaptureSessionID == ownedSession && !recorder.isRecording {
            camera.pause()
        }
        switch state {
        case "pending": statusText = "Preparando cámara 1× · esperando tracking normal…"
        case "recording" where streamOnly: statusText = "Transmitiendo RGB a la Mac"
        case "complete" where streamOnly: statusText = "Transmisión RGB finalizada"
        case "recording": statusText = "Captura conjunta activa · \(counts.keyframes) imágenes"
        case "stopping": statusText = "Finalizando captura conjunta…"
        case "complete": statusText = "Captura conjunta guardada"
        default: statusText = error
        }
        do {
            try writeStatus(statusObject(for: command, state: state,
                                         directory: matches ? recorder.recordingDirectory : nil,
                                         keyframes: counts.keyframes, poses: counts.poses, error: error))
        } catch {
            statusText = "No se pudo escribir el estado de captura: \(error.localizedDescription)"
        }
    }

    private func statusObject(for command: CaptureControlCommand, state: String, directory: String?,
                              keyframes: Int, poses: Int, error: String?) -> [String: Any] {
        var result: [String: Any] = ["schema_version": 1, "command_id": command.commandID.uuidString.lowercased(),
         "session_id": command.sessionID.uuidString.lowercased(), "state": state,
         "recording_directory": directory.map { $0 as Any } ?? NSNull(),
         "keyframes": keyframes, "pose_samples": poses, "error": error.map { $0 as Any } ?? NSNull(),
         "updated_unix_s": Date().timeIntervalSince1970]
        if state != "rejected", streamOnly {
            result["stream_only"] = true
            result["transmitted_frames"] = connection.sentCameraFrames - initialSentFrames
        }
        if state != "rejected", command.action == .start, command.sessionID == ownedSession,
           let id = acceptedPreviewProfileID, command.rgbPreviewProfileID == id {
            result["rgb_preview_profile_id"] = id
            result["observed_rgb_only"] = true
        }
        if let root {
            // This is local capture capacity, not a promise about final transfer
            // size. Omit unavailable measurements rather than reporting zero.
            let values = try? root.resourceValues(forKeys: [.volumeAvailableCapacityForImportantUsageKey])
            if let available = values?.volumeAvailableCapacityForImportantUsage, available >= 0 {
                result["free_disk_bytes"] = UInt64(available)
            } else if let attributes = try? FileManager.default.attributesOfFileSystem(forPath: root.path),
                      let free = attributes[.systemFreeSize] as? NSNumber, free.int64Value >= 0 {
                result["free_disk_bytes"] = free.uint64Value
            }
        }
        return result
    }

    private func writeStatus(_ status: [String: Any]) throws {
        guard let root else { return }
        try JSONSerialization.data(withJSONObject: status, options: [.sortedKeys])
            .write(to: root.appendingPathComponent("status.json"), options: .atomic)
    }
}
