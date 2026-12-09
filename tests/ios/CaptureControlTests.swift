import Combine
import Foundation

// In-memory hardware stand-ins: the real coordinator/parser below operate only
// on this test's temporary app-container directory. No camera/network is opened.
struct DeviceCalibrationProfile { let id: String; let verified: Bool }
final class CalibrationStore {
    let profiles = [DeviceCalibrationProfile(id: "manual-profile", verified: false),
                    DeviceCalibrationProfile(id: "experimental.RGB-v2", verified: false)]
    // Observe the production store's persistence-setting property boundary;
    // tests never modify the user's real UserDefaults or bundled catalog.
    var selectedProfileID = "manual-profile" {
        didSet { persistedProfileID = selectedProfileID; selectionWrites += 1 }
    }
    private(set) var persistedProfileID: String?
    private(set) var selectionWrites = 0
    var selectedProfile: DeviceCalibrationProfile { profiles.first { $0.id == selectedProfileID }! }
}
final class AtlasConnection {
    var isConnected = false
    var hosts: [String] = []
    var browseCount = 0
    var sentCameraFrames = 0
    var sentImages = 0
    var observedRgbRequests: [Bool] = []
    func setObservedRgbOnly(_ enabled: Bool) { observedRgbRequests.append(enabled) }
    func connect(host: String) { hosts.append(host) }
    func startBrowsing() { browseCount += 1 }
    func sendCameraImage(_ data: Data, completion: @escaping () -> Void) {
        sentImages += 1; completion()
    }
}
final class CameraFusionEncoder {
    typealias Sender = (Data, @escaping () -> Void) -> Void
    private(set) var profileID: String?
    private(set) var configureCount = 0
    private var sender: Sender?
    func configure(profile: DeviceCalibrationProfile, sender: @escaping Sender) {
        profileID = profile.id; configureCount += 1; self.sender = sender
    }
    func testSend() { sender?(Data([1]), {}) }
}
final class CameraCaptureRecorder: ObservableObject {
    @Published var isRecording = false
    @Published var isFinishing = false
    var macSessionID: UUID?
    var recordingDirectory: String?
    var completedSuccessfully = false
    @Published var statusText = "idle"
    var keyframes = 4
    var poses = 50
    var stopCount = 0
    func recordedCounts() -> (keyframes: Int, poses: Int) { (keyframes, poses) }
    func stop() {
        guard isRecording else { return }
        stopCount += 1; isRecording = false; isFinishing = true
    }
}
final class CameraSessionController {
    let captureRecorder = CameraCaptureRecorder()
    let fusionEncoder = CameraFusionEncoder()
    var fusionEnabled = false
    var cameraPreviewRequested = true
    var beginProfileID: String?
    var encoderProfileIDAtBegin: String?
    var fusionEnabledAtBegin = false
    var cameraPreviewRequestedAtBegin = true
    var isControlledCapturePending = false
    var controlledCaptureSessionID: UUID?
    var controlledCaptureError: String?
    var beginCount = 0
    var paused = false
    func pause() { paused = true }
    private(set) var streamOnly = false
    func beginControlledCapture(sessionID: UUID, profile: DeviceCalibrationProfile, streamOnly: Bool) -> Bool {
        self.streamOnly = streamOnly
        beginProfileID = profile.id
        encoderProfileIDAtBegin = fusionEncoder.profileID
        fusionEnabledAtBegin = fusionEnabled
        cameraPreviewRequestedAtBegin = cameraPreviewRequested
        fusionEncoder.testSend()
        beginCount += 1; controlledCaptureSessionID = sessionID
        isControlledCapturePending = true; controlledCaptureError = nil
        return true
    }
    func showMapView() { cameraPreviewRequested = false }
    func cancelControlledCapture(error: String? = nil) {
        isControlledCapturePending = false; controlledCaptureError = error
    }
    func normalFrameArrived() {
        captureRecorder.macSessionID = controlledCaptureSessionID
        captureRecorder.recordingDirectory = streamOnly ? nil : "ATLASCaptures/\(UUID().uuidString)"
        if streamOnly { captureRecorder.keyframes = 0; captureRecorder.poses = 0 }
        isControlledCapturePending = false
        captureRecorder.isRecording = true
    }
    func completed() {
        captureRecorder.completedSuccessfully = true
        captureRecorder.isFinishing = false
    }
}

private enum Failure: Error { case failed(String) }
private func require(_ value: @autoclosure () throws -> Bool, _ message: String) throws {
    if try !value() { throw Failure.failed(message) }
}

@main
struct CaptureControlTests {
    static func payload(session: UUID = UUID(), command: UUID = UUID(), action: String = "start",
                        host: String? = nil, profile: String? = nil) -> [String: Any] {
        let now = Date().timeIntervalSince1970
        var result: [String: Any] = ["schema_version": 1, "command_id": command.uuidString.lowercased(),
                                    "session_id": session.uuidString.lowercased(), "action": action,
                                    "issued_unix_s": now, "expires_unix_s": now + 60]
        if let host { result["host"] = host }
        if let profile { result["rgb_preview_profile_id"] = profile }
        return result
    }
    static func data(_ object: [String: Any]) throws -> Data {
        try JSONSerialization.data(withJSONObject: object, options: [.sortedKeys])
    }
    static func state(_ root: URL) throws -> [String: Any] {
        try JSONSerialization.jsonObject(with: Data(contentsOf: root.appendingPathComponent("status.json"))) as! [String: Any]
    }
    static func write(_ object: [String: Any], to root: URL) throws {
        try data(object).write(to: root.appendingPathComponent("request.json"), options: .atomic)
    }
    static func sandbox(_ body: (URL) throws -> Void) throws {
        let root = FileManager.default.temporaryDirectory.appendingPathComponent("atlas-control-tests-\(UUID())")
        defer { try? FileManager.default.removeItem(at: root) }
        try body(root)
    }
    static func parserTests() throws {
        let now = Date().timeIntervalSince1970
        for host in [nil, "192.168.100.160", "Atlas-Mac.local:47778", "[::1]:47777"] as [String?] {
            let parsed = try CaptureControlCommand.decode(data(payload(host: host)), now: now)
            try require(parsed.action == .start, "valid start rejected")
            try require((parsed.address != nil) == (host != nil), "optional host mishandled")
        }
        let base = payload()
        let mutations: [[String: Any]] = [
            ["schema_version": 2], ["command_id": "not-a-uuid"], ["session_id": "../../unsafe"],
            ["action": "restart"], ["issued_unix_s": now + 6, "expires_unix_s": now + 30],
            ["expires_unix_s": now - 1], ["expires_unix_s": now + 121],
            ["issued_unix_s": true], ["unknown": "ignored?"], ["host": "https://host.local"],
            ["host": "host.local/path"], ["host": "256.2.3.4"], ["host": "a.local?token=secret"],
            ["host": "user@host.local"], ["host": " 192.168.1.1"], ["host": ""],
            ["action": "stop", "host": "host.local"],
            ["stream_only": true], ["stream_only": "true", "rgb_preview_profile_id": "rgb"],
            ["action": "stop", "stream_only": true],
            ["rgb_preview_profile_id": ""], ["rgb_preview_profile_id": String(repeating: "x", count: 129)],
            ["rgb_preview_profile_id": "profile/path"], ["rgb_preview_profile_id": "profile name"],
            ["rgb_preview_profile_id": "á-profile"], ["rgb_preview_profile_id": "bad\nname"],
            ["rgb_preview_profile_id": 42], ["rgb_preview_profile_id": true],
            ["rgb_preview_profile_id": NSNull()],
            ["action": "stop", "rgb_preview_profile_id": "experimental.RGB-v2"],
            ["action": "stop", "rgb_preview_profile_id": NSNull()]
        ]
        for changed in mutations {
            let value = base.merging(changed) { _, replacement in replacement }
            do {
                _ = try CaptureControlCommand.decode(data(value), now: now)
                throw Failure.failed("Accepted malformed request \(changed)")
            } catch is Failure { throw Failure.failed("Accepted malformed request \(changed)") }
            catch { }
        }
        do {
            _ = try CaptureControlCommand.decode(Data(repeating: 32, count: 8193), now: now)
            throw Failure.failed("Accepted oversized request")
        } catch is Failure { throw Failure.failed("Accepted oversized request") }
        catch { }
        for id in ["experimental.RGB-v2", String(repeating: "x", count: 128)] {
            let parsed = try CaptureControlCommand.decode(data(payload(profile: id)), now: now)
            try require(parsed.rgbPreviewProfileID == id, "valid profile identifier lost")
        }
        try require(try CaptureControlCommand.decode(data(payload()), now: now).rgbPreviewProfileID == nil,
                    "ordinary START acquired a preview profile")
    }
    static func previewProfileTests() throws {
        try sandbox { root in
            let camera = CameraSessionController(), network = AtlasConnection()
            let control = CameraCaptureControl(camera: camera, calibration: CalibrationStore(),
                                               connection: network, directory: root)
            control.poll()
            let id = UUID()
            var start = payload(session: id, profile: "experimental.RGB-v2")
            start["stream_only"] = true
            network.sentCameraFrames = 12
            try write(start, to: root)
            control.poll()
            try require(camera.streamOnly, "stream-only mode was lost")
            camera.normalFrameArrived()
            network.sentCameraFrames += 3
            control.poll()
            let active = try state(root)
            try require(active["state"] as? String == "recording" && active["stream_only"] as? Bool == true
                        && active["transmitted_frames"] as? Int == 3 && active["keyframes"] as? Int == 0
                        && active["recording_directory"] is NSNull, "stream-only progress mismatch")
            try write(payload(session: id, action: "stop"), to: root)
            control.poll(); camera.completed(); control.poll()
            let end = try state(root)
            try require(end["state"] as? String == "complete" && end["stream_only"] as? Bool == true
                        && camera.paused, "stream-only STOP did not close camera")
        }
        try sandbox { root in
            let camera = CameraSessionController(), network = AtlasConnection(), calibration = CalibrationStore()
            let control = CameraCaptureControl(camera: camera, calibration: calibration, connection: network,
                                               directory: root)
            control.poll()
            let session = UUID(), profile = "experimental.RGB-v2"
            try write(payload(session: session, profile: profile), to: root)
            control.poll(); control.poll()
            try require(camera.beginCount == 1, "preview START did not start exactly once")
            try require(network.observedRgbRequests == [true] && control.rgbMapSessionID == session,
                        "preview START failed to select the observed-only map for this session")
            try require(calibration.selectedProfileID == profile && calibration.persistedProfileID == profile
                        && calibration.selectionWrites == 1, "exact profile was not persisted through selection setter")
            try require(camera.beginProfileID == profile && camera.encoderProfileIDAtBegin == profile,
                        "recording began before encoder/profile selection")
            try require(camera.fusionEnabledAtBegin && !camera.cameraPreviewRequestedAtBegin,
                        "preview START failed to enable uplink/show map before recording")
            try require(network.sentImages == 1, "encoder sender was not wired to the existing connection before begin")
            try require(!calibration.selectedProfile.verified, "profile verification changed")
            try require(try state(root)["rgb_preview_profile_id"] as? String == profile && state(root)["observed_rgb_only"] as? Bool == true,
                        "pending ACK lacks accepted profile")
            camera.normalFrameArrived(); control.poll()
            try require(try state(root)["rgb_preview_profile_id"] as? String == profile && state(root)["observed_rgb_only"] as? Bool == true,
                        "recording ACK lacks accepted profile")
            try write(payload(session: session, action: "stop"), to: root); control.poll()
            try require(try state(root)["rgb_preview_profile_id"] == nil && state(root)["observed_rgb_only"] == nil,
                        "STOP ACK should not claim an RGB preview")
            camera.completed(); control.poll()
        }
        try sandbox { root in
            let camera = CameraSessionController(), network = AtlasConnection(), calibration = CalibrationStore()
            let control = CameraCaptureControl(camera: camera, calibration: calibration, connection: network,
                                               directory: root)
            control.poll()
            try write(payload(profile: "uninstalled-profile"), to: root); control.poll(); control.poll()
            let rejected = try state(root)
            try require(rejected["state"] as? String == "rejected"
                        && (rejected["error"] as? String)?.contains("no está instalado") == true,
                        "unknown profile did not produce a clear rejection")
            try require(rejected["rgb_preview_profile_id"] == nil, "rejection falsely acknowledged requested profile")
            try require(camera.beginCount == 0 && camera.fusionEncoder.configureCount == 0
                        && calibration.selectionWrites == 0 && !camera.fusionEnabled
                        && camera.cameraPreviewRequested && network.browseCount == 0 && network.observedRgbRequests.isEmpty,
                        "unknown profile changed capture, selection, uplink or connection")
            try write(payload(), to: root); control.poll()
            try require(camera.beginProfileID == "manual-profile"
                        && camera.fusionEncoder.configureCount == 0 && calibration.selectionWrites == 0
                        && network.observedRgbRequests == [false] && control.rgbMapSessionID == nil,
                        "ordinary START unexpectedly overrides selected profile")
            try require(try state(root)["rgb_preview_profile_id"] == nil, "ordinary START falsely claimed preview")
        }
        for busyState in 0..<3 {
            try sandbox { root in
                let camera = CameraSessionController(), calibration = CalibrationStore()
                camera.captureRecorder.isRecording = busyState == 0
                camera.captureRecorder.isFinishing = busyState == 1
                camera.isControlledCapturePending = busyState == 2
                let control = CameraCaptureControl(camera: camera, calibration: calibration,
                                                   connection: AtlasConnection(), directory: root)
                control.poll()
                try write(payload(profile: "experimental.RGB-v2"), to: root); control.poll()
                try require(try state(root)["state"] as? String == "rejected", "busy preview START not rejected")
                try require(try state(root)["rgb_preview_profile_id"] == nil, "busy ACK falsely accepted profile")
                try require(camera.beginCount == 0 && calibration.selectedProfileID == "manual-profile"
                            && calibration.selectionWrites == 0 && camera.fusionEncoder.configureCount == 0
                            && !camera.fusionEnabled && camera.cameraPreviewRequested,
                            "busy preview request changed manual capture/profile")
            }
        }
    }
    static func lifecycleTests() throws {
        try sandbox { root in
            let camera = CameraSessionController(), network = AtlasConnection()
            let control = CameraCaptureControl(camera: camera, calibration: CalibrationStore(), connection: network,
                                               directory: root)
            control.poll()
            let session = UUID(), startID = UUID()
            try write(payload(session: session, command: startID, host: "Atlas-Mac.local:47778"), to: root)
            control.poll(); control.poll()
            try require(camera.beginCount == 1 && !camera.captureRecorder.isRecording, "start duplicated or recorded before frame")
            try require(try state(root)["state"] as? String == "pending", "missing pending ACK")
            try require((try state(root)["free_disk_bytes"] as? NSNumber)?.int64Value ?? -1 >= 0,
                        "ACK omitted available local capture capacity")
            try require(network.hosts == ["atlas-mac.local:47778"], "wrong endpoint")
            camera.normalFrameArrived(); control.poll()
            try require(try state(root)["state"] as? String == "recording", "normal frame did not produce recording ACK")
            try require(try state(root)["pose_samples"] as? Int == 50, "missing pose count")
            let wrongStop = payload(action: "stop")
            try write(wrongStop, to: root); control.poll(); control.poll()
            try require(camera.captureRecorder.stopCount == 0, "wrong session stopped capture")
            try require(try state(root)["state"] as? String == "rejected", "negative ACK overwritten")
            let stopID = UUID()
            try write(payload(session: session, command: stopID, action: "stop"), to: root)
            control.poll()
            try require(camera.captureRecorder.stopCount == 1, "matching STOP ignored")
            try require(try state(root)["state"] as? String == "stopping", "complete emitted before draining")
            camera.completed(); control.poll()
            let complete = try state(root)
            try require(complete["state"] as? String == "complete", "missing complete ACK")
            try require(complete["command_id"] as? String == stopID.uuidString.lowercased(), "ACK command mismatch")
            try require((complete["recording_directory"] as? String)?.hasPrefix("ATLASCaptures/") == true, "missing relative path")
            camera.captureRecorder.macSessionID = nil
            control.poll()
            try require(try state(root)["state"] as? String == "complete", "later manual state changed final ACK")
            try write(payload(session: session), to: root); control.poll()
            try require(camera.beginCount == 1, "old session restarted")
        }
    }
    static func manualAndRestartTests() throws {
        try sandbox { root in
            let camera = CameraSessionController(), network = AtlasConnection()
            camera.captureRecorder.isRecording = true // manual: no Mac session tag
            let control = CameraCaptureControl(camera: camera, calibration: CalibrationStore(), connection: network,
                                               directory: root)
            control.poll()
            try write(payload(action: "stop"), to: root); control.poll()
            try require(camera.captureRecorder.stopCount == 0, "manual capture stopped")
            try write(payload(), to: root); control.poll()
            camera.captureRecorder.isRecording = false; control.poll()
            try require(camera.beginCount == 0, "busy rejected start ran later")
        }
        try sandbox { root in
            let session = UUID()
            do {
                let camera = CameraSessionController()
                let control = CameraCaptureControl(camera: camera, calibration: CalibrationStore(),
                                                   connection: AtlasConnection(), directory: root)
                control.poll()
                try Data("{\"schema_version\":".utf8).write(to: root.appendingPathComponent("request.json"))
                control.poll()
                try require(camera.beginCount == 0, "partial JSON executed")
                try write(payload(session: session), to: root); control.poll()
                try require(camera.beginCount == 1, "complete JSON not retried")
            }
            let freshCamera = CameraSessionController()
            let fresh = CameraCaptureControl(camera: freshCamera, calibration: CalibrationStore(),
                                              connection: AtlasConnection(), directory: root)
            fresh.poll()
            try require(freshCamera.beginCount == 0, "relaunch repeated START")
            try require(try state(root)["state"] as? String == "failed", "stale recording ACK not invalidated")
            try write(payload(session: session), to: root); fresh.poll()
            try require(freshCamera.beginCount == 0, "new command replayed old session")
        }
    }
    static func pendingStopAndBackgroundTests() throws {
        try sandbox { root in
            let camera = CameraSessionController(), network = AtlasConnection()
            let control = CameraCaptureControl(camera: camera, calibration: CalibrationStore(),
                                               connection: network, directory: root)
            control.poll()
            let first = UUID()
            try write(payload(session: first), to: root); control.poll()
            try require(network.browseCount == 1, "absent host did not request discovery")
            try write(payload(session: first, action: "stop"), to: root); control.poll()
            try require(!camera.isControlledCapturePending && camera.captureRecorder.stopCount == 0,
                        "pending STOP touched an unrelated recorder")
            try require(try state(root)["state"] as? String == "complete", "cancelled pending request not acknowledged")
            let second = UUID()
            try write(payload(session: second), to: root); control.poll()
            control.enteredBackground(); control.poll()
            try require(!camera.isControlledCapturePending, "background left pending START armed")
            try require(try state(root)["state"] as? String == "failed", "background interruption not reported")
            try require(camera.beginCount == 2, "foreground poll replayed interrupted command")
        }
    }
    static func persistentTimerTests() throws {
        try sandbox { root in
            let camera = CameraSessionController()
            let control = CameraCaptureControl(camera: camera, calibration: CalibrationStore(),
                                               connection: AtlasConnection(), directory: root, pollInterval: 0.04)
            defer { control.setForegroundActive(false) }
            control.setForegroundActive(true)
            let session = UUID()
            try write(payload(session: session), to: root)
            // More frequent recorder publication/activation than the timer's
            // interval must not recreate or starve its scheduled polls.
            func pump(_ duration: TimeInterval, updatingFrames: Bool = false) {
                let until = Date().addingTimeInterval(duration)
                while Date() < until {
                    control.setForegroundActive(true)
                    if updatingFrames {
                        camera.captureRecorder.keyframes += 1
                        camera.captureRecorder.poses += 6
                    }
                    camera.captureRecorder.statusText = UUID().uuidString
                    RunLoop.main.run(until: Date().addingTimeInterval(0.005))
                }
            }
            pump(0.15)
            try require(camera.beginCount == 1, "stable timer did not consume START")
            try require(try state(root)["state"] as? String == "pending", "timer missed pending ACK")
            camera.normalFrameArrived()
            pump(0.15, updatingFrames: true)
            let progressing = try state(root)
            try require(progressing["state"] as? String == "recording", "timer missed recording ACK")
            try require((progressing["keyframes"] as? Int ?? 0) > 4, "frame progress starved timer ACK")
            try require((progressing["pose_samples"] as? Int ?? 0) > 50, "pose progress starved timer ACK")
            try write(payload(session: session, action: "stop"), to: root)
            pump(0.15, updatingFrames: true)
            try require(camera.captureRecorder.stopCount == 1, "timer missed STOP during frequent image updates")
            try require(try state(root)["state"] as? String == "stopping", "timer missed draining ACK")
            camera.completed()
            pump(0.10)
            try require(try state(root)["state"] as? String == "complete", "timer missed final ACK")

            control.setForegroundActive(false)
            try write(payload(), to: root)
            RunLoop.main.run(until: Date().addingTimeInterval(0.12))
            try require(camera.beginCount == 1, "inactive timer consumed START")
            control.setForegroundActive(true)
            try require(camera.beginCount == 2, "foreground did not immediately consume waiting command")
            control.enteredBackground()
            try require(!camera.isControlledCapturePending, "background left pending capture armed")
            try require(try state(root)["state"] as? String == "failed", "background omitted failure ACK")
            control.setForegroundActive(true)
            pump(0.10)
            try require(camera.beginCount == 2, "foreground replayed interrupted capture")
        }
        try sandbox { root in
            weak var released: CameraCaptureControl?
            do {
                let control = CameraCaptureControl(camera: CameraSessionController(), calibration: CalibrationStore(),
                                                   connection: AtlasConnection(), directory: root, pollInterval: 0.04)
                released = control
                control.setForegroundActive(true)
            }
            try require(released == nil, "timer retained coordinator after app ownership ended")
        }
    }
    static func main() throws {
        try parserTests()
        try previewProfileTests()
        try lifecycleTests()
        try manualAndRestartTests()
        try pendingStopAndBackgroundTests()
        try persistentTimerTests()
        print("CaptureControlTests: parser, exact preview profile selection before capture, ownership, ACKs, replay protection, relaunch and foreground polling passed")
    }
}
