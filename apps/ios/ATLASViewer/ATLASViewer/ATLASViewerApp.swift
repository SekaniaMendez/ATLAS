import SwiftUI

@main
struct ATLASViewerApp: App {
    @StateObject private var pointCloud: PointCloudModel
    @StateObject private var geometry: LiveGeometryModel
    @StateObject private var connection: AtlasConnection
    @StateObject private var watchGuide = WatchGuidePublisher()
    @StateObject private var calibration: CalibrationStore
    @StateObject private var camera: CameraSessionController
    @StateObject private var capture: CameraCaptureRecorder
    @StateObject private var captureControl: CameraCaptureControl
    @State private var savedMapName: String?

    init() {
        let arguments = ProcessInfo.processInfo.arguments
        let requestedMap = arguments.firstIndex(of: "--atlas-open-map").map { index in
            index + 1 < arguments.count ? arguments[index + 1] : ""
        }
        _savedMapName = State(initialValue: requestedMap)
        let model = PointCloudModel()
        let geometryModel = LiveGeometryModel()
        _pointCloud = StateObject(wrappedValue: model)
        _geometry = StateObject(wrappedValue: geometryModel)
        let connectionModel = AtlasConnection(pointCloud: model, geometry: geometryModel)
        let calibrationStore = CalibrationStore()
        _connection = StateObject(wrappedValue: connectionModel)
        _calibration = StateObject(wrappedValue: calibrationStore)
        let cameraSession = CameraSessionController()
        _camera = StateObject(wrappedValue: cameraSession)
        _capture = StateObject(wrappedValue: cameraSession.captureRecorder)
        _captureControl = StateObject(wrappedValue: CameraCaptureControl(
            camera: cameraSession, calibration: calibrationStore, connection: connectionModel))
    }

    var body: some Scene {
        WindowGroup {
            viewer.onAppear { watchGuide.start(connection: connection) }
        }
    }

    @ViewBuilder
    private var viewer: some View {
        if let savedMapName {
            SavedMapView(file: savedMapName, camera: camera, calibration: calibration) {
                self.savedMapName = nil
            }
            .id(savedMapName)
        } else {
            ContentView(
                pointCloud: pointCloud,
                geometry: geometry,
                connection: connection,
                calibration: calibration,
                camera: camera,
                capture: capture,
                captureControl: captureControl,
                openSavedMap: { file in
                    captureControl.setForegroundActive(false)
                    connection.disconnect()
                    if camera.isRunning { camera.pause() }
                    savedMapName = file
                })
        }
    }
}
