import Foundation
import SwiftUI
import UIKit

struct ContentView: View {
    @ObservedObject var pointCloud: PointCloudModel
    @ObservedObject var geometry: LiveGeometryModel
    @ObservedObject var connection: AtlasConnection
    @ObservedObject var calibration: CalibrationStore
    @ObservedObject var camera: CameraSessionController
    @ObservedObject var capture: CameraCaptureRecorder
    @ObservedObject var captureControl: CameraCaptureControl
    let openSavedMap: (String) -> Void
    @AppStorage("atlas.viewer.lastSavedMap") private var lastSavedMap = ""
    @State private var savedMaps: [String] = []
    @Environment(\.scenePhase) private var scenePhase
    @AppStorage("atlas.viewer.manualHost") private var host = ""
    @State private var showSettings = false
    @StateObject private var oneX2 = OneX2Remote()
    @State private var showOneX2 = false
    @AppStorage("atlas.viewer.mapDisplayMode") private var storedMapDisplayMode = ""
    @AppStorage("atlas.viewer.showUncoloredMapPoints") private var showUncoloredPoints =
        PointCloudColorDisplay.showUncoloredByDefault
    @AppStorage("atlas.viewer.showReferenceAxes") private var showAxes = false
    @AppStorage("atlas.viewer.showMapCeiling") private var showCeiling = false
    @AppStorage("atlas.viewer.showGnssControlPoints") private var showControlPoints = true
    @AppStorage("atlas.viewer.showStructuralReferenceGuide") private var showReferenceGuide = true
    @State private var showReferenceHelp = false
    @State private var referenceControlsRevealed = false
    @State private var topViewRequest = 0
    @State private var followScanner = true
    @State private var selectedWorkspace = Workspace.map

    private enum Workspace: Hashable {
        case map
        case photos
        case labeling
    }

    private enum MapDisplayMode: String, CaseIterable, Hashable {
        case cloud, structures, mixed

        var title: String {
            switch self {
            case .cloud: return "Nube"
            case .structures: return "Estructuras"
            case .mixed: return "Mixto"
            }
        }
    }

    private var isPad: Bool { UIDevice.current.userInterfaceIdiom == .pad }

    private var showingMapCameraPreview: Bool {
        !pointCloud.observedRgbOnly && camera.isRunning && camera.cameraPreviewRequested
    }

    private var phoneReferenceID: UInt32? {
        guard UIDevice.current.userInterfaceIdiom == .phone, selectedWorkspace == .map,
              showReferenceGuide, !showingMapCameraPreview, connection.isConnected,
              connection.slamStatus?.fatalError != true, connection.cameraSyncStatus?.archiveError != true,
              !capture.isFinishing, camera.controlledCaptureError == nil,
              let status = connection.structuralReferenceStatus,
              status.isBuilding || (status.isSaved && status.observabilityRank < 3) else { return nil }
        return status.referenceID
    }

    private var mapControlsHidden: Bool { phoneReferenceID != nil && !referenceControlsRevealed }

    private func toggleReferenceControls() {
        guard phoneReferenceID != nil else { return }
        referenceControlsRevealed.toggle()
    }

    private var keepCaptureScreenAwake: Bool {
        scenePhase == .active && (oneX2.hasSession || phoneCaptureNeedsScreen)
    }

    private var phoneCaptureNeedsScreen: Bool {
        pointCloud.observedRgbOnly &&
            (camera.isControlledCapturePending || capture.isRecording || capture.isFinishing)
    }

    private var mapDisplayMode: MapDisplayMode {
        if pointCloud.observedRgbOnly { return .cloud }
        return MapDisplayMode(rawValue: storedMapDisplayMode) ?? (isPad ? .structures : .mixed)
    }

    private var mapDisplayModeSelection: Binding<MapDisplayMode> {
        Binding(get: { mapDisplayMode }, set: { mode in
            storedMapDisplayMode = mode.rawValue
            if camera.cameraPreviewRequested { camera.showMapView() }
        })
    }

    private var waitingForSurfaces: Bool {
        isSlamView && mapDisplayMode == .structures && geometry.surfaceCount == 0
    }

    // Keep the received cloud available while structures are being detected.
    // The user's separate preference to hide points without RGB still applies.
    private var showPoints: Bool { mapDisplayMode != .structures || waitingForSurfaces }
    private var showSurfaces: Bool { mapDisplayMode != .cloud }

    private var structureWaitingText: String {
        guard connection.isConnected else { return "Esperando conexión para recibir estructuras…" }
        guard connection.slamStatus?.state == .tracking else {
            return "Esperando seguimiento para mostrar estructuras…"
        }
        let visiblePoints = pointCloud.isWorldFrame && pointCloud.pointCount > 0 &&
            (!pointCloud.hasRgb || pointCloud.coloredPointCount > 0 || showUncoloredPoints)
        return visiblePoints ? "Detectando superficies… · se muestra la nube mientras tanto"
                             : "Detectando superficies…"
    }

    private var mapDisplayPicker: some View {
        Picker("Visualización", selection: mapDisplayModeSelection) {
            ForEach(MapDisplayMode.allCases, id: \.self) { mode in
                Text(mode.title).tag(mode)
            }
        }
        .accessibilityIdentifier("mapDisplayMode")
    }

    var body: some View {
        TabView(selection: $selectedWorkspace) {
            mapWorkspace
                .tabItem { Label("Mapa", systemImage: "map") }
                .tag(Workspace.map)

            ZStack {
                if selectedWorkspace == .photos {
                    LivePhotoWorkspaceView(host: connection.connectedHost ?? connection.lastHost,
                                           openSettings: { showSettings = true })
                }
            }
            .tabItem { Label("Malla", systemImage: "cube") }
            .tag(Workspace.photos)

            LabelingWorkspaceView()
                .tabItem { Label("Etiquetar", systemImage: "tag") }
                .tag(Workspace.labeling)
        }
        .tint(.cyan)
        .preferredColorScheme(.dark)
        .sheet(isPresented: $showOneX2, onDismiss: { oneX2.endSearch() }) { OneX2Panel(remote: oneX2) }
        .sheet(isPresented: $showSettings) { settings }
        .onAppear {
            configureCameraFusion()
            connection.startBrowsingIfNeeded()
            if ProcessInfo.processInfo.arguments.contains("--atlas-label-tab") {
                selectedWorkspace = .labeling
            }
            captureControl.setForegroundActive(scenePhase == .active)
        }
        .onChange(of: calibration.selectedProfileID) { _, _ in configureCameraFusion() }
        .onChange(of: phoneReferenceID) { _, _ in referenceControlsRevealed = false }
        .onChange(of: keepCaptureScreenAwake, initial: true) { _, capturing in
            UIApplication.shared.isIdleTimerDisabled = capturing
        }
        .onChange(of: camera.isControlledCapturePending) { _, pending in
            if pending { selectedWorkspace = .map }
        }
        .onChange(of: captureControl.rgbMapSessionID, initial: true) { _, session in
            if session != nil {
                selectedWorkspace = .map
                showSettings = false
                showReferenceHelp = false
            }
        }
        .onChange(of: scenePhase) { _, phase in
            captureControl.setForegroundActive(phase == .active)
            if phase == .background {
                captureControl.enteredBackground()
                oneX2.leaveForeground()
            }
        }
    }

    private var mapWorkspace: some View {
        GeometryReader { proxy in
            ZStack {
                Color.black.ignoresSafeArea()
                MetalPointCloudView(
                    model: pointCloud,
                    geometry: geometry,
                    camera: camera,
                    calibration: calibration,
                    showPoints: isSlamView ? showPoints : true,
                    showSurfaces: showSurfaces,
                    showAxes: showAxes,
                    showCeiling: showCeiling,
                    ceilingCutHeightM: geometry.ceilingCutHeightM,
                    topViewRequest: topViewRequest,
                    followScanner: $followScanner,
                    showControlPoints: showControlPoints,
                    showUncoloredPoints: showUncoloredPoints,
                    structuralReference: showReferenceGuide ? connection.structuralReferenceStatus : nil,
                    onMapTap: phoneReferenceID == nil ? nil : toggleReferenceControls
                )
                .ignoresSafeArea(edges: .top)
                .accessibilityLabel("Mapa tridimensional")

                VStack(spacing: 8) {
                    if !mapControlsHidden { mapHeader }
                    if isPad && !pointCloud.observedRgbOnly {
                        mapDisplayPicker
                            .pickerStyle(.segmented)
                            .padding(6)
                            .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 14))
                            .disabled(!isSlamView)
                    }
                    if !mapControlsHidden, let text = captureControl.statusText {
                        compactNotice(text, symbol: "camera", color: .cyan)
                            .accessibilityIdentifier("jointCaptureStatus")
                    }
                    if let message = trackingWarning {
                        compactNotice(message, symbol: "exclamationmark.triangle.fill",
                                      color: connection.slamStatus?.fatalError == true ? .red : .orange)
                            .accessibilityIdentifier("slamTrackingStatus")
                    }
                    if let warning = connection.activeWarning {
                        compactNotice(warningTitle(warning.code), symbol: "figure.walk.motion", color: .orange)
                            .accessibilityLabel("\(warningTitle(warning.code)). \(warningDetail(warning))")
                    }
                    if mapControlsHidden, let status = connection.structuralReferenceStatus {
                        compactReferenceGuide(status)
                    } else if showReferenceGuide && connection.structuralReferenceStatus?.isDisabled != true && !showingMapCameraPreview {
                        structuralReferenceGuide
                    }
                    Spacer(minLength: 12)
                    if !mapControlsHidden && !pointCloud.observedRgbOnly && camera.isRunning && (isSlamView || camera.displayMode != .calibrationOverlay) {
                        Button {
                            if isSlamView && camera.cameraPreviewRequested { camera.showMapView() }
                            else { camera.showCameraView() }
                        } label: {
                            Label(isSlamView && camera.cameraPreviewRequested ? "Volver al mapa" : "Ver cámara",
                                  systemImage: isSlamView && camera.cameraPreviewRequested ? "map" : "camera")
                                .font(.caption.weight(.semibold))
                                .padding(.horizontal, 16)
                                .padding(.vertical, 10)
                                .background(.ultraThinMaterial, in: Capsule())
                        }
                        .accessibilityIdentifier("showCalibrationCamera")
                    }
                    if !mapControlsHidden && (capture.isRecording || capture.isFinishing) {
                        recordingIndicator
                    }
                    if !mapControlsHidden { mapFooter }
                }
                .frame(maxWidth: 680)
                .padding(.horizontal, proxy.size.width < 400 ? 12 : 20)
                .padding(.top, 8)
                .padding(.bottom, 10)
                .frame(maxWidth: .infinity, maxHeight: .infinity)
            }
        }
        .toolbar(mapControlsHidden ? .hidden : .visible, for: .tabBar)
    }

    private var mapHeader: some View {
        HStack(spacing: 12) {
            VStack(alignment: .leading, spacing: 3) {
                Text("ATLAS")
                    .font(.headline.weight(.bold))
                    .tracking(2)
                HStack(spacing: 5) {
                    Circle().fill(trackingColor).frame(width: 6, height: 6)
                    Text(trackingTitle)
                        .font(.caption)
                        .lineLimit(1)
                }
                .foregroundStyle(trackingColor)
                .accessibilityElement(children: .combine)
                .accessibilityIdentifier("slamTrackingState")
            }
            Spacer(minLength: 8)
            Button {
                followScanner = true
                topViewRequest &+= 1
                if camera.cameraPreviewRequested { camera.showMapView() }
            } label: {
                VStack(spacing: 1) {
                    Image(systemName: followScanner ? "location.fill" : "location")
                    Text("Seguir").font(.system(size: 9, weight: .semibold))
                }
                    .foregroundStyle(followScanner ? Color.cyan : Color.white)
                    .frame(width: 44, height: 44)
                    .background(.white.opacity(0.07), in: Circle())
            }
            .accessibilityLabel("Centrar desde arriba y seguir recorrido")
            .accessibilityValue(followScanner ? "Activado" : "Exploración manual")
            .accessibilityHint("En el mapa, un dedo gira; pellizcar acerca; tres dedos desplazan y pausan el seguimiento.")
            .accessibilityIdentifier("mapTopView")
            .disabled(!isSlamView)
            Menu {
                Toggle("Guía de referencias", isOn: $showReferenceGuide)
                    .accessibilityIdentifier("showStructuralReferenceGuide")
                if pointCloud.observedRgbOnly {
                    Button("Volver al visor LiDAR") { pointCloud.setObservedRgbOnly(false) }
                        .disabled(capture.isRecording || capture.isFinishing || camera.isControlledCapturePending)
                } else {
                    if !isPad { mapDisplayPicker }
                    Toggle("Mostrar puntos sin color", isOn: $showUncoloredPoints)
                        .accessibilityIdentifier("showUncoloredMapPoints")
                    Toggle("Ejes de cada superficie", isOn: $showAxes)
                        .accessibilityIdentifier("showReferenceAxes")
                    Toggle("Mostrar techo", isOn: $showCeiling)
                        .accessibilityIdentifier("showMapCeiling")
                    Toggle("Puntos de control GNSS", isOn: $showControlPoints)
                        .accessibilityIdentifier("showGnssControlPoints")
                    Text("Ocultarlo aplica un corte superior estimado; no cambia las mediciones.")
                }
            } label: {
                Image(systemName: "square.3.layers.3d")
                    .frame(width: 44, height: 44)
                    .background(.white.opacity(0.07), in: Circle())
            }
            .accessibilityLabel("Capas del mapa")
            .accessibilityValue(mapDisplayMode.title)
            .disabled(!isSlamView)
            Button { showOneX2 = true } label: {
                if isPad {
                    Label(oneX2.isRecording ? "Grabando" : "ONE X2",
                          systemImage: oneX2.isRecording ? "record.circle.fill" : "video")
                        .padding(.horizontal, 8)
                        .frame(minHeight: 44)
                } else {
                    VStack(spacing: 1) {
                        Image(systemName: oneX2.isRecording ? "record.circle.fill" : "video")
                        Text("ONE X2").font(.caption2.weight(.semibold))
                    }
                    .frame(minWidth: 44, minHeight: 44)
                }
            }
            .foregroundStyle(oneX2.isRecording ? Color.red : Color.white)
            .accessibilityLabel(oneX2.isRecording ? "ONE X2, grabando" : "ONE X2")
            .accessibilityIdentifier("oneX2Remote")
            Button {
                showSettings = true
            } label: {
                Image(systemName: "slider.horizontal.3")
                    .frame(width: 44, height: 44)
                    .background(.white.opacity(0.07), in: Circle())
            }
            .accessibilityLabel("Ajustes y conexión")
            .accessibilityIdentifier("openViewerSettings")
        }
        .foregroundStyle(.white)
        .padding(.leading, 14)
        .padding(.trailing, 6)
        .padding(.vertical, 6)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 20))
    }

    private func compactReferenceGuide(_ status: AtlasStructuralReferenceStatus) -> some View {
        let rgba = status.markerColor
        let color = Color(red: Double(rgba.x), green: Double(rgba.y), blue: Double(rgba.z))
        return Button(action: toggleReferenceControls) {
            HStack(spacing: 10) {
                VStack(alignment: .leading, spacing: 3) {
                    HStack(spacing: 6) {
                        Circle().fill(color).frame(width: 7, height: 7)
                        if status.isSaved {
                            Text(status.stage == .revisit ? "Ref. \(status.referenceID) reobservada · \(status.observabilityRank)/3"
                                                        : "Ref. \(status.referenceID) guardada · \(status.observabilityRank)/3")
                        } else {
                            Text(status.title)
                        }
                        if let guidance = status.guidance, guidance.kind != .floor {
                            Text("· \(guidance.secondaryViews)/3 vistas")
                        }
                        if status.isBuilding && status.requiredSeconds > 0 {
                            Text(String(format: "· %.1f / %.0f s", status.progress * Double(status.requiredSeconds), status.requiredSeconds))
                        }
                    }
                    .font(.caption.weight(.semibold).monospacedDigit())
                    .foregroundStyle(color)
                    Text(status.compactInstruction.isEmpty ? referenceWaitingText : status.compactInstruction)
                        .font(.callout.weight(.semibold))
                        .foregroundStyle(.white)
                        .fixedSize(horizontal: false, vertical: true)
                        .accessibilityIdentifier("referenceTurnInstruction")
                }
                Spacer(minLength: 0)
                Image(systemName: "chevron.down").font(.footnote.weight(.bold))
                    .foregroundStyle(.white)
            }
            .padding(.horizontal, 12)
            .padding(.vertical, 5)
            .frame(minHeight: 44)
            .background(.black.opacity(0.88), in: RoundedRectangle(cornerRadius: 12))
            .overlay {
                RoundedRectangle(cornerRadius: 12).strokeBorder(color.opacity(0.65), lineWidth: 1)
            }
        }
        .buttonStyle(.plain)
        .accessibilityHint("Muestra los controles y el detalle de la referencia.")
        .accessibilityIdentifier("compactReferenceGuide")
    }

    private var structuralReferenceGuide: some View {
        let status = connection.structuralReferenceStatus
        let rgba = status?.markerColor ?? SIMD4<Float>(0.65, 0.7, 0.75, 1)
        let color = Color(red: Double(rgba.x), green: Double(rgba.y), blue: Double(rgba.z))
        return VStack(alignment: .leading, spacing: 5) {
            HStack(spacing: 8) {
                Image(systemName: status?.isSaved == true ? "checkmark.circle" : "scope")
                    .foregroundStyle(color)
                Text(status?.title ?? "Referencia del entorno")
                    .font(.subheadline.weight(.semibold))
                    .accessibilityIdentifier("structuralReferenceTitle")
                Spacer(minLength: 0)
                if let status, status.referenceCount > 0 {
                    Text(status.referenceCount == 1 ? "1 guardada" : "\(status.referenceCount) guardadas")
                        .font(.caption.monospacedDigit())
                        .accessibilityLabel(status.referenceCount == 1 ? "1 referencia local guardada" : "\(status.referenceCount) referencias locales guardadas")
                }
                if phoneReferenceID != nil {
                    Button(action: toggleReferenceControls) {
                        Image(systemName: "chevron.up").frame(width: 44, height: 44)
                    }
                    .accessibilityLabel("Ocultar controles")
                    .accessibilityIdentifier("hideReferenceControls")
                }
                Button { showReferenceHelp = true } label: {
                    Image(systemName: "info.circle").frame(width: 32, height: 32)
                }
                .accessibilityLabel("Cómo crear una referencia local")
                .accessibilityIdentifier("structuralReferenceHelp")
                .popover(isPresented: $showReferenceHelp) {
                    VStack(alignment: .leading, spacing: 16) {
                        Text("Referencias locales").font(.title3.bold())
                        Text("Busca en el mapa el aro magenta con el número de esta referencia. Puede marcar la cara de una pared o de un pilar. Apunta el sensor hacia ella y deja el suelo a la vista.")
                        Text("La indicación de giro se refiere al frente del sensor. En el iPhone, toca el mapa para mostrar u ocultar los controles mientras captas una referencia.")
                        Text("La barra cuenta los segundos de estabilidad que valida la Mac. Si la captura entra en pausa, sigue la indicación para retomarla.")
                        Text("Puedes tomar una referencia por cuarto, al cambiar de piso o cada 8–10 m.")
                        Text("Una pared sola deja direcciones sin determinar. Observabilidad menor que 3/3 indica una referencia parcial.")
                        Text("El origen y los ejes del mapa son virtuales. Para usarlos como control topográfico debes identificar un punto físico medible y vincularlo a una medición de control. No equivalen a un punto GNSS.")
                        Button("Entendido") { showReferenceHelp = false }
                            .buttonStyle(.borderedProminent)
                    }
                    .font(.subheadline)
                    .padding(24)
                    .frame(idealWidth: 390)
                    .presentationCompactAdaptation(.sheet)
                }
            }
            HStack(alignment: .top, spacing: 6) {
                if status?.guidance != nil {
                    Image(systemName: "scope")
                        .foregroundStyle(.cyan)
                        .accessibilityHidden(true)
                }
                Text(status.flatMap { $0.message.isEmpty ? nil : $0.message } ?? referenceWaitingText)
                    .font(.caption)
                    .foregroundStyle(status?.guidance == nil ? .secondary : .primary)
                    .fixedSize(horizontal: false, vertical: true)
                    .accessibilityIdentifier("structuralReferenceMessage")
            }
            if let update = connection.liveLoopStatus, update.loopCount > 0 {
                Text("Correcciones por revisita: \(update.loopCount) · \(update.message)")
                    .font(.caption2)
            }
            if let status, status.isBuilding {
                if pointCloud.visibleWallMask?.matches(status) == true {
                    Label("Puntos magenta · pared en captura", systemImage: "circle.grid.3x3.fill")
                        .font(.caption2)
                        .foregroundStyle(color)
                        .accessibilityIdentifier("structuralReferenceWallHighlight")
                } else if status.hasVisibleFrame && status.guidance?.target == nil {
                    Text("Aro magenta · cara de pared o pilar")
                        .font(.caption2)
                        .foregroundStyle(color)
                }
                HStack(spacing: 10) {
                    GeometryReader { bar in
                        Capsule().fill(color.opacity(0.25))
                            .overlay(alignment: .leading) {
                                Capsule().fill(color)
                                    .frame(width: bar.size.width * CGFloat(status.progress))
                            }
                    }
                        .frame(height: 6)
                        .accessibilityElement(children: .ignore)
                        .accessibilityLabel("Estabilidad validada por ATLAS")
                        .accessibilityValue(String(format: "%.1f de %.0f segundos validados", status.progress * Double(status.requiredSeconds), status.requiredSeconds))
                    Text(String(format: "%.1f / %.0f s", status.progress * Double(status.requiredSeconds), status.requiredSeconds))
                        .font(.caption.monospacedDigit())
                }
                .accessibilityIdentifier("structuralReferenceProgress")
                if status.stage == .holding && status.progress >= 1 {
                    Text("Estabilidad completada. Esperando el guardado…")
                        .font(.caption2)
                        .foregroundStyle(color)
                }
                Text("Modelo de pared · puntuación \(status.wallProbability, specifier: "%.2f")")
                    .font(.caption2)
                    .foregroundStyle(.secondary)
            }
            if let status, status.hasVisibleFrame && (status.stage == .confirmed || status.stage == .revisit) {
                Text("Referencia \(status.referenceID) · observabilidad \(status.observabilityRank)/3\(status.observabilityRank < 3 ? " · parcial" : " · local")")
                    .font(.caption2)
                    .foregroundStyle(status.observabilityRank < 3 ? .orange : .secondary)
                    .accessibilityIdentifier("structuralReferenceObservability")
            }
        }
        .padding(.horizontal, 14)
        .padding(.vertical, 8)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))
        .accessibilityIdentifier("structuralReferenceGuide")
    }

    private var referenceWaitingText: String {
        guard connection.isConnected else { return "Conecta ATLAS para guiar las referencias durante el recorrido." }
        guard connection.slamStatus?.state == .tracking && connection.slamStatus?.fatalError == false else {
            return "Esperando seguimiento SLAM. Mantén el bastón firme."
        }
        return "Busca una pared o la cara de un pilar con el suelo visible. Esperando la guía de la Mac…"
    }

    private var mapFooter: some View {
        VStack(spacing: 4) {
            HStack(spacing: 6) {
                if pointCloud.observedRgbOnly {
                    Text("\(pointCloud.coloredPointCount.formatted()) puntos con RGB observado")
                } else if pointCloud.isWorldFrame && pointCloud.hasRgb {
                    Text("\(pointCloud.coloredPointCount.formatted()) con RGB / \(pointCloud.pointCount.formatted()) puntos")
                } else {
                    Text("\(pointCloud.pointCount.formatted()) puntos")
                }
                if isSlamView && !pointCloud.observedRgbOnly {
                    Text("·")
                    Text("\(geometry.surfaceCount) superficies")
                }
                if geometry.truncated && !pointCloud.observedRgbOnly {
                    Image(systemName: "ellipsis.circle")
                        .foregroundStyle(.orange)
                        .accessibilityLabel("Vista de superficies limitada")
                }
            }
            .font(.caption.monospacedDigit())
            .accessibilityIdentifier("liveGeometryStatus")
            if waitingForSurfaces && !showingMapCameraPreview {
                Text(structureWaitingText)
                    .font(.caption2)
                    .foregroundStyle(.secondary)
                    .multilineTextAlignment(.center)
                    .accessibilityIdentifier("structureWaitingStatus")
            }
            if isSlamView && geometry.controlPointCount > 0 {
                Text(geometry.controlPointStatusText)
                    .font(.caption2)
                    .foregroundStyle(.yellow)
                    .accessibilityIdentifier("gnssControlPointStatus")
            }
            if isSlamView && !pointCloud.observedRgbOnly && !showCeiling {
                Text(geometry.ceilingCutHeightM == nil ? "Buscando altura del techo…" : "Corte superior estimado · techo oculto")
                    .font(.caption2)
                    .foregroundStyle(.secondary)
                    .accessibilityIdentifier("ceilingCutStatus")
            }
            let initializingSlam = connection.slamStatus.map {
                $0.state == .uninitialized || $0.state == .initializing
            } ?? false
            let recoveringSlam = connection.slamStatus?.isRecovering == true
            if initializingSlam {
                Text("Apoya el conjunto y mantenlo quieto para iniciar SLAM")
                    .font(.caption2)
                    .foregroundStyle(.orange)
                    .multilineTextAlignment(.center)
                    .accessibilityIdentifier("slamInitializationInstruction")
            }
            if let sync = connection.cameraSyncStatus {
                Text(recoveringSlam ? "RGB nuevo en pausa hasta recuperar seguimiento" :
                     initializingSlam ? "RGB esperará a que inicie el SLAM" : sync.title)
                    .font(.caption2)
                    .foregroundStyle(sync.ready ? Color.cyan : Color.orange)
                    .multilineTextAlignment(.center)
                    .accessibilityIdentifier("cameraSyncStatus")
                if sync.displayColored > 0 || sync.archiveColored > 0 {
                    Text("RGB \(sync.displayColored.formatted()) / \(sync.mapVoxels.formatted()) vóxeles · \(sync.archiveColored.formatted()) en archivo")
                        .font(.caption2.monospacedDigit())
                        .foregroundStyle(.secondary)
                        .accessibilityIdentifier("cameraRgbCoverage")
                }
                if sync.archiveError {
                    Text("No se pudo guardar el RGB provisional")
                        .font(.caption2)
                        .foregroundStyle(.red)
                        .accessibilityIdentifier("cameraRgbArchiveError")
                }
            }
            if pointCloud.observedRgbOnly && pointCloud.coloredPointCount == 0 {
                Text(connection.isConnected ? "Esperando puntos con RGB observado" : "Esperando conexión para recibir RGB")
                    .font(.caption2)
                    .foregroundStyle(.secondary)
                    .accessibilityIdentifier("mapWaitingForRgbExplanation")
            } else if showPoints && !initializingSlam && pointCloud.isWorldFrame && pointCloud.hasRgb
                && pointCloud.coloredPointCount == 0 && pointCloud.pointCount > 0 && !showUncoloredPoints {
                Text("El mapa tiene puntos: están ocultos hasta recibir RGB. Para verlos, activa Capas → Mostrar puntos sin color.")
                    .font(.caption2)
                    .foregroundStyle(.secondary)
                    .multilineTextAlignment(.center)
                    .accessibilityIdentifier("mapWaitingForRgbExplanation")
            }
            if (pointCloud.observedRgbOnly || (pointCloud.isWorldFrame && pointCloud.hasRgb && pointCloud.isProvisionalRgb)) && showPoints
                && !showingMapCameraPreview {
                Text("RGB provisional · calibración pendiente")
                    .font(.caption2)
                    .foregroundStyle(.orange)
                    .multilineTextAlignment(.center)
                    .accessibilityIdentifier("provisionalMapRgbStatus")
            }
            Text(isSlamView && showingMapCameraPreview ? "Vista de cámara para encuadrar"
                 : camera.isRunning && !isSlamView ? (camera.displayMode == .calibrationOverlay
                 ? (calibration.selectedProfile.verified ? "Cámara · superposición LiDAR"
                    : "Cámara · superposición pendiente de calibrar")
                 : (calibration.selectedProfile.verified ? "Nube RGB · usa Ver cámara para encuadrar"
                    : "RGB provisional · mantener quieto"))
                 : isSlamView ? (followScanner ? (connection.slamStatus?.state == .tracking
                    ? (mapDisplayMode == .structures
                       ? "Arrastra con un dedo para inclinar · el mapa sigue tu recorrido"
                       : "Siguiendo · arrastra para girar · pellizca para acercar")
                    : "Seguimiento en pausa · arrastra para girar")
                    : "Exploración manual · pulsa Seguir para centrar")
                 : connection.isConnected ? "Arrastra para girar · pellizca para acercar"
                 : "Conecta la Mac en Ajustes")
                .font(.caption2)
                .foregroundStyle(.secondary)
                .multilineTextAlignment(.center)
        }
        .padding(.horizontal, 14)
        .padding(.vertical, 8)
        .background(.ultraThinMaterial, in: Capsule())
        .allowsHitTesting(false)
    }

    private var recordingIndicator: some View {
        HStack(spacing: 8) {
            Circle().fill(.red).frame(width: 7, height: 7)
            Text(capture.isFinishing ? "Guardando captura…" : (capture.streamOnly ? "Transmitiendo RGB" : "Grabando cámara"))
                .font(.caption.weight(.semibold))
            if capture.isRecording {
                Button("Detener", role: .destructive) { capture.stop() }
                    .font(.caption.weight(.semibold))
                    .padding(.vertical, 8)
            }
        }
        .padding(.horizontal, 14)
        .padding(.vertical, 4)
        .background(.ultraThinMaterial, in: Capsule())
    }

    private func compactNotice(_ text: String, symbol: String, color: Color) -> some View {
        HStack(spacing: 8) {
            Image(systemName: symbol)
            Text(text)
                .font(.caption.weight(.medium))
                .fixedSize(horizontal: false, vertical: true)
            Spacer(minLength: 0)
        }
        .foregroundStyle(color)
        .padding(.horizontal, 12)
        .padding(.vertical, 9)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
        .accessibilityElement(children: .combine)
    }

    private var isSlamView: Bool {
        pointCloud.isWorldFrame || connection.slamStatus != nil || geometry.surfaceCount > 0
    }

    private var trackingTitle: String {
        if connection.slamStatus?.fatalError == true { return "SLAM detenido" }
        guard connection.isConnected else {
            return isSlamView ? "Sin conexión" : connection.statusText
        }
        guard let status = connection.slamStatus else {
            return isSlamView ? "Esperando estado SLAM" : "Sensor conectado"
        }
        if status.isRecovering { return "Recuperando seguimiento" }
        if status.state != .lost && status.message.hasPrefix("OFFLINE GEOMETRY PREVIEW:") {
            return "Reproducción de captura"
        }
        switch status.state {
        case .tracking: return "Seguimiento activo"
        case .lost: return "Seguimiento perdido"
        case .initializing: return "Inicializando SLAM"
        case .uninitialized: return "Esperando LiDAR"
        }
    }

    private var trackingColor: Color {
        if connection.slamStatus?.fatalError == true { return .red }
        guard connection.isConnected else { return isSlamView ? .orange : .secondary }
        guard let status = connection.slamStatus else { return isSlamView ? .orange : .cyan }
        if status.isRecovering { return .orange }
        if status.state == .lost { return .red }
        if status.message.hasPrefix("OFFLINE GEOMETRY PREVIEW:") { return .cyan }
        return status.state == .tracking ? .green : .orange
    }

    private var trackingWarning: String? {
        if let status = connection.slamStatus, status.fatalError {
            return status.message.isEmpty ? "El motor SLAM detuvo la captura." : status.message
        }
        if isSlamView && !connection.isConnected {
            if pointCloud.observedRgbOnly { return "Sin conexión · esperando el mapa RGB de la Mac." }
            return "Sin conexión · se muestra el último mapa recibido."
        }
        if connection.slamStatus?.isRecovering == true {
            return "Vuelve despacio cerca de la última zona escaneada y mantén el conjunto quieto. Se conserva el mapa."
        }
        if connection.slamStatus?.state == .lost {
            return "El mapa no se está actualizando · se conserva el último estado válido."
        }
        if isSlamView && connection.isConnected && connection.slamStatus == nil {
            return "Seguimiento sin confirmar · esperando el estado de la Mac."
        }
        return nil
    }

    private var settings: some View {
        NavigationStack {
            Form {
                connectionSettings
                cameraSettings
                calibrationSettings
                telemetrySettings
                Section {
                    if !savedMaps.isEmpty {
                        Menu("Abrir mapa RGB guardado") {
                            ForEach(savedMaps, id: \.self) { name in
                                Button(name) { openSavedMap(name) }
                            }
                        }
                        .disabled(capture.isRecording || capture.isFinishing || camera.isControlledCapturePending)
                    }
                    Button("Abrir mapa de demostración") {
                        connection.disconnect()
                        pointCloud.setObservedRgbOnly(false)
                        geometry.clear(statusText: "Geometría · Modo demo", resetOrdering: true)
                        pointCloud.loadDemoCloud()
                        showSettings = false
                    }
                    .disabled(pointCloud.observedRgbOnly && (capture.isRecording || capture.isFinishing || camera.isControlledCapturePending))
                }
            }
            .navigationTitle("Ajustes")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .confirmationAction) {
                    Button("Listo") { showSettings = false }
                }
            }
        }
        .onAppear {
            let names = (try? FileManager.default.contentsOfDirectory(atPath: URL.documentsDirectory.path)) ?? []
            savedMaps = names.filter { $0.hasPrefix("Mapa-") && $0.hasSuffix(".ply") }.sorted(by: >)
            if !lastSavedMap.isEmpty && !savedMaps.contains(lastSavedMap) { savedMaps.append(lastSavedMap) }
        }
        .presentationDetents([.large])
        .presentationDragIndicator(.visible)
    }

    private var connectionSettings: some View {
        Section {
            Label(connection.statusText, systemImage: connection.isConnected ? "network" : "wifi")
                .font(.subheadline)
                .foregroundStyle(connection.isConnected ? Color.green : Color.secondary)
            TextField("IP de la Mac", text: $host)
                .textInputAutocapitalization(.never)
                .autocorrectionDisabled()
                .keyboardType(.numbersAndPunctuation)
                .submitLabel(.go)
                .onSubmit { connectToHost() }
                .accessibilityIdentifier("macHostField")
            Button("Conectar a la Mac") { connectToHost() }
                .disabled(host.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty)
            Button("Buscar Mac en la red") { connection.startBrowsing() }
            Button("Desconectar", role: .destructive) { connection.disconnect() }
        } header: {
            Text("Conexión")
        } footer: {
            Text("La Mac ejecuta el SLAM. Este dispositivo recibe el mapa por la red local.")
        }
    }

    private var cameraSettings: some View {
        Section {
            Toggle("Activar cámara", isOn: Binding(
                get: { camera.isRunning },
                set: { enabled in enabled ? camera.start() : camera.pause() }
            ))
            .disabled(capture.isRecording || capture.isFinishing || camera.isControlledCapturePending)
            Text(camera.statusText)
                .font(.caption)
                .foregroundStyle(.secondary)
            Toggle("Enviar color al filtro", isOn: $camera.fusionEnabled)
                .disabled(capture.streamOnly && capture.isRecording)
            if camera.fusionEnabled && !calibration.selectedProfile.verified {
                Label("Calibración RGB pendiente de verificar", systemImage: "exclamationmark.triangle")
                    .font(.caption)
                    .foregroundStyle(.orange)
            }
            Picker("Lente", selection: Binding(
                get: { camera.lensPreference }, set: { camera.selectLens($0) }
            )) {
                ForEach(CameraLensPreference.allCases) { lens in
                    Text(lens.title).tag(lens)
                }
            }
            .disabled(capture.isRecording || capture.isFinishing || camera.isControlledCapturePending)
            Button {
                if isSlamView {
                    if camera.cameraPreviewRequested { camera.showMapView() }
                    else { camera.showCameraView() }
                } else { camera.toggleDisplayMode() }
            } label: {
                LabeledContent("Visualización", value: isSlamView
                    ? (camera.cameraPreviewRequested ? "Cámara en vivo" : "Mapa SLAM")
                    : camera.displayMode.title)
            }
            .disabled(!camera.isRunning || pointCloud.observedRgbOnly)
            Button {
                if capture.isRecording { capture.stop() }
                else { capture.start(profile: calibration.selectedProfile, lens: camera.activeLensIdentifier) }
            } label: {
                Label(capture.isRecording ? (capture.streamOnly ? "Detener transmisión" : "Detener grabación") : "Grabar fotos y poses",
                      systemImage: capture.isRecording ? "stop.circle.fill" : "record.circle")
            }
            .tint(capture.isRecording ? .red : .cyan)
            .disabled(!camera.isRunning || capture.isFinishing || camera.isControlledCapturePending)
            Text(capture.statusText)
                .font(.caption)
                .foregroundStyle(capture.isRecording ? Color.red : Color.secondary)
        } header: {
            Text("Cámara")
        } footer: {
            Text("La cámara se activa solo al solicitarlo. Puedes ver el mapa y etiquetar capturas con la cámara apagada.")
        }
    }

    private var calibrationSettings: some View {
        Section {
            Picker("Perfil del dispositivo", selection: $calibration.selectedProfileID) {
                ForEach(calibration.profiles) { profile in
                    Text(profile.displayName).tag(profile.id)
                }
            }
            .disabled(capture.isRecording || capture.isFinishing || camera.isControlledCapturePending)
            Label(calibration.selectedProfile.verified ? "Calibración verificada" : "Calibración preliminar",
                  systemImage: calibration.selectedProfile.verified ? "checkmark.seal" : "exclamationmark.triangle")
                .foregroundStyle(calibration.selectedProfile.verified ? Color.green : Color.orange)
            DisclosureGroup("Detalles del perfil") {
                Text(calibration.selectedProfile.notes)
                    .font(.caption)
                    .foregroundStyle(.secondary)
                    .fixedSize(horizontal: false, vertical: true)
            }
        } header: {
            Text("Montaje y calibración")
        }
    }

    private var telemetrySettings: some View {
        Section {
            DisclosureGroup("Estado del escaneo") {
                if let status = connection.slamStatus {
                    Text(status.fatalError ? "SLAM detenido por error" : status.state.title)
                        .foregroundStyle(trackingColor)
                    Text(status.message)
                        .font(.caption)
                        .fixedSize(horizontal: false, vertical: true)
                    LabeledContent("Escaneos aceptados", value: status.acceptedScans.formatted())
                    LabeledContent("Escaneos rechazados", value: status.rejectedScans.formatted())
                } else {
                    Text("La Mac todavía no ha enviado el estado del SLAM.")
                        .font(.caption)
                }
                LabeledContent("Puntos", value: pointCloud.pointCount.formatted())
                LabeledContent("Fotograma", value: String(pointCloud.sequence))
                if let warning = connection.activeWarning {
                    Text("\(warningTitle(warning.code)): \(warningDetail(warning))")
                        .font(.caption)
                        .foregroundStyle(.orange)
                }
            }
            DisclosureGroup("Superficies y referencias") {
                Text(geometry.statusText).font(.caption)
                LabeledContent("Superficies", value: String(geometry.surfaceCount))
                LabeledContent("Triángulos", value: geometry.triangleCount.formatted())
                TimelineView(.periodic(from: .now, by: 1)) { context in
                    if let age = geometry.age(at: context.date) {
                        LabeledContent("Última actualización", value: String(format: "hace %.1f s", max(0, age)))
                    }
                }
                if geometry.truncated {
                    Text("La vista limita superficies para mantener la actualización en vivo.")
                        .font(.caption)
                        .foregroundStyle(.orange)
                }
                Text("Vista provisional · ejes X rojo, Y verde y Z azul.")
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }
        } header: {
            Text("Información avanzada")
        }
        .font(.subheadline.monospacedDigit())
    }

    private func connectToHost() {
        let address = host.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !address.isEmpty else { return }
        host = address
        connection.connect(host: address)
        showSettings = false
    }

    private func configureCameraFusion() {
        camera.fusionEncoder.configure(profile: calibration.selectedProfile) { [weak connection] data, done in
            guard let connection else { done(); return }
            connection.sendCameraImage(data, completion: done)
        }
    }

    private func warningTitle(_ code: AtlasSensorWarningCode) -> String {
        switch code {
        case .abruptAcceleration: "Movimiento brusco detectado"
        case .abruptRotation: "Rotación brusca detectada"
        case .excessiveSpeed: "Velocidad elevada"
        }
    }

    private func warningDetail(_ warning: AtlasSensorWarning) -> String {
        switch warning.code {
        case .abruptAcceleration:
            String(format: "Cambio %.1f m/s³ · límite %.1f m/s³", warning.measuredValue, warning.threshold)
        case .abruptRotation:
            String(format: "Giro %.2f rad/s · límite %.2f rad/s", warning.measuredValue, warning.threshold)
        case .excessiveSpeed:
            String(format: "%.2f m/s · límite %.2f m/s", warning.measuredValue, warning.threshold)
        }
    }
}
