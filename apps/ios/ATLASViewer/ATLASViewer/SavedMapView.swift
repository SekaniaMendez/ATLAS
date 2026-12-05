import Foundation
import SwiftUI

/// Recorded geometry is independent of the live receiver and camera controls.
struct SavedMapView: View {
    let file: String
    let camera: CameraSessionController
    let calibration: CalibrationStore
    let close: () -> Void
    @StateObject private var cloud = PointCloudModel()
    @StateObject private var geometry = LiveGeometryModel()
    @State private var map: SavedRgbMap?
    @State private var failure: String?
    @AppStorage("atlas.viewer.lastSavedMap") private var lastSavedMap = ""

    private static var documents: URL { URL.documentsDirectory }

    var body: some View {
        ZStack {
            Color.black.ignoresSafeArea()
            if let map, failure == nil {
                MetalPointCloudView(
                    model: cloud, geometry: geometry, camera: camera, calibration: calibration,
                    showPoints: true, showSurfaces: false, showAxes: false, showCeiling: true,
                    ceilingCutHeightM: nil, topViewRequest: 0, followScanner: .constant(false),
                    savedMap: SavedMapRenderRequest(minimum: map.minimum, maximum: map.maximum) { drawn, error in
                        if let error {
                            failure = error
                            writeStatus("error", rendered: 0, error: error)
                        } else {
                            lastSavedMap = file
                            writeStatus("rendered", rendered: drawn)
                        }
                    })
                    .accessibilityLabel("Vista 3D del mapa RGB guardado")
            } else if let failure {
                ContentUnavailableView("No se pudo abrir el mapa", systemImage: "exclamationmark.triangle",
                                       description: Text(failure))
            } else {
                ProgressView("Abriendo mapa RGB…")
            }
            VStack {
                HStack(alignment: .top) {
                    VStack(alignment: .leading, spacing: 3) {
                        Text(file).font(.headline).lineLimit(2)
                        if let map { Text("\(map.count.formatted()) puntos RGB").font(.caption.monospacedDigit()) }
                    }
                    Spacer()
                    Button("Volver al mapa", action: close).buttonStyle(.bordered)
                }
                .padding().background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 14))
                Spacer()
                if map != nil && failure == nil {
                    Text("Un dedo para girar · Pellizca para acercar · Tres dedos para desplazar")
                        .font(.caption).padding(10).background(.ultraThinMaterial, in: Capsule())
                }
            }
            .padding()
        }
        .preferredColorScheme(.dark)
        .task(id: file) {
            writeStatus("loading", rendered: 0)
            let name = file
            let directory = Self.documents
            do {
                let parsed = try await Task.detached(priority: .userInitiated) {
                    try SavedRgbMap.load(name: name, in: directory, deliveredWithApp: Bundle.main.resourceURL)
                }.value
                guard !Task.isCancelled else { return }
                cloud.update(data: parsed.data, pointCount: parsed.count, sequence: 1,
                             timestampNanoseconds: 0, isWorldFrame: true, hasRgb: true)
                map = parsed
            } catch {
                guard !Task.isCancelled else { return }
                failure = error.localizedDescription
                writeStatus("error", rendered: 0, error: error.localizedDescription)
            }
        }
    }

    private func writeStatus(_ state: String, rendered: Int, error: String? = nil) {
        print("[ATLAS MAPA LOCAL] \(state) · \(file) · \(rendered) puntos dibujados")
        var result: [String: Any] = ["state": state, "file": file, "point_count": map?.count ?? 0,
                                     "rgb_count": map?.count ?? 0, "rendered_points": rendered,
                                     "updated_unix_s": Date().timeIntervalSince1970]
        if let error { result["error"] = error }
        do {
            let bytes = try JSONSerialization.data(withJSONObject: result)
            try bytes.write(to: Self.documents.appendingPathComponent("ATLASOfflineMapStatus.json"), options: .atomic)
        } catch {
            NSLog("ATLAS: no se pudo guardar el estado del mapa local: %@", error.localizedDescription)
        }
    }
}
