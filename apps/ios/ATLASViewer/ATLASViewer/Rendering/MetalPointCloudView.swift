import MetalKit
import SwiftUI

struct MetalPointCloudView: UIViewRepresentable {
    let model: PointCloudModel
    let geometry: LiveGeometryModel
    let camera: CameraSessionController
    let calibration: CalibrationStore
    let showPoints: Bool
    let showSurfaces: Bool
    let showAxes: Bool
    let showCeiling: Bool
    let ceilingCutHeightM: Float?
    let topViewRequest: Int
    @Binding var followScanner: Bool
    var showControlPoints: Bool = true
    var showUncoloredPoints: Bool = PointCloudColorDisplay.showUncoloredByDefault
    var structuralReference: AtlasStructuralReferenceStatus? = nil
    var savedMap: SavedMapRenderRequest? = nil
    var onMapTap: (() -> Void)? = nil

    func makeCoordinator() -> Coordinator {
        Coordinator(model: model, geometry: geometry, camera: camera, calibration: calibration)
    }

    func makeUIView(context: Context) -> MTKView {
        let view = MTKView(frame: .zero, device: MTLCreateSystemDefaultDevice())
        view.colorPixelFormat = .bgra8Unorm
        view.depthStencilPixelFormat = .depth32Float
        view.clearColor = MTLClearColorMake(0.005, 0.008, 0.015, 1)
        view.preferredFramesPerSecond = 60
        view.enableSetNeedsDisplay = false
        view.isPaused = false

        context.coordinator.attach(to: view, savedMap: savedMap)
        updateRenderer(context.coordinator)
        let pan = UIPanGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.pan(_:)))
        pan.minimumNumberOfTouches = 1
        pan.maximumNumberOfTouches = 1
        let explore = UIPanGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.pan(_:)))
        explore.minimumNumberOfTouches = 3
        explore.maximumNumberOfTouches = 3
        let pinch = UIPinchGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.pinch(_:)))
        let tap = UITapGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.tap))
        context.coordinator.mapTapGesture = tap
        tap.isEnabled = onMapTap != nil
        tap.cancelsTouchesInView = false
        tap.require(toFail: pan)
        view.addGestureRecognizer(tap)
        view.addGestureRecognizer(pan)
        view.addGestureRecognizer(explore)
        view.addGestureRecognizer(pinch)
        return view
    }

    func updateUIView(_ uiView: MTKView, context: Context) {
        updateRenderer(context.coordinator)
    }

    private func updateRenderer(_ coordinator: Coordinator) {
        coordinator.onMapTap = onMapTap
        if let tap = coordinator.mapTapGesture, tap.isEnabled != (onMapTap != nil) {
            tap.isEnabled = onMapTap != nil
        }
        coordinator.setVisibility(points: showPoints, surfaces: showSurfaces, axes: showAxes,
                                  ceiling: showCeiling, ceilingCutHeightM: ceilingCutHeightM,
                                  controlPoints: showControlPoints, uncoloredPoints: showUncoloredPoints)
        coordinator.followScanner = $followScanner
        coordinator.setFollowEnabled(followScanner)
        coordinator.setStructuralReference(structuralReference)
        coordinator.consumeTopViewRequest(topViewRequest)
    }

    final class Coordinator: NSObject {
        private let model: PointCloudModel
        private let geometry: LiveGeometryModel
        private let camera: CameraSessionController
        private let calibration: CalibrationStore
        private var renderer: PointCloudRenderer?
        private var lastTopViewRequest = 0
        private var panRotates = true
        var followScanner: Binding<Bool>?
        var onMapTap: (() -> Void)?
        weak var mapTapGesture: UITapGestureRecognizer?

        init(
            model: PointCloudModel,
            geometry: LiveGeometryModel,
            camera: CameraSessionController,
            calibration: CalibrationStore
        ) {
            self.model = model
            self.geometry = geometry
            self.camera = camera
            self.calibration = calibration
        }

        func attach(to view: MTKView, savedMap: SavedMapRenderRequest?) {
            renderer = PointCloudRenderer(
                view: view,
                model: model,
                geometry: geometry,
                camera: camera,
                calibration: calibration,
                savedMap: savedMap
            )
            if renderer == nil, let savedMap {
                DispatchQueue.main.async { savedMap.completed(0, "No se pudo iniciar el visor Metal.") }
            }
            view.delegate = renderer
        }

        func setVisibility(points: Bool, surfaces: Bool, axes: Bool,
                           ceiling: Bool, ceilingCutHeightM: Float?, controlPoints: Bool = true,
                           uncoloredPoints: Bool = PointCloudColorDisplay.showUncoloredByDefault) {
            renderer?.setVisibility(points: points, surfaces: surfaces, axes: axes,
                                    ceiling: ceiling, ceilingCutHeightM: ceilingCutHeightM,
                                    controlPoints: controlPoints, uncoloredPoints: uncoloredPoints)
        }

        func consumeTopViewRequest(_ value: Int) {
            guard value != lastTopViewRequest else { return }
            lastTopViewRequest = value
            renderer?.showTopView()
        }

        func setFollowEnabled(_ value: Bool) { renderer?.setFollowEnabled(value) }

        func setStructuralReference(_ value: AtlasStructuralReferenceStatus?) {
            renderer?.setStructuralReference(value)
        }

        @objc func pan(_ recognizer: UIPanGestureRecognizer) {
            if recognizer.state == .began {
                // Keep the two-finger pinch free of pan competition: only an
                // explicit three-finger drag pauses following to explore.
                panRotates = recognizer.minimumNumberOfTouches == 1
                if !panRotates, renderer?.beginExploration() == true {
                    followScanner?.wrappedValue = false
                }
            }
            let delta = recognizer.translation(in: recognizer.view)
            recognizer.setTranslation(.zero, in: recognizer.view)
            renderer?.drag(deltaX: Float(delta.x), deltaY: Float(delta.y),
                           viewportHeight: Float(recognizer.view?.bounds.height ?? 1),
                           rotate: panRotates)
        }

        @objc func tap() { onMapTap?() }

        @objc func pinch(_ recognizer: UIPinchGestureRecognizer) {
            renderer?.zoom(scale: Float(recognizer.scale))
            recognizer.scale = 1
        }
    }
}
