import ARKit
import CoreVideo
import MetalKit
import simd

private struct ViewerUniforms {
    var viewProjection: simd_float4x4
    var pointSize: Float
    var worldScale: Float
    // x = 0 reflectivity / 1 all RGB / 2 valid RGB only. Add 2 to an RGB mode
    // for the current wall mask. y = upper map-Z cut. The greatest
    // finite Float disables the cut without changing the 80-byte Metal ABI.
    var padding = SIMD2<Float>(0, .greatestFiniteMagnitude)
}

private struct CameraPointUniforms {
    var projection: simd_float4x4
    var lidarToCamera: simd_float4x4
    var viewToImage: simd_float3x3
    var pointSize: Float
    var displayMode: UInt32
    var padding0: Float = 0
    var padding1: Float = 0
}

private struct CameraVertex {
    var position: SIMD2<Float>
    var textureCoordinate: SIMD2<Float>
}

// Explicit float4 fields keep Swift and Metal layouts identical (32-byte stride).
private struct GeometryVertex {
    var position: SIMD4<Float>
    var color: SIMD4<Float>
}

struct SavedMapRenderRequest {
    let minimum: SIMD3<Float>
    let maximum: SIMD3<Float>
    let completed: (Int, String?) -> Void
}

final class PointCloudRenderer: NSObject, MTKViewDelegate {
    private let model: PointCloudModel
    private let geometry: LiveGeometryModel
    private let camera: CameraSessionController
    private let calibration: CalibrationStore
    private let commandQueue: MTLCommandQueue
    private let viewerPipeline: MTLRenderPipelineState
    private let surfacePipeline: MTLRenderPipelineState
    private let axisPipeline: MTLRenderPipelineState
    private let cameraBackgroundPipeline: MTLRenderPipelineState
    private let cameraPointPipeline: MTLRenderPipelineState
    private let depthState: MTLDepthStencilState
    private let backgroundDepthState: MTLDepthStencilState
    private let textureCache: CVMetalTextureCache
    private var pointBuffer: MTLBuffer?
    private var wallMaskBuffer: MTLBuffer?
    private var wallMask: AtlasReferenceWallMask?
    private var loadedCloudRevision: UInt64 = .max
    private var pointCount = 0
    private var loadedPointRevision: UInt64 = .max
    private var loadedGeometryGeneration: UInt64 = .max
    private var loadedControlGeneration: UInt64 = .max
    private var controlBuffer: MTLBuffer?
    private var controlVertexCount = 0
    private var showControlPoints = true
    private var structuralReference: AtlasStructuralReferenceStatus?
    private var displayedReference: AtlasStructuralReferenceStatus?
    private let referenceLabel = UILabel()
    private let referenceAimLabel = UILabel()
    private var referenceRevision: UInt64 = 0
    private var loadedReferenceRevision: UInt64 = .max
    private var referenceBuffer: MTLBuffer?
    private var referenceVertexCount = 0
    private var geometryVertexBuffer: MTLBuffer?
    private var geometryIndexBuffer: MTLBuffer?
    private var geometryIndexCount = 0
    private var axisBuffer: MTLBuffer?
    private var axisVertexCount = 0
    private var fittedGeometry = false
    private var yaw: Float = 0
    private var pitch: Float = -0.15
    private var distance: Float = 7
    private var maximumDistance: Float = 30
    private let savedMap: SavedMapRenderRequest?
    private var fittedSavedMap = false
    private var reportedSavedMap = false
    private var viewTarget = SIMD3<Float>(0, 0, -1.4)
    private var isWorldFrame = false
    private var mapViewActive = false
    private var followEnabled = true
    private var followTarget: SIMD3<Float>?
    private var followTracking = false
    private var followReceivedUptime: TimeInterval?
    private var followDrawUptime: TimeInterval?
    private var hasFollowedPose = false
    private var loadedMotionRevision: UInt64 = .max
    private var trailBuffer: MTLBuffer?
    private var trailIndexBuffer: MTLBuffer?
    private var trailIndexCount = 0
    private var hasRgb = false
    private var observedRgbOnly = false
    private var showPoints = true
    private var showUncoloredPoints = PointCloudColorDisplay.showUncoloredByDefault
    private var showSurfaces = true
    private var showAxes = true
    private var showCeiling = false
    private var ceilingCutHeightM: Float?
    private let cameraLock = NSLock()
#if DEBUG
    private var checkedCameraProjectionOrientations = Set<Int>()
    private var cameraProjectionDiagnostics = [[String: Any]]()
    private let cameraProjectionDiagnosticID = UUID().uuidString
    private let cameraProjectionDiagnosticQueue = DispatchQueue(label: "atlas.preview.projection-check")
#endif

    init?(
        view: MTKView,
        model: PointCloudModel,
        geometry: LiveGeometryModel,
        camera: CameraSessionController,
        calibration: CalibrationStore,
        savedMap: SavedMapRenderRequest? = nil
    ) {
        self.savedMap = savedMap
        guard let device = view.device,
              let commandQueue = device.makeCommandQueue(),
              let library = try? device.makeLibrary(source: Self.shaderSource, options: nil)
        else { return nil }

        func makePipeline(vertex: String, fragment: String) -> MTLRenderPipelineState? {
            guard let vertexFunction = library.makeFunction(name: vertex),
                  let fragmentFunction = library.makeFunction(name: fragment)
            else { return nil }
            let descriptor = MTLRenderPipelineDescriptor()
            descriptor.vertexFunction = vertexFunction
            descriptor.fragmentFunction = fragmentFunction
            descriptor.colorAttachments[0].pixelFormat = view.colorPixelFormat
            descriptor.depthAttachmentPixelFormat = view.depthStencilPixelFormat
            return try? device.makeRenderPipelineState(descriptor: descriptor)
        }

        guard let viewerPipeline = makePipeline(
                  vertex: "viewerPointVertex",
                  fragment: "viewerPointFragment"
              ),
              let cameraBackgroundPipeline = makePipeline(
                  vertex: "cameraBackgroundVertex",
                  fragment: "cameraBackgroundFragment"
              ),
              let cameraPointPipeline = makePipeline(
                  vertex: "cameraPointVertex",
                  fragment: "cameraPointFragment"
              ),
              let surfacePipeline = makePipeline(
                  vertex: "geometryVertex",
                  fragment: "surfaceFragment"
              ),
              let axisPipeline = makePipeline(
                  vertex: "geometryVertex",
                  fragment: "axisFragment"
              )
        else { return nil }

        let depthDescriptor = MTLDepthStencilDescriptor()
        depthDescriptor.depthCompareFunction = .less
        depthDescriptor.isDepthWriteEnabled = true
        guard let depthState = device.makeDepthStencilState(descriptor: depthDescriptor) else {
            return nil
        }

        let backgroundDepthDescriptor = MTLDepthStencilDescriptor()
        backgroundDepthDescriptor.depthCompareFunction = .always
        backgroundDepthDescriptor.isDepthWriteEnabled = false
        guard let backgroundDepthState = device.makeDepthStencilState(
            descriptor: backgroundDepthDescriptor
        ) else { return nil }

        var cache: CVMetalTextureCache?
        guard CVMetalTextureCacheCreate(nil, nil, device, nil, &cache) == kCVReturnSuccess,
              let cache
        else { return nil }

        self.model = model
        self.geometry = geometry
        self.camera = camera
        self.calibration = calibration
        self.commandQueue = commandQueue
        self.viewerPipeline = viewerPipeline
        self.surfacePipeline = surfacePipeline
        self.axisPipeline = axisPipeline
        self.cameraBackgroundPipeline = cameraBackgroundPipeline
        self.cameraPointPipeline = cameraPointPipeline
        self.depthState = depthState
        self.backgroundDepthState = backgroundDepthState
        textureCache = cache
        super.init()
        for label in [referenceLabel, referenceAimLabel] {
            label.isHidden = true
            label.isUserInteractionEnabled = false
            label.isAccessibilityElement = true
            label.font = .preferredFont(forTextStyle: .caption1)
            label.adjustsFontForContentSizeCategory = true
            label.textAlignment = .center
            label.backgroundColor = UIColor.black.withAlphaComponent(0.85)
            label.layer.cornerRadius = 5
            label.clipsToBounds = true
            view.addSubview(label)
        }
        referenceLabel.accessibilityIdentifier = "structuralReferenceMapMarker"
        referenceAimLabel.accessibilityIdentifier = "structuralReferenceAimMarker"
        referenceAimLabel.text = "Apunta aquí"
        referenceAimLabel.textColor = .cyan
    }

    private static let shaderSource = """
    #include <metal_stdlib>
    using namespace metal;

    struct WirePoint {
        packed_float3 position;
        uchar reflectivity;
        uchar tag;
        ushort reserved;
    };

    struct ViewerUniforms {
        float4x4 viewProjection;
        float pointSize;
        float worldScale;
        float2 padding;
    };

    struct ViewerPointOut {
        float4 position [[position]];
        float pointSize [[point_size]];
        float4 color;
    };

    vertex ViewerPointOut viewerPointVertex(
        uint vertexID [[vertex_id]],
        const device WirePoint* points [[buffer(0)]],
        constant ViewerUniforms& uniforms [[buffer(1)]],
        const device uchar* wallMask [[buffer(2)]]) {
        const WirePoint point = points[vertexID];
        const float3 livox = float3(point.position);
        const float3 world = float3(-livox.y, livox.z, -livox.x) * uniforms.worldScale;
        const float intensity = float(point.reflectivity) / 255.0;
        const uint adjacency = point.tag & 0x03;
        const uint particles = (point.tag >> 2) & 0x03;
        const uint other = (point.tag >> 4) & 0x03;
        const bool lowConfidence = adjacency == 2 || particles == 2 || other == 2;
        const bool mediumConfidence = adjacency == 1 || particles == 1 || other == 1;

        float3 color = mix(float3(0.05, 0.35, 1.0), float3(1.0, 0.9, 0.2), intensity);
        if (lowConfidence) {
            color = float3(1.0, 0.1, 0.12);
        } else if (mediumConfidence) {
            color = float3(1.0, 0.45, 0.05);
        }

        const bool hasValidRgb = (point.reserved >> 8) == 1;
        const bool showWallMask = uniforms.padding.x > 2.5;
        const float colorMode = showWallMask ? uniforms.padding.x - 2.0 : uniforms.padding.x;
        const bool hideUncolored = colorMode > 1.5 && !hasValidRgb;
        if (colorMode > 0.5) {
            color = hasValidRgb
                ? float3(point.reflectivity, point.tag, point.reserved & 255) / 255.0
                : float3(0.55);
        }
        if (showWallMask && hasValidRgb && (wallMask[vertexID >> 3] & (1u << (vertexID & 7u)))) {
            color = float3(1.0, 0.2, 0.85);
        }
        ViewerPointOut output;
        output.position = uniforms.viewProjection * float4(world, 1.0);
        output.pointSize = hideUncolored ? 0.0 : uniforms.pointSize;
        output.color = float4(color, hideUncolored || livox.z >= uniforms.padding.y ? 0.0 : 1.0);
        return output;
    }

    fragment float4 viewerPointFragment(
        ViewerPointOut input [[stage_in]],
        float2 pointCoordinate [[point_coord]]) {
        if (input.color.a < 0.5 || distance(pointCoordinate, float2(0.5)) > 0.5) {
            discard_fragment();
        }
        return input.color;
    }

    struct GeometryVertex {
        float4 position;
        float4 color;
    };

    struct GeometryOut {
        float4 position [[position]];
        float3 worldPosition;
        float4 color;
        float mapHeight;
        float ceilingCutHeight;
    };

    vertex GeometryOut geometryVertex(
        uint vertexID [[vertex_id]],
        const device GeometryVertex* vertices [[buffer(0)]],
        constant ViewerUniforms& uniforms [[buffer(1)]]) {
        const GeometryVertex source = vertices[vertexID];
        const float3 map = source.position.xyz;
        // Identical map-to-view conversion and scale as the point shader.
        const float3 world = float3(-map.y, map.z, -map.x) * uniforms.worldScale;
        GeometryOut output;
        output.position = uniforms.viewProjection * float4(world, 1.0);
        output.worldPosition = world;
        output.color = source.color;
        output.mapHeight = map.z;
        output.ceilingCutHeight = uniforms.padding.y;
        return output;
    }

    fragment float4 surfaceFragment(GeometryOut input [[stage_in]]) {
        if (input.mapHeight >= input.ceilingCutHeight) discard_fragment();
        const float3 crossProduct = cross(dfdx(input.worldPosition), dfdy(input.worldPosition));
        const float3 normal = crossProduct / max(length(crossProduct), 0.000001);
        const float diffuse = abs(dot(normal, normalize(float3(0.4, 0.7, 0.6))));
        return float4(input.color.rgb * (0.45 + 0.55 * diffuse), 1.0);
    }

    fragment float4 axisFragment(GeometryOut input [[stage_in]]) {
        if (input.mapHeight >= input.ceilingCutHeight) discard_fragment();
        return input.color;
    }

    struct CameraVertex {
        float2 position;
        float2 textureCoordinate;
    };

    struct CameraBackgroundOut {
        float4 position [[position]];
        float2 textureCoordinate;
    };

    vertex CameraBackgroundOut cameraBackgroundVertex(
        uint vertexID [[vertex_id]],
        const device CameraVertex* vertices [[buffer(0)]]) {
        CameraBackgroundOut output;
        output.position = float4(vertices[vertexID].position, 1.0, 1.0);
        output.textureCoordinate = vertices[vertexID].textureCoordinate;
        return output;
    }

    float3 sampleCameraRGB(
        float2 uv,
        texture2d<float, access::sample> textureY,
        texture2d<float, access::sample> textureCbCr) {
        constexpr sampler cameraSampler(address::clamp_to_edge, filter::linear);
        const float y = textureY.sample(cameraSampler, uv).r;
        const float2 chroma = textureCbCr.sample(cameraSampler, uv).rg - float2(0.5);
        return saturate(float3(
            y + 1.4020 * chroma.y,
            y - 0.3441 * chroma.x - 0.7141 * chroma.y,
            y + 1.7720 * chroma.x));
    }

    fragment float4 cameraBackgroundFragment(
        CameraBackgroundOut input [[stage_in]],
        texture2d<float, access::sample> textureY [[texture(0)]],
        texture2d<float, access::sample> textureCbCr [[texture(1)]]) {
        return float4(sampleCameraRGB(input.textureCoordinate, textureY, textureCbCr), 1.0);
    }

    struct CameraPointUniforms {
        float4x4 projection;
        float4x4 lidarToCamera;
        float3x3 viewToImage;
        float pointSize;
        uint displayMode;
        float padding0;
        float padding1;
    };

    struct CameraPointOut {
        float4 position [[position]];
        float pointSize [[point_size]];
        float2 imageUV;
        float confidence;
        uint displayMode [[flat]];
    };

    vertex CameraPointOut cameraPointVertex(
        uint vertexID [[vertex_id]],
        const device WirePoint* points [[buffer(0)]],
        constant CameraPointUniforms& uniforms [[buffer(1)]]) {
        const WirePoint point = points[vertexID];
        const float4 cameraPoint = uniforms.lidarToCamera * float4(float3(point.position), 1.0);
        const float4 clip = uniforms.projection * cameraPoint;
        const float2 ndc = clip.xy / max(0.00001, clip.w);
        const float2 viewUV = float2((ndc.x + 1.0) * 0.5, (1.0 - ndc.y) * 0.5);
        const float2 imageUV = (uniforms.viewToImage * float3(viewUV, 1.0)).xy;
        const bool visible = cameraPoint.z < -0.03 && clip.w > 0.0 &&
            all(imageUV >= float2(0.0)) && all(imageUV <= float2(1.0));

        const uint adjacency = point.tag & 0x03;
        const uint particles = (point.tag >> 2) & 0x03;
        const uint other = (point.tag >> 4) & 0x03;
        const bool lowConfidence = adjacency == 2 || particles == 2 || other == 2;
        const bool mediumConfidence = adjacency == 1 || particles == 1 || other == 1;

        CameraPointOut output;
        output.position = visible ? clip : float4(2.0, 2.0, 2.0, 1.0);
        output.pointSize = visible ? uniforms.pointSize : 0.0;
        output.imageUV = imageUV;
        output.confidence = lowConfidence ? 0.0 : (mediumConfidence ? 0.5 : 1.0);
        output.displayMode = uniforms.displayMode;
        return output;
    }

    fragment float4 cameraPointFragment(
        CameraPointOut input [[stage_in]],
        float2 pointCoordinate [[point_coord]],
        texture2d<float, access::sample> textureY [[texture(0)]],
        texture2d<float, access::sample> textureCbCr [[texture(1)]]) {
        if (distance(pointCoordinate, float2(0.5)) > 0.5) {
            discard_fragment();
        }
        float3 rgb = input.displayMode == 1
            ? float3(0.0, 1.0, 0.95)
            : sampleCameraRGB(input.imageUV, textureY, textureCbCr);
        if (input.confidence < 0.25) {
            rgb = mix(rgb, float3(1.0, 0.05, 0.05), 0.75);
        } else if (input.confidence < 0.75) {
            rgb = mix(rgb, float3(1.0, 0.45, 0.05), 0.45);
        }
        return float4(rgb, 1.0);
    }
    """

    func orbit(deltaX: Float, deltaY: Float) {
        guard !shouldRenderCamera else { return }
        cameraLock.lock()
        yaw -= deltaX * 0.006
        pitch = min(.pi / 2, max(-1.35, pitch - deltaY * 0.006))
        cameraLock.unlock()
    }

    @discardableResult
    func beginExploration() -> Bool {
        guard !shouldRenderCamera else { return false }
        cameraLock.lock(); defer { cameraLock.unlock() }
        guard isWorldFrame || mapViewActive else { return false }
        followEnabled = false
        return true
    }

    func drag(deltaX: Float, deltaY: Float, viewportHeight: Float, rotate: Bool) {
        guard deltaX.isFinite, deltaY.isFinite, !shouldRenderCamera else { return }
        cameraLock.lock()
        let map = isWorldFrame || mapViewActive
        if map && !rotate {
            let forward = -SIMD3<Float>(sin(yaw) * cos(pitch), sin(pitch), cos(yaw) * cos(pitch))
            let up = abs(cos(pitch)) < 0.001 ? SIMD3<Float>(-sin(yaw), 0, -cos(yaw)) : SIMD3(0, 1, 0)
            let right = simd_normalize(simd_cross(forward, up))
            let correctedUp = simd_cross(right, forward)
            let unitsPerPoint = 2 * distance * tan(Float.pi / 6) / max(1, viewportHeight)
            viewTarget += (-right * deltaX + correctedUp * deltaY) * unitsPerPoint
            cameraLock.unlock()
        } else {
            cameraLock.unlock()
            orbit(deltaX: deltaX, deltaY: deltaY)
        }
    }

    func setFollowEnabled(_ enabled: Bool) {
        cameraLock.lock(); defer { cameraLock.unlock() }
        if enabled && !followEnabled {
            yaw = 0; pitch = .pi / 2
            if let followTarget { viewTarget = followTarget }
        }
        followEnabled = enabled
    }

    func zoom(scale: Float) {
        guard scale.isFinite, scale > 0, !shouldRenderCamera else { return }
        cameraLock.lock()
        distance = min(maximumDistance, max(1.2, distance / scale))
        cameraLock.unlock()
    }

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {}

    func setVisibility(points: Bool, surfaces: Bool, axes: Bool,
                       ceiling: Bool, ceilingCutHeightM: Float?, controlPoints: Bool = true,
                       uncoloredPoints: Bool = PointCloudColorDisplay.showUncoloredByDefault) {
        cameraLock.lock()
        showPoints = points
        showUncoloredPoints = uncoloredPoints
        showSurfaces = surfaces
        showAxes = axes
        showCeiling = ceiling
        showControlPoints = controlPoints
        self.ceilingCutHeightM = ceilingCutHeightM.flatMap { $0.isFinite ? $0 : nil }
        cameraLock.unlock()
    }

    func setStructuralReference(_ status: AtlasStructuralReferenceStatus?) {
        cameraLock.lock()
        let visible = status?.hasVisibleFrame == true ? status : nil
        if structuralReference != visible {
            structuralReference = visible
            referenceRevision &+= 1
        }
        cameraLock.unlock()
    }

    /// Recenter from above on the last measured pose, retaining the chosen zoom.
    func showTopView() {
        guard !shouldRenderCamera else { return }
        cameraLock.lock()
        if isWorldFrame || mapViewActive {
            yaw = 0
            pitch = .pi / 2
            followEnabled = true
            if let followTarget { viewTarget = followTarget }
        }
        cameraLock.unlock()
    }

    private var shouldRenderCamera: Bool {
        if savedMap != nil { return false }
        cameraLock.lock()
        let worldFrame = isWorldFrame || mapViewActive
        let mapOnly = observedRgbOnly
        cameraLock.unlock()
        // World-frame camera preview is opt-in and background-only: a fixed map
        // cannot use the live LiDAR-to-camera extrinsic as an AR overlay.
        return !mapOnly && camera.shouldRenderCamera && (!worldFrame || camera.cameraPreviewRequested)
    }

    func draw(in view: MTKView) {
        geometry.expireIfStale()
        geometry.expireControlPoints()
        updatePointBuffer(device: view.device)
        if let savedMap, !fittedSavedMap, pointCount > 0, view.drawableSize.width > 0, view.drawableSize.height > 0 {
            let aspect = Float(view.drawableSize.width / view.drawableSize.height)
            let center = (savedMap.minimum + savedMap.maximum) * 0.5
            let radius = simd_length(savedMap.maximum - savedMap.minimum) * 0.5 * 0.18
            let halfFOV = atan(tan(Float.pi / 6) * min(1, aspect))
            cameraLock.lock()
            viewTarget = SIMD3(-center.y, center.z, -center.x) * 0.18
            distance = max(1.2, radius * 1.12 / sin(halfFOV))
            maximumDistance = max(30, distance * 4)
            yaw = 0.35
            pitch = 0.85
            followEnabled = false
            cameraLock.unlock()
            fittedSavedMap = true
        }
        updateMotionBuffer(device: view.device)
        if !observedRgbOnly {
            updateGeometryBuffers(device: view.device)
            updateControlBuffer(device: view.device)
        }
        updateReferenceBuffer(device: view.device)
        guard let drawable = view.currentDrawable,
              let pass = view.currentRenderPassDescriptor,
              let commandBuffer = commandQueue.makeCommandBuffer()
        else { return }

        var renderedCamera = false
        if shouldRenderCamera, let frame = camera.session.currentFrame {
            renderedCamera = encodeCamera(frame: frame, in: view, pass: pass, commandBuffer: commandBuffer)
        }
        if renderedCamera {
            referenceLabel.isHidden = true
            referenceAimLabel.isHidden = true
        } else {
            encodeViewer(in: view, pass: pass, commandBuffer: commandBuffer)
        }

        commandBuffer.present(drawable)
        commandBuffer.commit()
    }

    private func encodeCamera(
        frame: ARFrame,
        in view: MTKView,
        pass: MTLRenderPassDescriptor,
        commandBuffer: MTLCommandBuffer
    ) -> Bool {
        guard let textures = makeCameraTextures(pixelBuffer: frame.capturedImage),
              let encoder = commandBuffer.makeRenderCommandEncoder(descriptor: pass)
        else { return false }

        let orientation = view.window?.windowScene?.interfaceOrientation ?? .portrait
        let viewportSize = view.bounds.size
        let displayMode = camera.displayMode
        cameraLock.lock()
        let canProjectSensorPoints = !isWorldFrame && !mapViewActive
        cameraLock.unlock()
        // Showing the camera while SLAM is running is for framing/recording.
        // Never project world coordinates using the sensor extrinsic transform.
        if displayMode == .calibrationOverlay || !canProjectSensorPoints {
            let vertices = cameraVertices(
                frame: frame,
                orientation: orientation,
                viewportSize: viewportSize
            )
            encoder.setRenderPipelineState(cameraBackgroundPipeline)
            encoder.setDepthStencilState(backgroundDepthState)
            vertices.withUnsafeBytes { bytes in
                if let baseAddress = bytes.baseAddress {
                    encoder.setVertexBytes(
                        baseAddress,
                        length: bytes.count,
                        index: 0
                    )
                }
            }
            encoder.setFragmentTexture(textures.y, index: 0)
            encoder.setFragmentTexture(textures.cbcr, index: 1)
            encoder.drawPrimitives(
                type: .triangleStrip,
                vertexStart: 0,
                vertexCount: vertices.count
            )
        }

        if canProjectSensorPoints, pointCount > 0, let pointBuffer {
            let displayToImage = frame.displayTransform(
                for: orientation,
                viewportSize: viewportSize
            ).inverted()
            let projection = frame.camera.projectionMatrix(
                for: orientation,
                viewportSize: viewportSize,
                zNear: 0.03,
                zFar: 100
            )
            // Calibration produces native camera coordinates. ARKit's view
            // matrix applies the viewport orientation; multiplying by the
            // camera transform cancels world pose, leaving only that rotation.
            let nativeToOrientedCamera = frame.camera.viewMatrix(for: orientation) * frame.camera.transform
            let nativeCameraProjection = projection * nativeToOrientedCamera
#if DEBUG
            checkCameraProjection(frame: frame, orientation: orientation, viewportSize: viewportSize,
                                  projection: projection, nativeCameraProjection: nativeCameraProjection,
                                  nativeToOrientedCamera: nativeToOrientedCamera)
#endif
            var uniforms = CameraPointUniforms(
                projection: nativeCameraProjection,
                lidarToCamera: lidarToCameraMatrix(),
                viewToImage: affineMatrix(displayToImage),
                pointSize: max(3.5, Float(view.contentScaleFactor) * 2.2),
                displayMode: displayMode == .calibrationOverlay ? 1 : 0
            )

            encoder.setRenderPipelineState(cameraPointPipeline)
            encoder.setDepthStencilState(depthState)
            encoder.setVertexBuffer(pointBuffer, offset: 0, index: 0)
            encoder.setVertexBytes(
                &uniforms,
                length: MemoryLayout<CameraPointUniforms>.stride,
                index: 1
            )
            encoder.setFragmentTexture(textures.y, index: 0)
            encoder.setFragmentTexture(textures.cbcr, index: 1)
            encoder.drawPrimitives(type: .point, vertexStart: 0, vertexCount: pointCount)
        }
        encoder.endEncoding()

        let retainedTextures = (textures.yReference, textures.cbcrReference)
        commandBuffer.addCompletedHandler { _ in
            _ = retainedTextures
        }
        return true
    }

#if DEBUG
    /// An opt-in presentation diagnostic; never changes calibration or capture.
    private func checkCameraProjection(
        frame: ARFrame, orientation: UIInterfaceOrientation, viewportSize: CGSize,
        projection: simd_float4x4, nativeCameraProjection: simd_float4x4,
        nativeToOrientedCamera: simd_float4x4
    ) {
        guard ProcessInfo.processInfo.arguments.contains("--atlas-check-camera-projection"),
              orientation != .unknown, viewportSize.width > 0, viewportSize.height > 0,
              !checkedCameraProjectionOrientations.contains(orientation.rawValue) else { return }
        let resolution = frame.camera.imageResolution
        guard resolution.width > 0, resolution.height > 0 else { return }
        let imageToView = frame.displayTransform(for: orientation, viewportSize: viewportSize)
        let k = frame.camera.intrinsics
        let points: [SIMD3<Float>] = [
            SIMD3(0, 0, -1), SIMD3(0.18, 0.12, -1), SIMD3(-0.18, 0.12, -1),
            SIMD3(0.18, -0.12, -1), SIMD3(-0.18, -0.12, -1),
            SIMD3(0.3, 0.2, -2), SIMD3(-0.3, -0.2, -2), SIMD3(0.05, -0.02, -0.3),
        ]
        func viewportPoint(_ matrix: simd_float4x4, _ point: SIMD3<Float>) -> CGPoint? {
            let clip = matrix * SIMD4(point.x, point.y, point.z, 1)
            guard clip.w.isFinite, clip.w > 0.00001 else { return nil }
            let ndc = clip / clip.w
            guard ndc.x.isFinite, ndc.y.isFinite else { return nil }
            return CGPoint(x: CGFloat((ndc.x + 1) * 0.5) * viewportSize.width,
                           y: CGFloat((1 - ndc.y) * 0.5) * viewportSize.height)
        }
        func error(_ a: CGPoint, _ b: CGPoint) -> Double {
            hypot(Double(a.x - b.x), Double(a.y - b.y))
        }
        func xy(_ point: CGPoint) -> [Double] { [Double(point.x), Double(point.y)] }
        var samples = [[String: Any]]()
        var maximumOldError = 0.0, maximumNewError = 0.0, maximumIntrinsicsError = 0.0
        for point in points {
            guard let oldPoint = viewportPoint(projection, point),
                  let newPoint = viewportPoint(nativeCameraProjection, point) else { return }
            let world = frame.camera.transform * SIMD4(point.x, point.y, point.z, 1)
            let reference = frame.camera.projectPoint(SIMD3(world.x, world.y, world.z),
                orientation: orientation, viewportSize: viewportSize)
            let depth = -point.z
            let imagePoint = CGPoint(
                x: CGFloat(k[0, 0] * point.x / depth + k[2, 0]) / resolution.width,
                y: CGFloat(k[2, 1] - k[1, 1] * point.y / depth) / resolution.height)
            let normalizedView = imagePoint.applying(imageToView)
            let intrinsicPoint = CGPoint(x: normalizedView.x * viewportSize.width,
                                         y: normalizedView.y * viewportSize.height)
            guard reference.x.isFinite, reference.y.isFinite,
                  intrinsicPoint.x.isFinite, intrinsicPoint.y.isFinite else { return }
            let oldError = error(oldPoint, reference), newError = error(newPoint, reference)
            let intrinsicError = error(newPoint, intrinsicPoint)
            maximumOldError = max(maximumOldError, oldError)
            maximumNewError = max(maximumNewError, newError)
            maximumIntrinsicsError = max(maximumIntrinsicsError, intrinsicError)
            samples.append([
                "native_camera_xyz_m": [point.x, point.y, point.z],
                "old_viewport_xy": xy(oldPoint), "corrected_viewport_xy": xy(newPoint),
                "project_point_api_xy": xy(reference), "intrinsics_display_transform_xy": xy(intrinsicPoint),
                "old_vs_api_error": oldError, "corrected_vs_api_error": newError,
                "corrected_vs_intrinsics_error": intrinsicError,
            ])
        }
        checkedCameraProjectionOrientations.insert(orientation.rawValue)
        cameraProjectionDiagnostics.append([
            "orientation_raw_value": orientation.rawValue, "camera_timestamp_s": frame.timestamp,
            "checked_unix_s": Date().timeIntervalSince1970,
            "viewport_size": [Double(viewportSize.width), Double(viewportSize.height)],
            "image_resolution_px": [Double(resolution.width), Double(resolution.height)],
            "coordinate_units": "UIKit viewport points, matching projectPoint and view.bounds",
            "projection_row_major": (0..<4).flatMap { row in (0..<4).map { projection[$0, row] } },
            "native_to_oriented_camera_row_major": (0..<4).flatMap { row in
                (0..<4).map { nativeToOrientedCamera[$0, row] }
            },
            "maximum_old_vs_api_error": maximumOldError,
            "maximum_corrected_vs_api_error": maximumNewError,
            "maximum_corrected_vs_intrinsics_error": maximumIntrinsicsError, "samples": samples,
        ])
        let document: [String: Any] = [
            "schema_version": 1, "diagnostic_run_id": cameraProjectionDiagnosticID,
            "purpose": "Rendering orientation only; no calibration, clock or LiDAR accuracy verification",
            "calibration_flags_changed": false, "orientations": cameraProjectionDiagnostics,
        ]
        guard let data = try? JSONSerialization.data(withJSONObject: document, options: [.prettyPrinted, .sortedKeys]),
              let directory = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first
        else { return }
        let destination = directory.appendingPathComponent("ATLASPreviewProjection.json")
        cameraProjectionDiagnosticQueue.async {
            do { try data.write(to: destination, options: .atomic) }
            catch { print("[ATLAS PREVIEW] projection diagnostic write failed: \(error)") }
        }
        print("[ATLAS PREVIEW] orientation=\(orientation.rawValue) old/API=\(maximumOldError) corrected/API=\(maximumNewError) corrected/K+display=\(maximumIntrinsicsError) viewport points")
    }
#endif

    private func encodeViewer(
        in view: MTKView,
        pass: MTLRenderPassDescriptor,
        commandBuffer: MTLCommandBuffer
    ) {
        guard let encoder = commandBuffer.makeRenderCommandEncoder(descriptor: pass)
        else { return }

        let aspect = Float(view.drawableSize.width / max(1, view.drawableSize.height))
        cameraLock.lock()
        // A geometry message can precede the first world-frame cloud. Do not
        // mix an old sensor/demo buffer with map surfaces or a map-height cut.
        let drawPoints = observedRgbOnly ? (isWorldFrame && hasRgb) : showPoints && (!mapViewActive || isWorldFrame)
        let drawTrail = isWorldFrame || mapViewActive
        let drawSurfaces = !observedRgbOnly && showSurfaces
        let drawAxes = !observedRgbOnly && showAxes
        let drawControls = !observedRgbOnly && showControlPoints && (isWorldFrame || mapViewActive)
        let drawReference = isWorldFrame || mapViewActive
        let cutHeight = !observedRgbOnly && !showCeiling && (isWorldFrame || mapViewActive)
            ? ceilingCutHeightM ?? .greatestFiniteMagnitude : .greatestFiniteMagnitude
        let rgbMode = PointCloudColorDisplay.shaderMode(
            isWorldFrame: isWorldFrame, hasRgb: hasRgb, showUncolored: !observedRgbOnly && showUncoloredPoints)
        cameraLock.unlock()
        let showWallMask = isWorldFrame && hasRgb && wallMaskBuffer != nil && wallMask?.matches(displayedReference) == true
        var uniforms = ViewerUniforms(
            viewProjection: projectionMatrix(aspect: aspect) * viewMatrix(),
            pointSize: max(1.5, Float(view.contentScaleFactor) * 1.25),
            worldScale: 0.18,
            padding: SIMD2<Float>(showWallMask ? rgbMode + 2 : rgbMode, cutHeight)
        )
        func place(_ label: UILabel, at anchor: CGPoint?, below: Bool = false) {
            guard drawReference, referenceVertexCount > 0, let anchor else { label.isHidden = true; return }
            let size = label.intrinsicContentSize
            let x = min(max(0, anchor.x + 6), max(0, view.bounds.width - size.width - 12))
            let y = min(max(0, below ? anchor.y + 6 : anchor.y - size.height - 8), max(0, view.bounds.height - size.height - 4))
            label.frame = CGRect(x: x, y: y, width: size.width + 12, height: size.height + 4).integral
            label.isHidden = false
        }
        place(referenceLabel, at: displayedReference?.markerAnchor(viewProjection: uniforms.viewProjection,
              worldScale: uniforms.worldScale, viewport: view.bounds.size))
        place(referenceAimLabel, at: displayedReference?.aimAnchor(viewProjection: uniforms.viewProjection,
              worldScale: uniforms.worldScale, viewport: view.bounds.size), below: true)
        encoder.setDepthStencilState(depthState)
        encoder.setVertexBytes(&uniforms, length: MemoryLayout<ViewerUniforms>.stride, index: 1)
        if drawSurfaces, geometryIndexCount > 0,
           let geometryVertexBuffer, let geometryIndexBuffer {
            encoder.setRenderPipelineState(surfacePipeline)
            encoder.setVertexBuffer(geometryVertexBuffer, offset: 0, index: 0)
            // Let measured points remain visible where they coincide with a fitted plane.
            encoder.setDepthBias(0.0001, slopeScale: 0.5, clamp: 0.001)
            encoder.drawIndexedPrimitives(type: .triangle, indexCount: geometryIndexCount,
                                          indexType: .uint32, indexBuffer: geometryIndexBuffer,
                                          indexBufferOffset: 0)
            encoder.setDepthBias(0, slopeScale: 0, clamp: 0)
        }
        if drawPoints, pointCount > 0, let pointBuffer {
            encoder.setRenderPipelineState(viewerPipeline)
            encoder.setVertexBuffer(pointBuffer, offset: 0, index: 0)
            if showWallMask, let wallMaskBuffer {
                encoder.setVertexBuffer(wallMaskBuffer, offset: 0, index: 2)
            } else {
                // Bind a valid Metal argument even for older streams with no mask.
                var emptyMask: UInt8 = 0
                encoder.setVertexBytes(&emptyMask, length: 1, index: 2)
            }
            encoder.drawPrimitives(type: .point, vertexStart: 0, vertexCount: pointCount)
        }
        if let savedMap, !reportedSavedMap, pointCount > 0 {
            reportedSavedMap = true
            let drawn = drawPoints && pointBuffer != nil ? pointCount : 0
            commandBuffer.addCompletedHandler { buffer in
                let error = buffer.status != .completed
                    ? (buffer.error?.localizedDescription ?? "Metal no completó el dibujo del mapa.")
                    : (drawn == 0 ? "Metal no pudo dibujar los puntos del mapa." : nil)
                DispatchQueue.main.async { savedMap.completed(error == nil ? drawn : 0, error) }
            }
        }
        if drawAxes, axisVertexCount > 0, let axisBuffer {
            encoder.setRenderPipelineState(axisPipeline)
            encoder.setVertexBuffer(axisBuffer, offset: 0, index: 0)
            encoder.drawPrimitives(type: .line, vertexStart: 0, vertexCount: axisVertexCount)
        }
        if drawControls, controlVertexCount > 0, let controlBuffer {
            // Control observations are a separate overlay: never ceiling-filter
            // them or make them disappear behind a measured floor/surface.
            uniforms.padding.y = .greatestFiniteMagnitude
            encoder.setVertexBytes(&uniforms, length: MemoryLayout<ViewerUniforms>.stride, index: 1)
            encoder.setDepthStencilState(backgroundDepthState)
            encoder.setRenderPipelineState(axisPipeline)
            encoder.setVertexBuffer(controlBuffer, offset: 0, index: 0)
            encoder.drawPrimitives(type: .line, vertexStart: 0, vertexCount: controlVertexCount)
        }
        if drawReference, referenceVertexCount > 0, let referenceBuffer {
            // This is a virtual SLAM-map frame, visually separate from measured
            // GNSS controls. Keep its marker visible through the ceiling cut.
            uniforms.padding.y = .greatestFiniteMagnitude
            encoder.setVertexBytes(&uniforms, length: MemoryLayout<ViewerUniforms>.stride, index: 1)
            encoder.setDepthStencilState(backgroundDepthState)
            encoder.setRenderPipelineState(axisPipeline)
            encoder.setVertexBuffer(referenceBuffer, offset: 0, index: 0)
            encoder.drawPrimitives(type: .line, vertexStart: 0, vertexCount: referenceVertexCount)
        }
        if drawTrail, trailIndexCount > 0, let trailBuffer, let trailIndexBuffer {
            // Measured trajectory is a display overlay; roof/floor clipping must
            // not conceal the current scanner or connect gaps in its history.
            uniforms.padding.y = .greatestFiniteMagnitude
            encoder.setVertexBytes(&uniforms, length: MemoryLayout<ViewerUniforms>.stride, index: 1)
            encoder.setDepthStencilState(backgroundDepthState)
            encoder.setRenderPipelineState(axisPipeline)
            encoder.setVertexBuffer(trailBuffer, offset: 0, index: 0)
            encoder.drawIndexedPrimitives(type: .triangle, indexCount: trailIndexCount,
                indexType: .uint32, indexBuffer: trailIndexBuffer, indexBufferOffset: 0)
        }
        encoder.endEncoding()
    }

    private func updateMotionBuffer(device: MTLDevice?) {
        guard let device, let snapshot = model.snapshotMotion(after: loadedMotionRevision) else { return }
        loadedMotionRevision = snapshot.revision
        cameraLock.lock()
        followTracking = snapshot.tracking
        followReceivedUptime = snapshot.receivedUptime
        if let position = snapshot.position {
            followTarget = SIMD3(-position.y, position.z, -position.x) * 0.18
            if followEnabled && !hasFollowedPose && snapshot.tracking {
                viewTarget = followTarget!
                hasFollowedPose = true
            }
        } else {
            followTarget = nil; hasFollowedPose = false
        }
        cameraLock.unlock()
        var vertices = [GeometryVertex]()
        var indices = [UInt32]()
        let color = SIMD4<Float>(0.1, 0.88, 1, 1)
        for index in snapshot.trail.indices {
            let point = snapshot.trail[index]
            let hasNext = index + 1 < snapshot.trail.count && !snapshot.trail[index + 1].startsSegment
            let hasPrevious = index > 0 && !point.startsSegment
            func normal(_ direction: SIMD3<Float>) -> SIMD3<Float>? {
                let length = hypot(direction.x, direction.y)
                guard length.isFinite, length > 0.0001 else { return nil }
                return SIMD3<Float>(-direction.y, direction.x, 0) / length
            }
            let incoming = hasPrevious ? normal(point.position - snapshot.trail[index - 1].position) : nil
            let outgoing = hasNext ? normal(snapshot.trail[index + 1].position - point.position) : nil
            var side = (outgoing ?? incoming ?? SIMD3<Float>(1, 0, 0)) * 0.04
            if let incoming, let outgoing {
                let sum = incoming + outgoing
                let length = simd_length(sum)
                if length > 0.0001 {
                    let miter = sum / length
                    // Use both adjacent directions so a corner does not pinch
                    // one whole edge to zero width; cap sharp-turn joins.
                    side = miter * (0.04 / max(0.5, simd_dot(miter, outgoing)))
                }
            }
            // An 8 cm ribbon remains legible from above; shared vertices bound
            // 10k measured samples to 20k ribbon vertices rather than six per edge.
            vertices.append(GeometryVertex(position: SIMD4(point.position - side, 1), color: color))
            vertices.append(GeometryVertex(position: SIMD4(point.position + side, 1), color: color))
            if hasPrevious {
                let a = UInt32((index - 1) * 2), b = UInt32(index * 2)
                indices.append(contentsOf: [a, a + 1, b, a + 1, b + 1, b])
            }
        }
        if let position = snapshot.position {
            let markerColor = snapshot.tracking ? color : SIMD4<Float>(1, 0.65, 0.15, 1)
            let center = UInt32(vertices.count)
            vertices.append(GeometryVertex(position: SIMD4(position, 1), color: markerColor))
            for i in 0..<24 {
                let angle = Float(i) * 2 * .pi / 24
                let edge = position + SIMD3<Float>(0.18 * cos(angle), 0.18 * sin(angle), 0)
                vertices.append(GeometryVertex(position: SIMD4(edge, 1), color: markerColor))
                indices.append(contentsOf: [center, center + 1 + UInt32(i), center + 1 + UInt32((i + 1) % 24)])
            }
        }
        trailBuffer = Self.makeBuffer(vertices, device: device)
        trailIndexBuffer = Self.makeBuffer(indices, device: device)
        trailIndexCount = trailBuffer == nil || trailIndexBuffer == nil ? 0 : indices.count
    }

    private func updateReferenceBuffer(device: MTLDevice?) {
        guard let device else { return }
        cameraLock.lock()
        let revision = referenceRevision, status = structuralReference
        cameraLock.unlock()
        guard revision != loadedReferenceRevision else { return }
        loadedReferenceRevision = revision
        displayedReference = status
        referenceLabel.text = status?.markerLabel
        if let status {
            let rgba = status.markerColor
            referenceLabel.textColor = UIColor(red: CGFloat(rgba.x), green: CGFloat(rgba.y),
                                               blue: CGFloat(rgba.z), alpha: 1)
        }
        referenceBuffer = nil
        referenceVertexCount = 0
        guard let status, status.hasVisibleFrame else { return }
        let origin = SIMD3<Float>(Float(status.origin.x), Float(status.origin.y), Float(status.origin.z))
        let axes = status.axes.map { SIMD3<Float>(Float($0.x), Float($0.y), Float($0.z)) }
        var vertices = [GeometryVertex]()
        func line(_ a: SIMD3<Float>, _ b: SIMD3<Float>, _ color: SIMD4<Float>) {
            vertices.append(GeometryVertex(position: SIMD4(a, 1), color: color))
            vertices.append(GeometryVertex(position: SIMD4(b, 1), color: color))
        }
        // Magenta marks the entire frame under construction, not just its tiny
        // origin. Saved frames retain their meaning when reobserved.
        let complete = status.isSaved && status.observabilityRank == 3
        let markerColor = status.markerColor
        for axis in 0..<3 {
            let direction = axes[axis]
            let axisColor = status.isBuilding ? markerColor : Self.axisColors[axis]
            if complete { line(origin, origin + direction * 0.65, Self.axisColors[axis]) }
            else {
                for segment in 0..<4 {
                    let offset = Float(segment) * 0.16
                    line(origin + direction * offset, origin + direction * (offset + 0.09), axisColor)
                }
            }
            line(origin - direction * 0.065, origin + direction * 0.065, markerColor)
        }
        // A larger double ring identifies the active origin even among surface
        // axes. This is a virtual marker, not a fitted surface boundary.
        let radii: [Float] = status.isBuilding ? [0.23, 0.28] : [0.14]
        for radius in radii {
            for index in 0..<32 {
                let a = Float(index) * 2 * .pi / 32, b = Float(index + 1) * 2 * .pi / 32
                line(origin + SIMD3(radius * cos(a), radius * sin(a), 0),
                     origin + SIMD3(radius * cos(b), radius * sin(b), 0), markerColor)
            }
        }
        if let target = status.guidance?.target {
            let center = SIMD3<Float>(target)
            let cyan = SIMD4<Float>(0, 1, 1, 1)
            for axis in 0..<3 {
                var ray = SIMD3<Float>.zero
                ray[axis] = 0.18
                line(center - ray, center + ray, cyan)
            }
            // Three rings keep the measured target discernible when the map rotates.
            for axis in 0..<3 {
                for i in 0..<20 {
                    let a = Float(i) * .pi / 10, b = Float(i + 1) * .pi / 10
                    var from = center, to = center
                    from[(axis+1)%3] += 0.12*cos(a); from[(axis+2)%3] += 0.12*sin(a)
                    to[(axis+1)%3] += 0.12*cos(b); to[(axis+2)%3] += 0.12*sin(b)
                    line(from, to, cyan)
                }
            }
        }
        referenceBuffer = Self.makeBuffer(vertices, device: device)
        referenceVertexCount = referenceBuffer == nil ? 0 : vertices.count
    }

    private func updateControlBuffer(device: MTLDevice?) {
        guard let device, let snapshot = geometry.snapshotControlPoints(after: loadedControlGeneration) else { return }
        loadedControlGeneration = snapshot.generation
        var vertices = [GeometryVertex]()
        for point in snapshot.points {
            let color: SIMD4<Float> = !point.rtkFixed ? SIMD4(0.55, 0.55, 0.55, 1)
                : point.state == .accepted ? SIMD4(1, 0.76, 0.12, 1)
                : point.state == .validation ? SIMD4(0.35, 0.8, 0.9, 1) : SIMD4(0.85, 0.35, 0.35, 1)
            func line(_ a: SIMD3<Float>, _ b: SIMD3<Float>) {
                vertices.append(GeometryVertex(position: SIMD4(point.position + a, 1), color: color))
                vertices.append(GeometryVertex(position: SIMD4(point.position + b, 1), color: color))
            }
            for axis in 0..<3 { var delta = SIMD3<Float>(repeating: 0); delta[axis] = 0.18; line(-delta, delta) }
            let ring: [SIMD3<Float>] = [SIMD3(0.24,0,0), SIMD3(0,0.24,0), SIMD3(-0.24,0,0), SIMD3(0,-0.24,0)]
            for i in 0..<4 { line(ring[i], ring[(i+1)%4]) }
        }
        controlBuffer = Self.makeBuffer(vertices, device: device)
        controlVertexCount = controlBuffer == nil ? 0 : vertices.count
    }

    private func updateGeometryBuffers(device: MTLDevice?) {
        guard let device,
              let snapshot = geometry.snapshot(after: loadedGeometryGeneration) else { return }
        loadedGeometryGeneration = snapshot.generation
        // Clearing or replacing a snapshot never leaves previous triangles behind.
        geometryVertexBuffer = nil
        geometryIndexBuffer = nil
        axisBuffer = nil
        geometryIndexCount = 0
        axisVertexCount = 0
        cameraLock.lock()
        if !snapshot.surfaces.isEmpty {
            if !mapViewActive { yaw = 0; pitch = .pi / 2 }
            mapViewActive = true
        } else if snapshot.sourceRevision == 0 && mapViewActive {
            // New connection/session: the next map starts from above. Temporary
            // empty/stale snapshots retain their source revision and view angle.
            yaw = 0
            pitch = .pi / 2
        }
        cameraLock.unlock()
        guard !snapshot.surfaces.isEmpty else {
            // Reset ordering marks a new connection/session. A stale or temporarily
            // empty surface snapshot in the same map must not reframe the camera.
            if snapshot.sourceRevision == 0 { fittedGeometry = false }
            return
        }

        var vertices = [GeometryVertex]()
        var indices = [UInt32]()
        var axes = [GeometryVertex]()
        vertices.reserveCapacity(snapshot.surfaces.reduce(0) { $0 + $1.vertices.count })
        indices.reserveCapacity(snapshot.surfaces.reduce(0) { $0 + $1.indices.count })
        axes.reserveCapacity(snapshot.surfaces.count * 6)
        var lower = SIMD3<Float>(repeating: .greatestFiniteMagnitude)
        var upper = SIMD3<Float>(repeating: -.greatestFiniteMagnitude)
        for surface in snapshot.surfaces {
            let base = UInt32(vertices.count)
            let color = Self.surfaceColors[Int(surface.id % UInt32(Self.surfaceColors.count))]
            for point in surface.vertices {
                vertices.append(GeometryVertex(position: SIMD4(point, 1), color: color))
                lower = simd_min(lower, point)
                upper = simd_max(upper, point)
            }
            indices.append(contentsOf: surface.indices.map { $0 + base })
            let length = min(0.6, max(0.25, sqrt(surface.areaSquareMeters) * 0.15))
            // A small normal offset prevents tangential axes from z-fighting the plane.
            let origin = surface.origin + surface.axes[2] * 0.008
            for axis in 0..<3 {
                let color = Self.axisColors[axis]
                axes.append(GeometryVertex(position: SIMD4(origin, 1), color: color))
                axes.append(GeometryVertex(position: SIMD4(origin + surface.axes[axis] * length, 1),
                                           color: color))
            }
        }
        geometryVertexBuffer = Self.makeBuffer(vertices, device: device)
        geometryIndexBuffer = Self.makeBuffer(indices, device: device)
        axisBuffer = Self.makeBuffer(axes, device: device)
        if geometryVertexBuffer != nil && geometryIndexBuffer != nil {
            geometryIndexCount = indices.count
        }
        if axisBuffer != nil { axisVertexCount = axes.count }
        if !fittedGeometry, !vertices.isEmpty {
            let center = (lower + upper) * 0.5
            let radius = simd_length(upper - lower) * 0.5 * 0.18
            cameraLock.lock()
            if !followEnabled && !hasFollowedPose {
                viewTarget = SIMD3(-center.y, center.z, -center.x) * 0.18
                distance = min(30, max(1.2, radius * 2.8))
            }
            cameraLock.unlock()
            fittedGeometry = true
        }
    }

    private static func makeBuffer<T>(_ values: [T], device: MTLDevice) -> MTLBuffer? {
        guard !values.isEmpty else { return nil }
        return values.withUnsafeBytes { bytes in
            guard let base = bytes.baseAddress else { return nil }
            return device.makeBuffer(bytes: base, length: bytes.count, options: .storageModeShared)
        }
    }

    private static let surfaceColors: [SIMD4<Float>] = [
        SIMD4(0.18, 0.72, 0.86, 1), SIMD4(0.95, 0.57, 0.22, 1),
        SIMD4(0.62, 0.52, 0.88, 1), SIMD4(0.28, 0.75, 0.52, 1),
        SIMD4(0.87, 0.38, 0.49, 1), SIMD4(0.35, 0.57, 0.91, 1),
    ]
    private static let axisColors: [SIMD4<Float>] = [
        SIMD4(1, 0.18, 0.18, 1), SIMD4(0.2, 1, 0.25, 1), SIMD4(0.2, 0.5, 1, 1),
    ]

    private func makeCameraTextures(pixelBuffer: CVPixelBuffer) -> (
        y: MTLTexture,
        cbcr: MTLTexture,
        yReference: CVMetalTexture,
        cbcrReference: CVMetalTexture
    )? {
        guard CVPixelBufferGetPlaneCount(pixelBuffer) >= 2 else { return nil }
        var yReference: CVMetalTexture?
        var cbcrReference: CVMetalTexture?
        let yStatus = CVMetalTextureCacheCreateTextureFromImage(
            nil,
            textureCache,
            pixelBuffer,
            nil,
            .r8Unorm,
            CVPixelBufferGetWidthOfPlane(pixelBuffer, 0),
            CVPixelBufferGetHeightOfPlane(pixelBuffer, 0),
            0,
            &yReference
        )
        let cbcrStatus = CVMetalTextureCacheCreateTextureFromImage(
            nil,
            textureCache,
            pixelBuffer,
            nil,
            .rg8Unorm,
            CVPixelBufferGetWidthOfPlane(pixelBuffer, 1),
            CVPixelBufferGetHeightOfPlane(pixelBuffer, 1),
            1,
            &cbcrReference
        )
        guard yStatus == kCVReturnSuccess,
              cbcrStatus == kCVReturnSuccess,
              let yReference,
              let cbcrReference,
              let y = CVMetalTextureGetTexture(yReference),
              let cbcr = CVMetalTextureGetTexture(cbcrReference)
        else {
            CVMetalTextureCacheFlush(textureCache, 0)
            return nil
        }
        return (y, cbcr, yReference, cbcrReference)
    }

    private func cameraVertices(
        frame: ARFrame,
        orientation: UIInterfaceOrientation,
        viewportSize: CGSize
    ) -> [CameraVertex] {
        let transform = frame.displayTransform(
            for: orientation,
            viewportSize: viewportSize
        ).inverted()
        let corners: [(SIMD2<Float>, CGPoint)] = [
            (SIMD2(-1, -1), CGPoint(x: 0, y: 1)),
            (SIMD2(1, -1), CGPoint(x: 1, y: 1)),
            (SIMD2(-1, 1), CGPoint(x: 0, y: 0)),
            (SIMD2(1, 1), CGPoint(x: 1, y: 0)),
        ]
        return corners.map { position, viewPoint in
            let imagePoint = viewPoint.applying(transform)
            return CameraVertex(
                position: position,
                textureCoordinate: SIMD2(Float(imagePoint.x), Float(imagePoint.y))
            )
        }
    }

    private func affineMatrix(_ transform: CGAffineTransform) -> simd_float3x3 {
        simd_float3x3(columns: (
            SIMD3(Float(transform.a), Float(transform.b), 0),
            SIMD3(Float(transform.c), Float(transform.d), 0),
            SIMD3(Float(transform.tx), Float(transform.ty), 1)
        ))
    }

    private func lidarToCameraMatrix() -> simd_float4x4 {
        let transform = calibration.selectedProfile.lidarToCamera
        let r = transform.rotationMatrixRowMajor
        let t = transform.translationM
        return simd_float4x4(columns: (
            SIMD4(r[0], r[3], r[6], 0),
            SIMD4(r[1], r[4], r[7], 0),
            SIMD4(r[2], r[5], r[8], 0),
            SIMD4(t[0], t[1], t[2], 1)
        ))
    }

    private func updatePointBuffer(device: MTLDevice?) {
        guard let device, let snapshot = model.snapshot(after: loadedPointRevision) else { return }
        loadedPointRevision = snapshot.revision
        pointCount = snapshot.pointCount
        cameraLock.lock()
        if snapshot.isWorldFrame && !mapViewActive {
            yaw = 0
            pitch = .pi / 2
            viewTarget = .zero
            if followEnabled { distance = 3 }
        }
        if mapViewActive && !snapshot.isWorldFrame {
            // A sensor/demo cloud is centered near its own origin. Retaining a
            // distant map's orbit target can put that cloud completely offscreen.
            viewTarget = SIMD3(0, 0, -1.4)
            distance = 7
            yaw = 0
            pitch = -0.15
            fittedGeometry = false
        }
        mapViewActive = snapshot.isWorldFrame
        isWorldFrame = snapshot.isWorldFrame
        observedRgbOnly = snapshot.observedRgbOnly
        // Server-colored world points already have map coordinates. Provisional
        // RGB uses the same packed colors, never the local sensor-camera path.
        hasRgb = snapshot.hasRgb && (!snapshot.isProvisionalRgb || snapshot.isWorldFrame)
        cameraLock.unlock()
        if loadedCloudRevision != snapshot.cloudRevision {
            loadedCloudRevision = snapshot.cloudRevision
            pointBuffer = snapshot.data.withUnsafeBytes { bytes in
                guard !bytes.isEmpty, let baseAddress = bytes.baseAddress else { return nil }
                return device.makeBuffer(bytes: baseAddress, length: bytes.count, options: .storageModeShared)
            }
        }
        wallMask = snapshot.wallMask
        wallMaskBuffer = snapshot.wallMask?.bits.withUnsafeBytes { bytes in
            guard let baseAddress = bytes.baseAddress else { return nil }
            return device.makeBuffer(bytes: baseAddress, length: bytes.count, options: .storageModeShared)
        }
    }

    private func viewMatrix() -> simd_float4x4 {
        cameraLock.lock()
        let now = ProcessInfo.processInfo.systemUptime
        let elapsed = min(0.1, max(0, now - (followDrawUptime ?? now)))
        followDrawUptime = now
        if followEnabled, followTracking, isWorldFrame || mapViewActive,
           let followTarget, let received = followReceivedUptime, now - received <= 2 {
            // Follow changes only the orbit center. Manual viewing angles and
            // zoom remain independent; never extrapolate through tracking loss.
            let alpha = Float(1 - exp(-elapsed / 0.18))
            viewTarget += (followTarget - viewTarget) * alpha
        }
        let localYaw = yaw
        let localPitch = pitch
        let localDistance = distance
        let target = viewTarget
        cameraLock.unlock()
        let eye = target + SIMD3<Float>(
            localDistance * sin(localYaw) * cos(localPitch),
            localDistance * sin(localPitch),
            localDistance * cos(localYaw) * cos(localPitch)
        )
        // At exactly +Z in the SLAM map, forward and the usual up vector are
        // parallel. Use the continuous yaw-dependent limit of the orbit basis.
        let up = abs(cos(localPitch)) < 0.001
            ? SIMD3<Float>(-sin(localYaw), 0, -cos(localYaw)) : SIMD3<Float>(0, 1, 0)
        return lookAt(eye: eye, center: target, up: up)
    }

    private func projectionMatrix(aspect: Float) -> simd_float4x4 {
        cameraLock.lock()
        let topDownMap = (isWorldFrame || mapViewActive) && abs(pitch - .pi / 2) < 0.001
        let localDistance = distance
        let far: Float = savedMap == nil ? 200 : max(200, maximumDistance * 2)
        cameraLock.unlock()
        if topDownMap {
            let halfHeight = localDistance * tan(Float.pi / 6)
            let halfWidth = halfHeight * max(0.1, aspect)
            let near: Float = 0.05
            return simd_float4x4(columns: (
                SIMD4(1 / halfWidth, 0, 0, 0), SIMD4(0, 1 / halfHeight, 0, 0),
                SIMD4(0, 0, 1 / (near - far), 0), SIMD4(0, 0, near / (near - far), 1)
            ))
        }
        let fieldOfView: Float = 60 * .pi / 180
        let y = 1 / tan(fieldOfView * 0.5)
        let x = y / max(0.1, aspect)
        let near: Float = 0.05
        let z = far / (near - far)
        return simd_float4x4(columns: (
            SIMD4<Float>(x, 0, 0, 0),
            SIMD4<Float>(0, y, 0, 0),
            SIMD4<Float>(0, 0, z, -1),
            SIMD4<Float>(0, 0, z * near, 0)
        ))
    }

    private func lookAt(
        eye: SIMD3<Float>,
        center: SIMD3<Float>,
        up: SIMD3<Float>
    ) -> simd_float4x4 {
        let forward = simd_normalize(center - eye)
        let right = simd_normalize(simd_cross(forward, up))
        let correctedUp = simd_cross(right, forward)
        return simd_float4x4(columns: (
            SIMD4<Float>(right.x, correctedUp.x, -forward.x, 0),
            SIMD4<Float>(right.y, correctedUp.y, -forward.y, 0),
            SIMD4<Float>(right.z, correctedUp.z, -forward.z, 0),
            SIMD4<Float>(
                -simd_dot(right, eye),
                -simd_dot(correctedUp, eye),
                simd_dot(forward, eye),
                1
            )
        ))
    }
}
