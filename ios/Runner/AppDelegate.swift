import ARKit
import SceneKit
import Flutter
import UIKit

@main
@objc class AppDelegate: FlutterAppDelegate, FlutterImplicitEngineDelegate {
  override func application(
    _ application: UIApplication,
    didFinishLaunchingWithOptions launchOptions: [UIApplication.LaunchOptionsKey: Any]?
  ) -> Bool {
    return super.application(application, didFinishLaunchingWithOptions: launchOptions)
  }

  func didInitializeImplicitFlutterEngine(_ engineBridge: FlutterImplicitEngineBridge) {
    GeneratedPluginRegistrant.register(with: engineBridge.pluginRegistry)
    if let registrar = engineBridge.pluginRegistry.registrar(forPlugin: "ScanForgePlugin") {
      ScanForgePlugin.register(with: registrar)
    }
  }
}

// MARK: - ScanForge AR capture plugin

/// Wires the Dart channels (lib/capture/capture_source.dart) to ARKit.
final class ScanForgePlugin: NSObject, FlutterPlugin {
  private let capture = ARCaptureSession()
  private let keyframes = StreamBox()
  private let status = StreamBox()

  static func register(with registrar: FlutterPluginRegistrar) {
    let instance = ScanForgePlugin()
    let method = FlutterMethodChannel(name: "scanforge/capture", binaryMessenger: registrar.messenger())
    registrar.addMethodCallDelegate(instance, channel: method)
    FlutterEventChannel(name: "scanforge/keyframes", binaryMessenger: registrar.messenger())
      .setStreamHandler(instance.keyframes)
    FlutterEventChannel(name: "scanforge/status", binaryMessenger: registrar.messenger())
      .setStreamHandler(instance.status)
    registrar.register(ARPreviewFactory(capture: instance.capture), withId: "scanforge/ar_view")
    instance.capture.onKeyframe = { [weak instance] data in
      instance?.keyframes.sink?(FlutterStandardTypedData(bytes: data))
    }
    instance.capture.onStatus = { [weak instance] map in instance?.status.sink?(map) }
  }

  func handle(_ call: FlutterMethodCall, result: @escaping FlutterResult) {
    let args = call.arguments as? [String: Any] ?? [:]
    switch call.method {
    case "getCapabilities":
      result(capture.capabilities())
    case "start":
      do {
        try capture.start(
          minTrans: Float(args["minTransM"] as? Double ?? 0.05),
          minRotDeg: Float(args["minRotDeg"] as? Double ?? 5),
          maxHz: args["maxHz"] as? Double ?? 5)
        result(nil)
      } catch {
        result(FlutterError(code: "AR_ERROR", message: error.localizedDescription, details: nil))
      }
    case "pause":
      capture.capturing = false
      result(nil)
    case "resume":
      capture.capturing = true
      result(nil)
    case "stop":
      capture.stop()
      result(nil)
    default:
      result(FlutterMethodNotImplemented)
    }
  }
}

final class StreamBox: NSObject, FlutterStreamHandler {
  var sink: FlutterEventSink?
  func onListen(withArguments arguments: Any?, eventSink events: @escaping FlutterEventSink) -> FlutterError? {
    sink = events
    return nil
  }
  func onCancel(withArguments arguments: Any?) -> FlutterError? {
    sink = nil
    return nil
  }
}

/// Live camera preview sharing the capture ARSession.
final class ARPreviewFactory: NSObject, FlutterPlatformViewFactory {
  private let capture: ARCaptureSession
  init(capture: ARCaptureSession) { self.capture = capture }

  func create(withFrame frame: CGRect, viewIdentifier viewId: Int64, arguments args: Any?) -> FlutterPlatformView {
    ARPreviewView(frame: frame, session: capture.session)
  }

  func createArgsCodec() -> FlutterMessageCodec & NSObjectProtocol { FlutterStandardMessageCodec.sharedInstance() }
}

final class ARPreviewView: NSObject, FlutterPlatformView {
  private let arView: ARSCNView
  init(frame: CGRect, session: ARSession) {
    arView = ARSCNView(frame: frame)
    arView.session = session
    arView.automaticallyUpdatesLighting = false
    arView.debugOptions = [.showFeaturePoints]
    super.init()
  }
  func view() -> UIView { arView }
}

enum CaptureError: LocalizedError {
  case noDepth
  var errorDescription: String? {
    "This device has no LiDAR scene depth (iPhone/iPad Pro with LiDAR required)."
  }
}

/// Owns the ARSession and converts ARFrames with scene depth into SFKF
/// keyframes (see lib/core/keyframe.dart).
final class ARCaptureSession: NSObject, ARSessionDelegate {
  let session = ARSession()
  var onKeyframe: ((Data) -> Void)?
  var onStatus: (([String: Any]) -> Void)?
  var capturing = false

  private let queue = DispatchQueue(label: "scanforge.capture", qos: .userInitiated)
  private var minTrans: Float = 0.05
  private var minRot: Float = 5
  private var minInterval: Double = 0.2
  private var lastPose: simd_float4x4?
  private var lastKfTime: TimeInterval = 0
  private var prevPose: simd_float4x4?
  private var prevTime: TimeInterval = 0
  private var frameCount = 0
  private var keyframeId: UInt32 = 0
  private var fps: Double = 0

  override init() {
    super.init()
    session.delegate = self
    session.delegateQueue = queue
  }

  func capabilities() -> [String: Any] {
    var lidar = false
    if #available(iOS 14.0, *) {
      lidar = ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
    }
    return [
      "lidar": lidar,
      "depth": lidar,
      "reason": lidar ? "" : "This device has no LiDAR sensor; scene depth is required for accurate scanning.",
    ]
  }

  func start(minTrans: Float, minRotDeg: Float, maxHz: Double) throws {
    guard #available(iOS 14.0, *), ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) else {
      throw CaptureError.noDepth
    }
    self.minTrans = minTrans
    self.minRot = minRotDeg
    self.minInterval = 1.0 / min(max(maxHz, 0.5), 15)
    let config = ARWorldTrackingConfiguration()
    // Raw (not temporally smoothed) depth: smoothing biases edges, and the
    // Dart side fuses many frames anyway.
    config.frameSemantics = [.sceneDepth]
    config.worldAlignment = .gravity
    config.isAutoFocusEnabled = true
    session.run(config, options: [.resetTracking, .removeExistingAnchors])
    lastPose = nil
    capturing = true
  }

  func stop() {
    capturing = false
    session.pause()
  }

  // MARK: ARSessionDelegate

  func session(_ session: ARSession, didUpdate frame: ARFrame) {
    let cam = frame.camera
    let t = frame.timestamp
    var angVel: Float = 0
    if let p = prevPose, t > prevTime { angVel = rotationDeg(p, cam.transform) / Float(t - prevTime) }
    if prevTime > 0, t > prevTime { fps = fps * 0.9 + 0.1 / (t - prevTime) }
    prevPose = cam.transform
    prevTime = t

    var trackingCode = 0
    var reason = ""
    switch cam.trackingState {
    case .normal: trackingCode = 2
    case .notAvailable: trackingCode = 0
    case .limited(let r):
      trackingCode = 1
      switch r {
      case .excessiveMotion: reason = "moving too fast"
      case .insufficientFeatures: reason = "point at textured surfaces"
      case .initializing: reason = "initializing"
      case .relocalizing: reason = "relocalizing"
      @unknown default: reason = "limited"
      }
    }
    let hint: String
    if trackingCode != 2 {
      hint = reason.isEmpty ? "Move slowly to start tracking" : "Tracking limited: \(reason)"
    } else if angVel > 90 {
      hint = "Slow down — moving too fast blurs depth"
    } else {
      hint = "Scanning — sweep slowly, overlap each pass"
    }
    frameCount += 1
    if frameCount % 6 == 0 {
      let map: [String: Any] = ["tracking": trackingCode, "reason": reason, "fps": fps, "hint": hint]
      DispatchQueue.main.async { [weak self] in self?.onStatus?(map) }
    }

    guard capturing, trackingCode == 2, angVel <= 90, t - lastKfTime >= minInterval else { return }
    if let lp = lastPose {
      let d = cam.transform.columns.3 - lp.columns.3
      let moved = sqrt(d.x * d.x + d.y * d.y + d.z * d.z)
      if moved < minTrans && rotationDeg(lp, cam.transform) < minRot { return }
    }
    guard #available(iOS 14.0, *), let depthData = frame.sceneDepth else { return }
    guard let data = encode(frame: frame, depth: depthData) else { return }
    lastPose = cam.transform
    lastKfTime = t
    DispatchQueue.main.async { [weak self] in self?.onKeyframe?(data) }
  }

  @available(iOS 14.0, *)
  private func encode(frame: ARFrame, depth: ARDepthData) -> Data? {
    let depthMap = depth.depthMap
    CVPixelBufferLockBaseAddress(depthMap, .readOnly)
    defer { CVPixelBufferUnlockBaseAddress(depthMap, .readOnly) }
    let w = CVPixelBufferGetWidth(depthMap), h = CVPixelBufferGetHeight(depthMap)
    let n = w * h
    guard let dBase = CVPixelBufferGetBaseAddress(depthMap) else { return nil }
    let dStride = CVPixelBufferGetBytesPerRow(depthMap)

    var out = Data(count: 128 + n * 8)
    let image = frame.capturedImage
    CVPixelBufferLockBaseAddress(image, .readOnly)
    defer { CVPixelBufferUnlockBaseAddress(image, .readOnly) }
    let iw = CVPixelBufferGetWidthOfPlane(image, 0), ih = CVPixelBufferGetHeightOfPlane(image, 0)
    guard let yBase = CVPixelBufferGetBaseAddressOfPlane(image, 0),
          let cBase = CVPixelBufferGetBaseAddressOfPlane(image, 1) else { return nil }
    let yStride = CVPixelBufferGetBytesPerRowOfPlane(image, 0)
    let cStride = CVPixelBufferGetBytesPerRowOfPlane(image, 1)

    var confBase: UnsafeMutableRawPointer?
    var confStride = 0
    if let cm = depth.confidenceMap {
      CVPixelBufferLockBaseAddress(cm, .readOnly)
      confBase = CVPixelBufferGetBaseAddress(cm)
      confStride = CVPixelBufferGetBytesPerRow(cm)
    }
    defer { if let cm = depth.confidenceMap { CVPixelBufferUnlockBaseAddress(cm, .readOnly) } }

    // Intrinsics are given for capturedImage; scale to depth resolution.
    let k = frame.camera.intrinsics
    let res = frame.camera.imageResolution
    let sx = Float(w) / Float(res.width), sy = Float(h) / Float(res.height)
    let intr: [Float] = [k[0][0] * sx, k[1][1] * sy, k[2][0] * sx, k[2][1] * sy]
    let m = frame.camera.transform
    let pose: [Float] = [
      m.columns.0.x, m.columns.0.y, m.columns.0.z, m.columns.0.w,
      m.columns.1.x, m.columns.1.y, m.columns.1.z, m.columns.1.w,
      m.columns.2.x, m.columns.2.y, m.columns.2.z, m.columns.2.w,
      m.columns.3.x, m.columns.3.y, m.columns.3.z, m.columns.3.w,
    ]
    keyframeId += 1
    let id = keyframeId
    let ts = frame.timestamp

    out.withUnsafeMutableBytes { (raw: UnsafeMutableRawBufferPointer) in
      let p = raw.baseAddress!
      func put<T>(_ v: T, _ off: Int) { var x = v; memcpy(p + off, &x, MemoryLayout<T>.size) }
      put(UInt32(0x464B_4653).littleEndian, 0)
      put(UInt16(1).littleEndian, 4)
      put(UInt16(1).littleEndian, 6) // flags: lidar
      put(id.littleEndian, 8)
      put(ts, 12)
      put(UInt16(w).littleEndian, 20)
      put(UInt16(h).littleEndian, 22)
      for i in 0..<4 { put(intr[i], 24 + i * 4) }
      for i in 0..<16 { put(pose[i], 40 + i * 4) }
      p.storeBytes(of: UInt8(2), toByteOffset: 104, as: UInt8.self) // tracking normal
      p.storeBytes(of: UInt8(2), toByteOffset: 105, as: UInt8.self) // confMax (ARConfidenceLevel.high)
      p.storeBytes(of: UInt8(0), toByteOffset: 108, as: UInt8.self) // SensorKind.lidar
      let depthOut = p + 128
      let confOut = p + 128 + n * 4
      let rgbOut = p + 128 + n * 5
      for y in 0..<h {
        let dRow = (dBase + y * dStride).assumingMemoryBound(to: Float32.self)
        for x in 0..<w {
          let i = y * w + x
          let d = dRow[x]
          var dv: Float32 = d.isFinite && d > 0 ? d : 0
          memcpy(depthOut + i * 4, &dv, 4)
          let c: UInt8 = confBase.map { ($0 + y * confStride).load(fromByteOffset: x, as: UInt8.self) } ?? 2
          confOut.storeBytes(of: c, toByteOffset: i, as: UInt8.self)
          // Sample colour at the matching capturedImage pixel (BT.601 full range).
          let ix = min(iw - 1, Int((Float(x) + 0.5) * Float(iw) / Float(w)))
          let iy = min(ih - 1, Int((Float(y) + 0.5) * Float(ih) / Float(h)))
          let Y = Float(yBase.load(fromByteOffset: iy * yStride + ix, as: UInt8.self))
          let cOff = (iy / 2) * cStride + (ix / 2) * 2
          let cb = Float(cBase.load(fromByteOffset: cOff, as: UInt8.self)) - 128
          let cr = Float(cBase.load(fromByteOffset: cOff + 1, as: UInt8.self)) - 128
          rgbOut.storeBytes(of: clamp8(Y + 1.402 * cr), toByteOffset: i * 3, as: UInt8.self)
          rgbOut.storeBytes(of: clamp8(Y - 0.344136 * cb - 0.714136 * cr), toByteOffset: i * 3 + 1, as: UInt8.self)
          rgbOut.storeBytes(of: clamp8(Y + 1.772 * cb), toByteOffset: i * 3 + 2, as: UInt8.self)
        }
      }
    }
    return out
  }

  private func clamp8(_ v: Float) -> UInt8 { UInt8(max(0, min(255, v.rounded()))) }

  private func rotationDeg(_ a: simd_float4x4, _ b: simd_float4x4) -> Float {
    let ra = simd_float3x3(simd_make_float3(a.columns.0), simd_make_float3(a.columns.1), simd_make_float3(a.columns.2))
    let rb = simd_float3x3(simd_make_float3(b.columns.0), simd_make_float3(b.columns.1), simd_make_float3(b.columns.2))
    let r = ra.transpose * rb
    let tr = r[0][0] + r[1][1] + r[2][2]
    return acos(max(-1, min(1, (tr - 1) / 2))) * 180 / .pi
  }
}
