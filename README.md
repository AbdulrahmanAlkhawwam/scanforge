# ScanForge

Flutter app that scans rooms and objects with a phone's depth sensor and exports:

| Output | Format | Opens in |
|---|---|---|
| Point cloud | PLY (binary/ASCII), XYZ, PTS | CloudCompare, Autodesk ReCap, MeshLab, 3ds Max |
| Coloured mesh | OBJ + MTL + PNG texture atlas, PLY mesh, binary STL | 3ds Max, Blender, SketchUp, slicers |
| CAD drawing | DXF R12 (AC1009): 3DFACE mesh, POINT cloud, floor-plan LINEs, dimension LINE+TEXT, layered | AutoCAD, BricsCAD, LibreCAD |

Every export includes a `*_README.txt` quality report listing each dimension as **value ± 95% interval**.

## Accuracy: what it does and doesn't promise

No phone scanner measures with zero error. Typical phone LiDAR is accurate to about ±1 cm over a few meters. ScanForge doesn't claim perfection. It does three things instead:

1. It removes as much error as possible:
   - Confidence, range, flying-pixel and grazing-angle filters.
   - Inverse-variance fusion of many frames.
   - Statistical outlier removal.
   - Least-squares plane fitting.
   - Gravity and wall alignment.
2. It measures between fitted planes where possible ("Snap to planes"). Wall-to-wall distance then averages thousands of points instead of relying on two noisy ones.
3. It reports the remaining uncertainty for every length. The noise model is σ(z) = a + b·z², plus a scale/drift term. Calibrating against a tape-measured reference (ruler icon) replaces the default scale uncertainty with a measured one. Several references are averaged.

On the synthetic test room (4.000 × 3.000 × 2.600 m, realistic sensor noise), the full pipeline measures **3.9998 m and 2.9998 m**.

## Architecture

```
native capture (ARKit LiDAR sceneDepth / ARCore Raw Depth)
   └─ SFKF binary keyframe: depth f32 + confidence + RGB + intrinsics + pose
        └─ EventChannel → background isolate (ScanEngine)
             ├─ unproject + filter            lib/geometry/unproject.dart
             ├─ voxel fusion (points)         lib/geometry/voxel_fusion.dart
             └─ TSDF voxel hashing (surface)  lib/geometry/tsdf.dart
        Finish → outliers → RANSAC planes → alignment → surface-nets mesh → floor plan
             └─ viewer / measure / calibrate / export (isolate)
```

- `lib/core`: data types and the keyframe codec. This is the channel protocol; it must match `KeyframeEncoder.kt` and `AppDelegate.swift`.
- `lib/geometry`: all math, in pure Dart and unit-tested.
- `lib/export`: PLY, XYZ, PTS, OBJ, STL, DXF and PNG writers, the texture atlas, and the export service.
- `lib/capture`: the native channel client and the synthetic demo source (ray-cast room).
- `lib/ui`: home, scan, viewer (3D orbit, tap-to-measure, plan view), calibration and export screens.
- `android/.../ArCoreController.kt`: ARCore session, GL camera preview, keyframe gating and depth/colour extraction.
- `ios/Runner/AppDelegate.swift`: the ARKit plugin (ScanForgePlugin, ARCaptureSession, ARSCNView preview).

## Device requirements

- iOS: iPhone or iPad Pro with LiDAR, iOS 15+.
- Android: an ARCore device with Depth API support, minSdk 24. The ARCore install is requested automatically.
- Any device: **Demo mode** runs the whole pipeline on a synthetic room.

## Build and test

```bash
flutter pub get
flutter test            # 90 tests: math, exporters, TSDF, pipeline accuracy, widgets
flutter build apk       # Android
flutter build ios       # needs macOS + Xcode
```

## Status

- Verified here (Linux): the Dart code analyzes clean; all tests pass; the Android debug APK builds (Kotlin compiles).
- Not yet verified:
  - The Swift code has not been compiled, because there is no Xcode on Linux.
  - Neither native path has been run on a physical device.
- Do this first on real hardware: scan a room, tape-measure two walls, calibrate with one and check the other.
