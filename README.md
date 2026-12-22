<div align="center">

# ScanForge

**Turn a phone's depth sensor into a 3D scanner, with measurements that state their own uncertainty.**

Scan a room or an object, measure it, and export to AutoCAD, 3ds Max, Blender or CloudCompare.

![Flutter](https://img.shields.io/badge/Flutter-02569B?logo=flutter&logoColor=white)
![Dart](https://img.shields.io/badge/Dart-0175C2?logo=dart&logoColor=white)
![Android](https://img.shields.io/badge/Android-ARCore-3DDC84?logo=android&logoColor=white)
![iOS](https://img.shields.io/badge/iOS-ARKit%20(experimental)-lightgrey?logo=apple)

<img src="docs/screenshots/point_cloud.png" width="30%" alt="Coloured point cloud of a room with its width, length and height">
<img src="docs/screenshots/mesh.png" width="30%" alt="3D mesh of the room, cut open to show the inside, with a two-point measurement">
<img src="docs/screenshots/floor_plan.png" width="30%" alt="Floor plan with wall-to-wall dimensions">

</div>

## Features

- **Live scanning:** depth frames are fused into a point cloud and a surface while you move.
- **Automatic sizes:** width, length and height come straight from the points. Objects are measured along their own direction, so no walls are needed.
- **Tap to measure:** pick two points; with *Snap to planes*, distances use the fitted surfaces instead of single noisy points.
- **Floor plan:** walls are detected and drawn from above with their dimensions.
- **Adjust shape:** crop away the floor, walls or stray points. Sizes and exports follow the crop.
- **Calibration:** enter a tape-measured length to correct the scale.
- **Demo mode:** run the whole pipeline on a synthetic room, with no depth sensor.

All processing happens on the device.

## Screenshots

| Scans | New scan | Adjust shape | Export |
|:---:|:---:|:---:|:---:|
| <img src="docs/screenshots/home.png" width="200" alt="List of saved scans"> | <img src="docs/screenshots/new_scan.png" width="200" alt="Choosing room or object mode"> | <img src="docs/screenshots/crop.png" width="200" alt="Crop sliders for the three axes"> | <img src="docs/screenshots/export.png" width="200" alt="Export format list"> |

These are the app's own screens showing the built-in synthetic demo room. To regenerate them, run `flutter test tool/screenshots_test.dart`.

## Export formats

| Output | Formats | Opens in |
|---|---|---|
| Point cloud | PLY (binary or ASCII), XYZ, PTS | CloudCompare, Autodesk ReCap, MeshLab |
| Mesh | OBJ + MTL + PNG texture, STL | 3ds Max, Blender, SketchUp, 3D-printing slicers |
| CAD drawing | DXF R12 with separate layers for mesh, points, floor plan and dimensions | AutoCAD, BricsCAD, LibreCAD |

Each export includes a quality report that lists every dimension with its 95% interval.

## Accuracy

No phone scanner measures without error. ScanForge reduces the error where it can and reports what remains as a ± value.

Results on the synthetic test room (4.000 × 3.000 m), with simulated sensor noise:

| Simulated sensor | Long side | Short side | Largest error |
|---|---:|---:|---:|
| LiDAR | 3.999 m | 2.999 m | 1 mm |
| ARCore, dense depth | 3.976 m | 2.984 m | 24 mm |
| ARCore, sparse depth | 3.979 m | 2.984 m | 21 mm |

> [!IMPORTANT]
> These are simulation results. Accuracy on real scans has not yet been checked against a tape measure. Calibrate with a known length, and check critical dimensions by hand.

## Getting started

You need the [Flutter SDK](https://docs.flutter.dev/get-started/install) with Dart 3.13.7 or later.

```bash
git clone https://github.com/AbdulrahmanAlkhawwam/scanforge.git
cd scanforge
flutter pub get
flutter run --release
```

| Platform | Requirements | Status |
|---|---|---|
| Android | Android 7.0 (API 24) or later, and an [ARCore device with Depth API support](https://developers.google.com/ar/devices) | Runs on a physical phone |
| iOS | iOS 15 or later, and an iPhone or iPad with LiDAR | Experimental: the native code has not been compiled yet |

### Scanning tips

1. Choose **Room / building** or **Object**.
2. Move slowly and keep the target in range: up to about 4 m for rooms, 1.5 m for objects.
3. For a room, cover the walls, floor and ceiling. For an object, circle it at 30–60 cm.
4. Tap **Finish**, then calibrate with one length you have measured by hand.

## How it works

```mermaid
flowchart TD
    A["Camera and depth<br/>ARCore / ARKit"] --> B["Filter unreliable depth"]
    B --> C["Point fusion"]
    B --> D["Surface fusion (TSDF)"]
    C --> E["Remove stray points"]
    E --> F["Find floor, walls and ceiling"]
    F --> G["Align to gravity and walls"]
    G --> H["Sizes and floor plan"]
    D --> I["3D mesh"]
    G --> I
    H --> J["View, measure, export"]
    I --> J
```

Fusion and reconstruction are written in pure Dart and run in a background isolate. Only camera capture and the live preview are native.

| Path | Contents |
|---|---|
| `lib/capture` | Native capture client and the synthetic demo source |
| `lib/core` | Data types and the keyframe format shared with native code |
| `lib/geometry` | Fusion, plane detection, meshing, measurement, calibration |
| `lib/pipeline` | Scan engine and its background worker |
| `lib/export` | File writers and texture atlas |
| `lib/storage` | Saved scans |
| `lib/ui` | Home, scan and viewer screens |
| `android`, `ios` | ARCore (Kotlin) and ARKit (Swift) capture |

The keyframe format is defined in three places that must stay in step: `lib/core/keyframe.dart`, `KeyframeEncoder.kt` and `AppDelegate.swift`.

## Development

```bash
flutter analyze
flutter test
flutter build apk --release
```

The tests cover the geometry, file formats, pipeline accuracy and main screens.

## License

Released under the [MIT License](LICENSE).
