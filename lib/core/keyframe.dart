import 'dart:typed_data';

import 'geometry.dart';

enum SensorKind { lidar, tof, synthetic }

class Intrinsics {
  const Intrinsics(this.fx, this.fy, this.cx, this.cy);
  final double fx, fy, cx, cy;
}

/// One depth keyframe from the AR session. Depth/conf/rgb are row-major
/// w*h grids aligned to the depth sensor. [camToWorld] is a column-major
/// 4x4 (ARKit/ARCore convention: camera looks down -Z, +Y up, meters).
class Keyframe {
  Keyframe({
    required this.id,
    required this.timestamp,
    required this.width,
    required this.height,
    required this.intrinsics,
    required this.camToWorld,
    required this.depth,
    required this.confidence,
    required this.rgb,
    required this.confMax,
    required this.sensor,
    this.tracking = 2,
  }) : assert(depth.length == width * height),
       assert(confidence.length == width * height),
       assert(rgb.length == width * height * 3),
       assert(camToWorld.length == 16);

  final int id;
  final double timestamp;
  final int width, height;
  final Intrinsics intrinsics;
  final Float64List camToWorld;
  final Float32List depth; // meters, 0 = invalid
  final Uint8List confidence;
  final Uint8List rgb;
  final int confMax; // 2 on ARKit, 255 on ARCore
  final SensorKind sensor;
  final int tracking; // 0 not available, 1 limited, 2 normal

  Vec3 get origin => Vec3(camToWorld[12], camToWorld[13], camToWorld[14]);

  /// Transforms a camera-space point to world space.
  Vec3 toWorld(double x, double y, double z) {
    final m = camToWorld;
    return Vec3(
      m[0] * x + m[4] * y + m[8] * z + m[12],
      m[1] * x + m[5] * y + m[9] * z + m[13],
      m[2] * x + m[6] * y + m[10] * z + m[14],
    );
  }
}

/// Binary protocol shared with the native capture code (little endian).
/// 128-byte header followed by f32 depth[w*h], u8 conf[w*h], u8 rgb[3*w*h].
class KeyframeCodec {
  static const int magic = 0x464B4653; // 'SFKF' little-endian
  static const int version = 1;
  static const int headerSize = 128;

  static Uint8List encode(Keyframe k) {
    final n = k.width * k.height;
    final out = Uint8List(headerSize + n * 4 + n + n * 3);
    final bd = ByteData.sublistView(out);
    bd.setUint32(0, magic, Endian.little);
    bd.setUint16(4, version, Endian.little);
    bd.setUint16(6, k.sensor == SensorKind.lidar ? 1 : 0, Endian.little);
    bd.setUint32(8, k.id, Endian.little);
    bd.setFloat64(12, k.timestamp, Endian.little);
    bd.setUint16(20, k.width, Endian.little);
    bd.setUint16(22, k.height, Endian.little);
    final ki = k.intrinsics;
    bd.setFloat32(24, ki.fx, Endian.little);
    bd.setFloat32(28, ki.fy, Endian.little);
    bd.setFloat32(32, ki.cx, Endian.little);
    bd.setFloat32(36, ki.cy, Endian.little);
    for (var i = 0; i < 16; i++) {
      bd.setFloat32(40 + i * 4, k.camToWorld[i], Endian.little);
    }
    out[104] = k.tracking;
    out[105] = k.confMax;
    out[108] = k.sensor.index;
    var o = headerSize;
    for (var i = 0; i < n; i++) {
      bd.setFloat32(o, k.depth[i], Endian.little);
      o += 4;
    }
    out.setRange(o, o + n, k.confidence);
    o += n;
    out.setRange(o, o + n * 3, k.rgb);
    return out;
  }

  static Keyframe decode(Uint8List bytes) {
    if (bytes.length < headerSize) {
      throw const FormatException('Keyframe too short');
    }
    final bd = ByteData.sublistView(bytes);
    if (bd.getUint32(0, Endian.little) != magic) {
      throw const FormatException('Bad keyframe magic');
    }
    final ver = bd.getUint16(4, Endian.little);
    if (ver != version) {
      throw FormatException('Unsupported keyframe version $ver');
    }
    final w = bd.getUint16(20, Endian.little),
        h = bd.getUint16(22, Endian.little);
    final n = w * h;
    if (n == 0 || bytes.length != headerSize + n * 8) {
      throw FormatException(
        'Keyframe length ${bytes.length} != ${headerSize + n * 8}',
      );
    }
    final pose = Float64List(16);
    for (var i = 0; i < 16; i++) {
      pose[i] = bd.getFloat32(40 + i * 4, Endian.little);
    }
    final depth = Float32List(n);
    var o = headerSize;
    for (var i = 0; i < n; i++) {
      final d = bd.getFloat32(o, Endian.little);
      depth[i] = d.isFinite ? d : 0;
      o += 4;
    }
    final sensorIdx = bytes[108];
    return Keyframe(
      id: bd.getUint32(8, Endian.little),
      timestamp: bd.getFloat64(12, Endian.little),
      width: w,
      height: h,
      intrinsics: Intrinsics(
        bd.getFloat32(24, Endian.little),
        bd.getFloat32(28, Endian.little),
        bd.getFloat32(32, Endian.little),
        bd.getFloat32(36, Endian.little),
      ),
      camToWorld: pose,
      depth: depth,
      confidence: Uint8List.fromList(bytes.sublist(o, o + n)),
      rgb: Uint8List.fromList(bytes.sublist(o + n, o + n * 4)),
      confMax: bytes[105] == 0 ? 2 : bytes[105],
      sensor: sensorIdx < SensorKind.values.length
          ? SensorKind.values[sensorIdx]
          : SensorKind.tof,
      tracking: bytes[104],
    );
  }
}
