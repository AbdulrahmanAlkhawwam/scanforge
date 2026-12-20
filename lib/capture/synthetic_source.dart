import 'dart:math' as math;
import 'dart:typed_data';

import '../core/keyframe.dart';
import '../geometry/noise_model.dart';

/// Ground-truth room used for demo mode and accuracy tests.
class SyntheticRoom {
  const SyntheticRoom({
    this.minX = -2.0,
    this.maxX = 2.0,
    this.height = 2.6,
    this.minZ = -1.5,
    this.maxZ = 1.5,
    this.table = const [-0.5, 0.0, -0.3, 0.5, 0.75, 0.3],
  });
  final double minX, maxX, height, minZ, maxZ;
  final List<double> table; // minX,minY,minZ,maxX,maxY,maxZ

  double get width => maxX - minX;
  double get depth => maxZ - minZ;
}

enum ArcoreEmulation { none, denseAutomatic, sparseRaw }

/// Renders noisy depth+color keyframes of [SyntheticRoom] by ray casting,
/// using the same camera conventions and noise model as real devices.
class SyntheticRenderer {
  SyntheticRenderer({
    this.room = const SyntheticRoom(),
    this.width = 256,
    this.height = 192,
    int seed = 1,
    this.arcore = ArcoreEmulation.none,
  }) : _rnd = math.Random(seed);

  /// Emulates what ARCore delivers on phones without a ToF sensor.
  final ArcoreEmulation arcore;

  final SyntheticRoom room;
  final int width, height;
  final math.Random _rnd;
  late final List<bool> _holeMask = () {
    final r = math.Random(99);
    return List<bool>.generate(1009, (_) => r.nextDouble() < 0.45);
  }();
  late final Intrinsics k = Intrinsics(
    width * 0.82,
    width * 0.82,
    width / 2,
    height / 2,
  );
  late final NoiseModel noise = NoiseModel.forSensor(
    arcore == ArcoreEmulation.none ? SensorKind.synthetic : SensorKind.tof,
  );

  double _gauss() {
    final u1 = math.max(1e-12, _rnd.nextDouble()), u2 = _rnd.nextDouble();
    return math.sqrt(-2 * math.log(u1)) * math.cos(2 * math.pi * u2);
  }

  /// Camera-to-world pose (column-major) at [pos] with yaw/pitch (radians).
  static Float64List pose(
    double x,
    double y,
    double z,
    double yaw,
    double pitch,
  ) {
    final cy = math.cos(yaw),
        sy = math.sin(yaw),
        cp = math.cos(pitch),
        sp = math.sin(pitch);
    // R = Ry(yaw) * Rx(pitch), stored column-major.
    return Float64List.fromList([
      cy, 0, -sy, 0, //
      sy * sp, cp, cy * sp, 0, //
      sy * cp, -sp, cy * cp, 0, //
      x, y, z, 1,
    ]);
  }

  /// Standard capture trajectory: orbit around the room centre at eye height
  /// looking outward, with level, down- and up-tilted passes.
  List<Float64List> trajectory({int yawSteps = 24}) {
    final out = <Float64List>[];
    for (final pitch in [-0.6, -0.15, 0.45]) {
      for (var i = 0; i < yawSteps; i++) {
        final yaw = 2 * math.pi * i / yawSteps;
        out.add(
          pose(0.9 * math.sin(yaw), 1.4, 0.9 * math.cos(yaw), yaw, pitch),
        );
      }
    }
    return out;
  }

  Keyframe render(int id, Float64List m, {bool noisy = true}) {
    final n = width * height;
    final depth = Float32List(n), conf = Uint8List(n), rgb = Uint8List(n * 3);
    final ox = m[12], oy = m[13], oz = m[14];
    for (var v = 0; v < height; v++) {
      for (var u = 0; u < width; u++) {
        final dcx = (u - k.cx) / k.fx, dcy = -(v - k.cy) / k.fy;
        // world ray direction for camera vector (dcx, dcy, -1)
        final dx = m[0] * dcx + m[4] * dcy - m[8];
        final dy = m[1] * dcx + m[5] * dcy - m[9];
        final dz = m[2] * dcx + m[6] * dcy - m[10];
        final hit = _cast(ox, oy, oz, dx, dy, dz);
        if (hit == null) continue;
        final (t, surf, nx, ny, nz) = hit;
        final i = v * width + u;
        final px = ox + dx * t, py = oy + dy * t, pz = oz + dz * t;
        final dl = math.sqrt(dx * dx + dy * dy + dz * dz);
        final cosI = ((nx * dx + ny * dy + nz * dz) / dl).abs();
        depth[i] = noisy ? (t + _gauss() * noise.sigmaZ(t)) : t;
        conf[i] = cosI > 0.5 ? 2 : 1;
        if (arcore != ArcoreEmulation.none) {
          // Blotchy holes (8x8 blocks) like depth-from-motion.
          final hole =
              _holeMask[((v ~/ 8) * 97 + (u ~/ 8) * 31 + id * 13) %
                  _holeMask.length];
          if (arcore == ArcoreEmulation.sparseRaw) {
            if (hole) {
              depth[i] = 0;
              conf[i] = 0;
            } else {
              conf[i] =
                  20 + _rnd.nextInt(236); // raw confidence, mostly mid/low
            }
          } else {
            // Dense AUTOMATIC depth: interpolated pixels get the Kotlin
            // default (90), raw-backed pixels their raw confidence.
            conf[i] = hole ? 90 : 90 + _rnd.nextInt(166);
          }
        }
        final c = _color(surf, px, py, pz);
        final shade = 0.75 + 0.25 * cosI;
        rgb[i * 3] = (c[0] * shade).round().clamp(0, 255);
        rgb[i * 3 + 1] = (c[1] * shade).round().clamp(0, 255);
        rgb[i * 3 + 2] = (c[2] * shade).round().clamp(0, 255);
      }
    }
    return Keyframe(
      id: id,
      timestamp: id / 5.0,
      width: width,
      height: height,
      intrinsics: k,
      camToWorld: m,
      depth: depth,
      confidence: conf,
      rgb: rgb,
      confMax: arcore == ArcoreEmulation.none ? 2 : 255,
      sensor: arcore == ArcoreEmulation.none
          ? SensorKind.synthetic
          : SensorKind.tof,
    );
  }

  /// Returns (t, surfaceId, normal) of the nearest hit; t is the camera-z
  /// depth because the ray direction has unit -Z component in camera space.
  (double, int, double, double, double)? _cast(
    double ox,
    double oy,
    double oz,
    double dx,
    double dy,
    double dz,
  ) {
    final r = room;
    var best = double.infinity;
    var surf = -1;
    var nx = 0.0, ny = 0.0, nz = 0.0;
    void consider(double t, int s, double ax, double ay, double az) {
      if (t > 1e-6 && t < best) {
        best = t;
        surf = s;
        nx = ax;
        ny = ay;
        nz = az;
      }
    }

    // Room interior (exit faces).
    if (dx > 0) consider((r.maxX - ox) / dx, 1, -1, 0, 0);
    if (dx < 0) consider((r.minX - ox) / dx, 2, 1, 0, 0);
    if (dy > 0) consider((r.height - oy) / dy, 3, 0, -1, 0);
    if (dy < 0) consider((0 - oy) / dy, 4, 0, 1, 0);
    if (dz > 0) consider((r.maxZ - oz) / dz, 5, 0, 0, -1);
    if (dz < 0) consider((r.minZ - oz) / dz, 6, 0, 0, 1);
    // Table (entry face, slab method).
    final b = r.table;
    var tmin = -double.infinity, tmax = double.infinity;
    var axis = 0;
    final o = [ox, oy, oz], d = [dx, dy, dz];
    for (var a = 0; a < 3; a++) {
      if (d[a].abs() < 1e-12) {
        if (o[a] < b[a] || o[a] > b[a + 3]) {
          return surf < 0 ? null : (best, surf, nx, ny, nz);
        }
        continue;
      }
      var t1 = (b[a] - o[a]) / d[a], t2 = (b[a + 3] - o[a]) / d[a];
      if (t1 > t2) {
        final tmp = t1;
        t1 = t2;
        t2 = tmp;
      }
      if (t1 > tmin) {
        tmin = t1;
        axis = a;
      }
      if (t2 < tmax) tmax = t2;
    }
    if (tmin <= tmax && tmin > 0) {
      final s = d[axis] > 0 ? -1.0 : 1.0;
      consider(
        tmin,
        7,
        axis == 0 ? s : 0,
        axis == 1 ? s : 0,
        axis == 2 ? s : 0,
      );
    }
    return surf < 0 ? null : (best, surf, nx, ny, nz);
  }

  List<int> _color(int surf, double x, double y, double z) {
    switch (surf) {
      case 4: // wooden floor planks
        final plank = ((x + 10) / 0.18).floor();
        final grain = 0.85 + 0.15 * math.sin(z * 40 + plank * 1.7);
        final tone = plank.isEven ? 1.0 : 0.88;
        return [
          (176 * grain * tone).round(),
          (124 * grain * tone).round(),
          (78 * grain * tone).round(),
        ];
      case 3:
        return [240, 240, 236];
      case 7: // table: dark red lacquer
        return [150, 40, 36];
      case 1:
      case 2:
        final stripe = ((y * 10).floor().isEven) ? 1.0 : 0.95;
        return [
          (196 * stripe).round(),
          (214 * stripe).round(),
          (232 * stripe).round(),
        ];
      default:
        final art = (x.abs() < 0.4 && y > 1.2 && y < 1.8)
            ? [40, 90, 150]
            : [230, 220, 196];
        return art;
    }
  }
}
