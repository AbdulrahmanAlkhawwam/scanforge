import 'dart:math' as math;
import 'dart:typed_data';

import '../core/geometry.dart';
import 'calibration.dart';
import 'linalg.dart';
import 'measure.dart';
import 'ransac_plane.dart';

/// Axis-aligned crop box in the aligned scan frame (floor y=0, Y up).
class CropBox {
  const CropBox(this.min, this.max);
  final Vec3 min, max;

  bool contains(double x, double y, double z) =>
      x >= min.x &&
      x <= max.x &&
      y >= min.y &&
      y <= max.y &&
      z >= min.z &&
      z <= max.z;

  Map<String, Object> toJson() => {
    'min': [min.x, min.y, min.z],
    'max': [max.x, max.y, max.z],
  };

  static CropBox fromJson(Map<String, dynamic> j) {
    Vec3 v(List l) => Vec3(
      (l[0] as num).toDouble(),
      (l[1] as num).toDouble(),
      (l[2] as num).toDouble(),
    );
    return CropBox(v(j['min'] as List), v(j['max'] as List));
  }
}

PointCloud cropCloud(PointCloud c, CropBox box) {
  final out = PointCloud(capacity: c.length + 1);
  final col = c.colors;
  for (var i = 0; i < c.length; i++) {
    final x = c.x(i), y = c.y(i), z = c.z(i);
    if (!box.contains(x, y, z)) continue;
    out.add(x, y, z, col[i * 3], col[i * 3 + 1], col[i * 3 + 2], c.sigma(i));
  }
  return out;
}

/// Keeps triangles whose three vertices are inside [box] (vertices are
/// shared, so only the index list changes).
TriMesh cropMesh(TriMesh m, CropBox box) {
  final v = m.vertices;
  bool inside(int i) => box.contains(v[i * 3], v[i * 3 + 1], v[i * 3 + 2]);
  final keep = <int>[];
  final idx = m.indices;
  for (var t = 0; t + 2 < idx.length; t += 3) {
    if (inside(idx[t]) && inside(idx[t + 1]) && inside(idx[t + 2])) {
      keep
        ..add(idx[t])
        ..add(idx[t + 1])
        ..add(idx[t + 2]);
    }
  }
  return TriMesh(v, m.colors, Uint32List.fromList(keep));
}

/// Result of [measureExtents]: the sizes plus the object's orientation.
class Extents {
  const Extents(this.sizes, this.yaw, this.footprint);
  static const empty = Extents([], 0, []);

  /// Width (along the object's own X), length (its Z) and height.
  final List<Measurement> sizes;

  /// Rotation about the vertical axis (radians) from the scan's X/Z axes to
  /// the object's own axes. 0 when walls fix the orientation.
  final double yaw;

  /// The four footprint corners (y = 0) in the scan frame, for the plan view.
  final List<Vec3> footprint;
}

/// Width, length and height of whatever was scanned, measured directly from
/// the points; no walls are needed.
///
/// * Orientation: if no walls were found, the object's own axes are found
///   as the rotation whose footprint rectangle has the smallest area (the
///   classic minimum-area bounding box), so a rotated or irregular object
///   is not measured across its diagonal.
/// * Width and length ignore floor points, which would otherwise make the
///   object as big as the scanned patch of floor.
/// * Each edge sits on the surface that forms it: a fitted plane if there
///   is one, else a point 30% in from the outside of the edge band.
/// * Height counts from the floor plane when the object stands on it.
Extents measureExtents(
  PointCloud c,
  Calibration cal, {
  required double defaultRelative,
  List<Plane> planes = const [],
  double systematicFloor = 0,
  double trim = 0.002,
}) {
  if (c.length > 200000) {
    final step = (c.length / 200000).ceil();
    final s = PointCloud(capacity: c.length ~/ step + 1);
    for (var i = 0; i < c.length; i += step) {
      s.add(c.x(i), c.y(i), c.z(i), 0, 0, 0, c.sigma(i));
    }
    c = s;
  }
  if (c.length < 20) return Extents.empty;

  final floor = planes.where((p) => p.kind == PlaneKind.floor).firstOrNull;
  final floorY = floor?.centroid.y;
  // Points that are not floor: everything a few cm above the floor plane.
  PointCloud body = c;
  if (floorY != null) {
    final b = PointCloud(capacity: c.length + 1);
    for (var i = 0; i < c.length; i++) {
      if (c.y(i) > floorY + 0.03) {
        b.add(c.x(i), c.y(i), c.z(i), 0, 0, 0, c.sigma(i));
      }
    }
    if (b.length >= 200) body = b;
  }

  final hasWalls = planes.any((p) => p.kind == PlaneKind.wall);
  final yaw = hasWalls ? 0.0 : footprintYaw(body);
  final rot = RigidTransform.axisAngle(const Vec3(0, 1, 0), -yaw);
  PointCloud turn(PointCloud src) {
    if (yaw == 0) return src;
    final o = PointCloud(capacity: src.length + 1);
    final cs = math.cos(yaw), sn = math.sin(yaw);
    for (var i = 0; i < src.length; i++) {
      final x = src.x(i), z = src.z(i);
      // Same rotation as [rot]: about +Y by -yaw.
      o.add(x * cs - z * sn, src.y(i), x * sn + z * cs, 0, 0, 0, src.sigma(i));
    }
    return o;
  }

  final all = turn(c), bodyR = turn(body);
  final rPlanes = [for (final p in planes) yaw == 0 ? p : p.transformed(rot)];
  final out = <Measurement>[];
  final lo3 = [0.0, 0.0, 0.0], hi3 = [0.0, 0.0, 0.0];
  for (final (axis, label) in [(0, 'Width'), (2, 'Length'), (1, 'Height')]) {
    final m = _axisExtent(
      axis == 1 ? all : bodyR,
      axis,
      rPlanes,
      systematicFloor,
      trim,
      cal,
      defaultRelative,
    );
    if (m == null) continue;
    lo3[axis] = axis == 0
        ? m.a.x
        : axis == 1
        ? m.a.y
        : m.a.z;
    hi3[axis] = axis == 0
        ? m.b.x
        : axis == 1
        ? m.b.y
        : m.b.z;
    out.add(m..label = label);
  }
  final back = RigidTransform.axisAngle(const Vec3(0, 1, 0), yaw);
  final corners = [
    for (final (u, w) in [
      (lo3[0], lo3[2]),
      (hi3[0], lo3[2]),
      (hi3[0], hi3[2]),
      (lo3[0], hi3[2]),
    ])
      back.apply(Vec3(u, 0, w)),
  ];
  return Extents(out, yaw, corners);
}

/// Rotation about Y (radians, in [0, π/2)) that minimises the area of the
/// trimmed footprint rectangle of [c] in the X/Z plane.
double footprintYaw(PointCloud c) {
  // 20k points are plenty to find the orientation.
  final step = math.max(1, c.length ~/ 20000);
  final xs = <double>[], zs = <double>[];
  for (var i = 0; i < c.length; i += step) {
    xs.add(c.x(i));
    zs.add(c.z(i));
  }
  final n = xs.length;
  if (n < 20) return 0;
  final k = math.max(1, (n * 0.01).round());
  final u = Float64List(n), v = Float64List(n);
  double area(double t) {
    final cs = math.cos(t), sn = math.sin(t);
    for (var i = 0; i < n; i++) {
      u[i] = xs[i] * cs - zs[i] * sn;
      v[i] = xs[i] * sn + zs[i] * cs;
    }
    final su = u.toList()..sort(), sv = v.toList()..sort();
    return (su[n - 1 - k] - su[k]) * (sv[n - 1 - k] - sv[k]);
  }

  var best = 0.0, bestA = double.infinity;
  for (var d = 0; d < 90; d += 2) {
    final t = d * math.pi / 180, a = area(t);
    if (a < bestA) {
      bestA = a;
      best = t;
    }
  }
  for (var d = -2.0; d <= 2.0; d += 0.25) {
    final t = best + d * math.pi / 180, a = area(t);
    if (a < bestA) {
      bestA = a;
      best = t;
    }
  }
  // [best] is the yaw that turns scan axes onto the object's axes; any
  // multiple of 90° describes the same rectangle.
  var yaw = best % (math.pi / 2);
  if (yaw < 0) yaw += math.pi / 2;
  return (yaw < 1e-3 || math.pi / 2 - yaw < 1e-3) ? 0 : yaw;
}

Measurement? _axisExtent(
  PointCloud c,
  int axis,
  List<Plane> planes,
  double systematicFloor,
  double trim,
  Calibration cal,
  double defaultRelative,
) {
  final n = c.length;
  if (n < 20) return null;
  double g(int i) => axis == 0
      ? c.x(i)
      : axis == 1
      ? c.y(i)
      : c.z(i);
  final order = List<int>.generate(n, (i) => i)
    ..sort((a, b) => g(a).compareTo(g(b)));
  final k = math.max(1, (n * trim).round());
  final lo = g(order[k]), hi = g(order[n - 1 - k]);
  // Edge σ: median σ of the points in the 1% band at each extreme.
  double edgeSigma(Iterable<int> band) {
    final s = [for (final i in band) c.sigma(i)]..sort();
    return s.isEmpty ? 0.0 : s[s.length ~/ 2];
  }

  final band = math.max(5, n ~/ 100);
  final sLo = edgeSigma(order.sublist(k, math.min(n, k + band)));
  final sHi = edgeSigma(order.sublist(math.max(0, n - 1 - k - band), n - k));

  // Where is the surface that forms each edge? A fitted plane facing along
  // this axis near the extreme is the best answer (walls, floor, ceiling);
  // otherwise the median of the points in the outer band, which sits on
  // the surface rather than on the tail of its noise.
  (double, double) edge(double extreme, double sigma, bool upper) {
    final w = (3 * sigma).clamp(0.015, 0.05);
    Plane? best;
    for (final p in planes) {
      final na = axis == 0
          ? p.normal.x
          : axis == 1
          ? p.normal.y
          : p.normal.z;
      if (na.abs() < 0.98 || p.inliers < 200) continue;
      final pos = axis == 0
          ? p.centroid.x
          : axis == 1
          ? p.centroid.y
          : p.centroid.z;
      // Objects rest on the floor: their height counts from it even when
      // the lowest part (behind/under the object) was never seen.
      final restsOnFloor =
          axis == 1 &&
          !upper &&
          p.kind == PlaneKind.floor &&
          pos <= extreme + 0.08 &&
          extreme - pos < 0.5;
      if (!restsOnFloor && (pos - extreme).abs() > 0.08) continue;
      if (best == null || p.inliers > best.inliers) best = p;
    }
    if (best != null) {
      final pos = axis == 0
          ? best.centroid.x
          : axis == 1
          ? best.centroid.y
          : best.centroid.z;
      return (pos, best.offsetSigma(systematicFloor));
    }
    final vals = <double>[];
    for (var q = 0; q < n; q++) {
      final v = g(order[upper ? n - 1 - q : q]);
      if ((v - extreme).abs() > w) {
        if ((upper && v < extreme - w) || (!upper && v > extreme + w)) break;
        continue;
      }
      vals.add(v);
    }
    // vals runs from the outermost point inward; 30% in from the outside
    // sits on the surface for both facing and edge-on surfaces (~1 cm).
    final v = vals.isEmpty ? extreme : vals[(vals.length * 0.3).floor()];
    return (v, math.max(sigma.clamp(0.0, w), (v - extreme).abs()));
  }

  final (a, sa) = edge(lo, sLo, false);
  final (hiE, sb) = edge(hi, sHi, true);
  final pa = Vec3(axis == 0 ? a : 0, axis == 1 ? a : 0, axis == 2 ? a : 0);
  final pb = Vec3(
    axis == 0 ? hiE : 0,
    axis == 1 ? hiE : 0,
    axis == 2 ? hiE : 0,
  );
  return measurePoints(pa, sa, pb, sb, cal, defaultRelative: defaultRelative);
}
