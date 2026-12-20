import 'dart:math' as math;

import '../core/geometry.dart';
import '../export/exporters.dart' show PlanSegment;
import 'calibration.dart';
import 'measure.dart';
import 'noise_model.dart';
import 'ransac_plane.dart';

class FloorPlan {
  FloorPlan({required this.walls, required this.dimensions});
  final List<PlanSegment> walls; // raw scan frame, on the floor (y = 0)
  final List<MeasureSpec> dimensions; // wall-to-wall plane pairs

  List<Measurement> evaluate(
    List<Plane> planes,
    Calibration cal,
    NoiseModel noise,
  ) => [for (final d in dimensions) ?d.evaluate(planes, cal, noise)];

  Map<String, Object> toJson() => {
    'walls': [
      for (final w in walls) [w.a.x, w.a.y, w.a.z, w.b.x, w.b.y, w.b.z],
    ],
    'dimensions': [for (final d in dimensions) d.toJson()],
  };

  static FloorPlan fromJson(Map<String, dynamic> j) => FloorPlan(
    walls: [
      for (final w in (j['walls'] as List))
        () {
          final l = (w as List).cast<num>().map((e) => e.toDouble()).toList();
          return PlanSegment(Vec3(l[0], l[1], l[2]), Vec3(l[3], l[4], l[5]));
        }(),
    ],
    dimensions: [
      for (final d in (j['dimensions'] as List))
        MeasureSpec.fromJson(d as Map<String, dynamic>),
    ],
  );
}

/// Extracts a 2D floor plan (aligned frame: floor y=0, Y up) from wall
/// planes. Wall extents use robust 2nd–98th percentiles of inlier
/// projections; adjacent perpendicular walls are joined at their exact line
/// intersection; parallel wall pairs yield plane-to-plane room dimensions.
FloorPlan extractFloorPlan(
  List<Plane> planes,
  PointCloud cloud, {
  double minWallHeight = 1.0,
}) {
  final floorY =
      planes
          .where((p) => p.kind == PlaneKind.floor)
          .map((p) => p.centroid.y)
          .firstOrNull ??
      0.0;
  final segs = <_WallLine>[];
  for (var pi = 0; pi < planes.length; pi++) {
    final w = planes[pi];
    if (w.kind != PlaneKind.wall || w.inlierIndices.isEmpty) continue;
    final n2 = Vec3(w.normal.x, 0, w.normal.z).normalized();
    final dir = Vec3(-n2.z, 0, n2.x);
    final ts = [
      for (final i in w.inlierIndices) dir.x * cloud.x(i) + dir.z * cloud.z(i),
    ]..sort();
    final t0 = ts[(ts.length * 0.02).floor()],
        t1 = ts[math.min(ts.length - 1, (ts.length * 0.98).floor())];
    if (t1 - t0 < 0.3) continue; // too small to be a wall
    // Room walls must span a substantial height; this rejects furniture
    // sides (tables, cabinets) that are vertical but short.
    final ys = [for (final i in w.inlierIndices) cloud.y(i)]..sort();
    final yExtent =
        ys[math.min(ys.length - 1, (ys.length * 0.98).floor())] -
        ys[(ys.length * 0.02).floor()];
    if (yExtent < minWallHeight) continue;
    final base = Vec3(w.centroid.x, floorY, w.centroid.z);
    final tb = dir.x * base.x + dir.z * base.z;
    segs.add(
      _WallLine(pi, w, base + dir * (t0 - tb), base + dir * (t1 - tb), dir),
    );
  }
  // Snap corners between near-perpendicular walls whose ends are close.
  for (var i = 0; i < segs.length; i++) {
    for (var j = i + 1; j < segs.length; j++) {
      final a = segs[i], b = segs[j];
      if (a.dir.dot(b.dir).abs() > 0.3) continue;
      final x = _intersect2d(a.a, a.dir, b.a, b.dir);
      if (x == null) continue;
      const snap = 0.6;
      if ((a.a - x).length < snap) a.a = x;
      if ((a.b - x).length < snap) a.b = x;
      if ((b.a - x).length < snap) b.a = x;
      if ((b.b - x).length < snap) b.b = x;
    }
  }
  final dims = <MeasureSpec>[];
  final used = <int>{};
  for (var i = 0; i < segs.length; i++) {
    for (var j = i + 1; j < segs.length; j++) {
      if (used.contains(i) || used.contains(j)) continue;
      final m = measurePlanes(
        segs[i].plane,
        segs[j].plane,
        Calibration.none,
        defaultRelative: 0,
        systematicFloor: 0,
      );
      if (m != null && m.length > 0.3) {
        used
          ..add(i)
          ..add(j);
        dims.add(
          MeasureSpec.planes(
            segs[i].index,
            segs[j].index,
            label: 'Room ${dims.length + 1}',
          ),
        );
      }
    }
  }
  return FloorPlan(
    walls: [for (final s in segs) PlanSegment(s.a, s.b)],
    dimensions: dims,
  );
}

class _WallLine {
  _WallLine(this.index, this.plane, this.a, this.b, this.dir);
  final int index;
  final Plane plane;
  Vec3 a, b;
  final Vec3 dir;
}

Vec3? _intersect2d(Vec3 p, Vec3 d, Vec3 q, Vec3 e) {
  final den = d.x * e.z - d.z * e.x;
  if (den.abs() < 1e-9) return null;
  final t = ((q.x - p.x) * e.z - (q.z - p.z) * e.x) / den;
  return Vec3(p.x + d.x * t, p.y, p.z + d.z * t);
}
