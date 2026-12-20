import 'dart:math' as math;

import '../core/geometry.dart';
import 'linalg.dart';
import 'ransac_plane.dart';

/// Builds a transform that (1) rotates the floor normal exactly onto +Y,
/// (2) puts the floor at y = 0, and (3) yaws the dominant wall to face +Z so
/// the model is square to CAD axes.
RigidTransform alignToRoom(List<Plane> planes) {
  final floor = planes.where((p) => p.kind == PlaneKind.floor).firstOrNull;
  var t = RigidTransform.identity;
  if (floor != null) {
    var n = floor.normal;
    if (n.y < 0) n = n * -1;
    t = RigidTransform.rotationBetween(n, const Vec3(0, 1, 0));
    final c = t.apply(floor.centroid);
    t = RigidTransform(t.r, Vec3(0, -c.y, 0));
  }
  final walls = planes.where((p) => p.kind == PlaneKind.wall).toList()
    ..sort((a, b) => b.inliers.compareTo(a.inliers));
  if (walls.isNotEmpty) {
    final n = t.rotate(walls.first.normal);
    final yaw = math.atan2(n.x, n.z);
    // Rotate by -yaw about Y; snap to nearest 90° so the wall faces ±Z/±X.
    final snapped = yaw - (yaw / (math.pi / 2)).round() * (math.pi / 2);
    final ry = RigidTransform.axisAngle(const Vec3(0, 1, 0), -snapped);
    t = ry.compose(t);
  }
  return t;
}

PointCloud transformCloud(PointCloud c, RigidTransform t) {
  final out = PointCloud(capacity: c.length + 1);
  final col = c.colors;
  for (var i = 0; i < c.length; i++) {
    final p = t.apply(Vec3(c.x(i), c.y(i), c.z(i)));
    out.add(
      p.x,
      p.y,
      p.z,
      col[i * 3],
      col[i * 3 + 1],
      col[i * 3 + 2],
      c.sigma(i),
    );
  }
  return out;
}

TriMesh transformMesh(TriMesh m, RigidTransform t) {
  final v = m.vertices.sublist(0);
  for (var i = 0; i < m.vertexCount; i++) {
    final p = t.apply(Vec3(v[i * 3], v[i * 3 + 1], v[i * 3 + 2]));
    v[i * 3] = p.x;
    v[i * 3 + 1] = p.y;
    v[i * 3 + 2] = p.z;
  }
  return TriMesh(v, m.colors, m.indices);
}
