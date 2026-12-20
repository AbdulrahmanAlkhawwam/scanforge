import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:scanforge/capture/synthetic_source.dart';
import 'package:scanforge/core/geometry.dart';
import 'package:scanforge/geometry/tsdf.dart';
import 'package:scanforge/geometry/unproject.dart';

const voxel = 0.04;
const room = SyntheticRoom();

/// Signed distance to the closest true surface plus that surface's normal
/// (pointing into free space).
(double, Vec3) nearestSurface(double x, double y, double z) {
  var best = double.infinity;
  var n = const Vec3(0, 1, 0);
  void c(double d, Vec3 normal) {
    if (d < best) {
      best = d;
      n = normal;
    }
  }

  // Room faces (inward normals); distance to the bounded face rectangle.
  double clampd(double v, double lo, double hi) =>
      v < lo ? lo - v : (v > hi ? v - hi : 0);
  double faceDist(
    double plane,
    double coord,
    double a,
    double lo1,
    double hi1,
    double b,
    double lo2,
    double hi2,
  ) {
    final da = coord - plane,
        e1 = clampd(a, lo1, hi1),
        e2 = clampd(b, lo2, hi2);
    return math.sqrt(da * da + e1 * e1 + e2 * e2);
  }

  c(
    faceDist(room.minX, x, y, 0, room.height, z, room.minZ, room.maxZ),
    const Vec3(1, 0, 0),
  );
  c(
    faceDist(room.maxX, x, y, 0, room.height, z, room.minZ, room.maxZ),
    const Vec3(-1, 0, 0),
  );
  c(
    faceDist(0, y, x, room.minX, room.maxX, z, room.minZ, room.maxZ),
    const Vec3(0, 1, 0),
  );
  c(
    faceDist(room.height, y, x, room.minX, room.maxX, z, room.minZ, room.maxZ),
    const Vec3(0, -1, 0),
  );
  c(
    faceDist(room.minZ, z, x, room.minX, room.maxX, y, 0, room.height),
    const Vec3(0, 0, 1),
  );
  c(
    faceDist(room.maxZ, z, x, room.minX, room.maxX, y, 0, room.height),
    const Vec3(0, 0, -1),
  );

  // Table box (outward normals), distance to the box surface.
  final t = room.table;
  final dx = clampd(x, t[0], t[3]),
      dy = clampd(y, t[1], t[4]),
      dz = clampd(z, t[2], t[5]);
  final outside = math.sqrt(dx * dx + dy * dy + dz * dz);
  if (outside > 0) {
    final nn = Vec3(
      x < t[0] ? -1 : (x > t[3] ? 1 : 0),
      y < t[1] ? -1 : (y > t[4] ? 1 : 0),
      z < t[2] ? -1 : (z > t[5] ? 1 : 0),
    ).normalized();
    c(outside, nn);
  } else {
    // Inside the box (float rounding on the surface): distance to each face.
    c((x - t[0]).abs(), const Vec3(-1, 0, 0));
    c((t[3] - x).abs(), const Vec3(1, 0, 0));
    c((y - t[1]).abs(), const Vec3(0, -1, 0));
    c((t[4] - y).abs(), const Vec3(0, 1, 0));
    c((z - t[2]).abs(), const Vec3(0, 0, -1));
    c((t[5] - z).abs(), const Vec3(0, 0, 1));
  }
  return (best, n);
}

late TsdfVolume vol;
late TriMesh mesh;

void main() {
  setUpAll(() {
    final r = SyntheticRenderer(width: 160, height: 120);
    vol = TsdfVolume(voxel);
    final poses = r.trajectory(yawSteps: 16);
    for (var i = 0; i < poses.length; i++) {
      vol.integrate(r.render(i, poses[i], noisy: false), const FilterParams());
    }
    mesh = vol.extractMesh();
  });

  test('integration allocates blocks and counts frames', () {
    expect(vol.integratedFrames, 48);
    expect(vol.blockCount, greaterThan(50));
  });

  test('empty volume yields empty mesh', () {
    final m = TsdfVolume(voxel).extractMesh();
    expect(m.vertexCount, 0);
    expect(m.triangleCount, 0);
  });

  test('mesh is non-trivial and indices are valid', () {
    expect(mesh.triangleCount, greaterThan(5000));
    expect(mesh.vertices.length, mesh.colors.length);
    for (final i in mesh.indices) {
      expect(i, lessThan(mesh.vertexCount));
    }
    for (final v in mesh.vertices) {
      expect(v.isFinite, true);
    }
  });

  test('vertices lie within 1 voxel of the true surface (99%+; rim < 1.5 voxel)', () {
    var worst = 0.0, bad = 0;
    for (var i = 0; i < mesh.vertexCount; i++) {
      final (d, _) = nearestSurface(
        mesh.vertices[i * 3],
        mesh.vertices[i * 3 + 1],
        mesh.vertices[i * 3 + 2],
      );
      worst = math.max(worst, d);
      if (d >= voxel) bad++;
    }
    // ignore: avoid_print
    // ignore: avoid_print
    print(
      'worst vertex distance ${worst.toStringAsFixed(4)} m, bad $bad/${mesh.vertexCount}',
    );
    // Convex table edges are rounded by the truncated SDF (~1.3 voxel at the
    // very rim); everything else must be within one voxel.
    expect(bad / mesh.vertexCount, lessThan(0.01));
    expect(worst, lessThan(1.5 * voxel));
  });

  test('triangle normals face free space for >95% of triangles', () {
    var good = 0, total = 0;
    final v = mesh.vertices, idx = mesh.indices;
    for (var t = 0; t < mesh.triangleCount; t++) {
      Vec3 p(int k) => Vec3(
        v[idx[t * 3 + k] * 3],
        v[idx[t * 3 + k] * 3 + 1],
        v[idx[t * 3 + k] * 3 + 2],
      );
      final a = p(0), b = p(1), c = p(2);
      final nrm = (b - a).cross(c - a);
      if (nrm.length < 1e-12) continue;
      final cen = (a + b + c) / 3;
      final (_, sn) = nearestSurface(cen.x, cen.y, cen.z);
      total++;
      if (nrm.normalized().dot(sn) > 0) good++;
    }
    // ignore: avoid_print
    print('normals ok $good/$total');
    expect(good / total, greaterThan(0.95));
  });

  test('normals point toward the camera/room interior (flat walls)', () {
    // Pure wall triangles: normal should be close to the inward wall normal.
    final v = mesh.vertices, idx = mesh.indices;
    var checked = 0, aligned = 0;
    for (var t = 0; t < mesh.triangleCount; t++) {
      Vec3 p(int k) => Vec3(
        v[idx[t * 3 + k] * 3],
        v[idx[t * 3 + k] * 3 + 1],
        v[idx[t * 3 + k] * 3 + 2],
      );
      final a = p(0), b = p(1), c = p(2);
      final nrm = (b - a).cross(c - a).normalized();
      final cen = (a + b + c) / 3;
      // floor interior region away from the table
      if (cen.y.abs() < 0.03 &&
          cen.x.abs() < 1.8 &&
          cen.z.abs() < 1.3 &&
          (cen.x.abs() > 0.8 || cen.z.abs() > 0.6)) {
        checked++;
        if (nrm.y > 0.8) aligned++;
      }
    }
    expect(checked, greaterThan(20));
    expect(aligned / checked, greaterThan(0.95));
  });

  test('degenerate (zero-area) triangles are under 1%', () {
    final v = mesh.vertices, idx = mesh.indices;
    var degenerate = 0;
    for (var t = 0; t < mesh.triangleCount; t++) {
      final i0 = idx[t * 3], i1 = idx[t * 3 + 1], i2 = idx[t * 3 + 2];
      if (i0 == i1 || i1 == i2 || i0 == i2) {
        degenerate++;
        continue;
      }
      Vec3 p(int i) => Vec3(v[i * 3], v[i * 3 + 1], v[i * 3 + 2]);
      final area = (p(i1) - p(i0)).cross(p(i2) - p(i0)).length / 2;
      if (area < 1e-9) degenerate++;
    }
    // ignore: avoid_print
    print('degenerate $degenerate/${mesh.triangleCount}');
    expect(degenerate / mesh.triangleCount, lessThan(0.01));
  });

  test('vertex colors reflect surface colors (table is red-dominant)', () {
    var n = 0, red = 0;
    for (var i = 0; i < mesh.vertexCount; i++) {
      final x = mesh.vertices[i * 3],
          y = mesh.vertices[i * 3 + 1],
          z = mesh.vertices[i * 3 + 2];
      if ((y - 0.75).abs() < 0.02 && x.abs() < 0.4 && z.abs() < 0.2) {
        n++;
        if (mesh.colors[i * 3] > mesh.colors[i * 3 + 1] + 40) red++;
      }
    }
    expect(n, greaterThan(10));
    expect(red / n, greaterThan(0.9));
  });

  test('higher minWeight yields no more triangles', () {
    final strict = vol.extractMesh(minWeight: 5.0);
    expect(strict.triangleCount, lessThanOrEqualTo(mesh.triangleCount));
  });
}
