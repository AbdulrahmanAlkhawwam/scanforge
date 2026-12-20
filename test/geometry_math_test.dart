import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:scanforge/core/geometry.dart';
import 'package:scanforge/geometry/linalg.dart';
import 'package:scanforge/geometry/outlier.dart';
import 'package:scanforge/geometry/ransac_plane.dart';
import 'package:scanforge/geometry/voxel_fusion.dart';

/// Box-Muller Gaussian sample from a seeded generator.
double gauss(math.Random r, double sigma) {
  final u1 = 1.0 - r.nextDouble(), u2 = r.nextDouble();
  return sigma * math.sqrt(-2 * math.log(u1)) * math.cos(2 * math.pi * u2);
}

Vec3 randomUnit(math.Random r) {
  while (true) {
    final v = Vec3(
      r.nextDouble() * 2 - 1,
      r.nextDouble() * 2 - 1,
      r.nextDouble() * 2 - 1,
    );
    if (v.length > 0.1 && v.length <= 1) return v.normalized();
  }
}

List<double> matVec(List<List<double>> m, List<double> v) => [
  for (final row in m) row[0] * v[0] + row[1] * v[1] + row[2] * v[2],
];

List<List<double>> rows(List<double> r) => [
  [r[0], r[1], r[2]],
  [r[3], r[4], r[5]],
  [r[6], r[7], r[8]],
];

void main() {
  group('symmetricEigen3', () {
    test('diagonal matrix gives sorted diagonal and axis eigenvectors', () {
      final (vals, vecs) = symmetricEigen3([
        [3, 0, 0],
        [0, 1, 0],
        [0, 0, 2],
      ]);
      expect(vals[0], closeTo(1, 1e-12));
      expect(vals[1], closeTo(2, 1e-12));
      expect(vals[2], closeTo(3, 1e-12));
      expect(vecs[0].x.abs(), closeTo(0, 1e-12));
      expect(vecs[0].y.abs(), closeTo(1, 1e-12));
      expect(vecs[1].z.abs(), closeTo(1, 1e-12));
      expect(vecs[2].x.abs(), closeTo(1, 1e-12));
    });

    test('rotated known matrix: eigenvalues ascending, A v = lambda v', () {
      // M = R * diag(1, 2, 5) * R^T for a rotation R about (1,1,1).
      final rot = RigidTransform.axisAngle(const Vec3(1, 1, 1), 0.7);
      final rm = rows(rot.r);
      final d = [1.0, 2.0, 5.0];
      final m = List.generate(
        3,
        (i) => List.generate(3, (j) {
          var s = 0.0;
          for (var k = 0; k < 3; k++) {
            s += rm[i][k] * d[k] * rm[j][k];
          }
          return s;
        }),
      );
      final (vals, vecs) = symmetricEigen3(m);
      expect(vals[0], closeTo(1, 1e-9));
      expect(vals[1], closeTo(2, 1e-9));
      expect(vals[2], closeTo(5, 1e-9));
      for (var i = 0; i < 3; i++) {
        final v = vecs[i];
        expect(v.length, closeTo(1, 1e-9), reason: 'eigenvector $i unit');
        final av = matVec(m, [v.x, v.y, v.z]);
        expect(av[0], closeTo(vals[i] * v.x, 1e-9));
        expect(av[1], closeTo(vals[i] * v.y, 1e-9));
        expect(av[2], closeTo(vals[i] * v.z, 1e-9));
      }
    });
  });

  group('RigidTransform', () {
    test('rotationBetween maps from onto to for random unit vectors', () {
      final r = math.Random(11);
      for (var i = 0; i < 200; i++) {
        final from = randomUnit(r), to = randomUnit(r);
        final t = RigidTransform.rotationBetween(from, to);
        final got = t.rotate(from);
        expect(got.x, closeTo(to.x, 1e-9));
        expect(got.y, closeTo(to.y, 1e-9));
        expect(got.z, closeTo(to.z, 1e-9));
      }
    });

    test('rotationBetween handles opposite vectors', () {
      final cases = [
        [const Vec3(1, 0, 0), const Vec3(-1, 0, 0)],
        [const Vec3(0, 1, 0), const Vec3(0, -1, 0)],
        [const Vec3(0, 0, 1), const Vec3(0, 0, -1)],
        [const Vec3(0.3, -0.5, 0.8), const Vec3(-0.3, 0.5, -0.8)],
      ];
      for (final c in cases) {
        final from = c[0].normalized(), to = c[1].normalized();
        final t = RigidTransform.rotationBetween(from, to);
        final got = t.rotate(from);
        expect(got.x, closeTo(to.x, 1e-9));
        expect(got.y, closeTo(to.y, 1e-9));
        expect(got.z, closeTo(to.z, 1e-9));
        final rm = rows(t.r);
        for (var i = 0; i < 3; i++) {
          for (var j = 0; j < 3; j++) {
            var dot = 0.0;
            for (var k = 0; k < 3; k++) {
              dot += rm[i][k] * rm[j][k];
            }
            expect(dot, closeTo(i == j ? 1 : 0, 1e-9), reason: 'orthonormal');
          }
        }
      }
    });

    test('compose applies the other transform first', () {
      final a = RigidTransform(
        RigidTransform.axisAngle(const Vec3(0, 0, 1), 0.3).r,
        const Vec3(1, 2, 3),
      );
      final b = RigidTransform(
        RigidTransform.axisAngle(const Vec3(1, 0, 0), 0.5).r,
        const Vec3(0.1, 0.2, 0.3),
      );
      const p = Vec3(0.7, -1.2, 2.5);
      final composed = a.compose(b).apply(p);
      final sequential = a.apply(b.apply(p));
      expect(composed.x, closeTo(sequential.x, 1e-12));
      expect(composed.y, closeTo(sequential.y, 1e-12));
      expect(composed.z, closeTo(sequential.z, 1e-12));
      // Order matters: b-after-a gives a different point in general.
      final reversed = b.compose(a).apply(p);
      expect((reversed - composed).length, greaterThan(1e-3));
    });
  });

  group('VoxelGrid', () {
    test('1000 noisy samples fuse to the mean with sigma ~ sigma/sqrt(N)', () {
      final r = math.Random(2024);
      const truth = Vec3(0.5, 0.5, 0.5);
      final grid = VoxelGrid(1.0, sigmaFloor: 1e-9);
      for (var i = 0; i < 1000; i++) {
        grid.add(
          truth.x + gauss(r, 0.01),
          truth.y + gauss(r, 0.01),
          truth.z + gauss(r, 0.01),
          128,
          128,
          128,
          0.01,
        );
      }
      expect(grid.length, 1);
      final out = grid.extract(minCount: 1);
      expect(out.length, 1);
      expect((out.x(0) - truth.x).abs(), lessThan(0.002));
      expect((out.y(0) - truth.y).abs(), lessThan(0.002));
      expect((out.z(0) - truth.z).abs(), lessThan(0.002));
      expect(
        out.sigma(0),
        closeTo(0.01 / math.sqrt(1000), 0.01 / math.sqrt(1000) * 0.01),
      );
    });

    test('fused sigma is floored by sigmaFloor', () {
      final grid = VoxelGrid(1.0, sigmaFloor: 0.005);
      for (var i = 0; i < 1000; i++) {
        grid.add(0.5, 0.5, 0.5, 0, 0, 0, 0.01);
      }
      final out = grid.extract(minCount: 1);
      expect(out.sigma(0), closeTo(0.005, 1e-9));
    });

    test('minCount filters voxels with too few observations', () {
      final grid = VoxelGrid(1.0);
      grid.add(0.5, 0.5, 0.5, 10, 10, 10, 0.01); // voxel A: 1 sample
      grid.add(3.5, 0.5, 0.5, 10, 10, 10, 0.01); // voxel B: 2 samples
      grid.add(3.5, 0.5, 0.5, 10, 10, 10, 0.01);
      expect(grid.extract(minCount: 1).length, 2);
      expect(grid.extract(minCount: 2).length, 1);
      expect(grid.extract(minCount: 3).length, 0);
      expect(grid.extract().length, 1, reason: 'default minCount is 2');
    });

    test('colors average in linear light: 0 and 255 give ~188', () {
      final grid = VoxelGrid(1.0, sigmaFloor: 1e-9);
      grid.add(0.5, 0.5, 0.5, 0, 0, 0, 0.01);
      grid.add(0.5, 0.5, 0.5, 255, 255, 255, 0.01);
      final out = grid.extract();
      expect(out.length, 1);
      final c = out.colors;
      for (var k = 0; k < 3; k++) {
        expect(c[k], inInclusiveRange(186, 190));
      }
      expect(c[0], isNot(128));
    });
  });

  group('statisticalOutlierRemoval', () {
    test('removes far outliers and keeps >99% of a dense plane', () {
      final r = math.Random(5);
      final cloud = PointCloud(capacity: 2600);
      const n = 50, spacing = 0.02;
      for (var i = 0; i < n; i++) {
        for (var j = 0; j < n; j++) {
          cloud.add(i * spacing, j * spacing, 0, 200, 200, 200, 0.001);
        }
      }
      final planeCount = cloud.length;
      for (var k = 0; k < 20; k++) {
        // Scattered far away from the plane and from each other.
        cloud.add(
          r.nextDouble() * 20 - 10,
          r.nextDouble() * 20 - 10,
          5 + k * 0.5,
          255,
          0,
          0,
          0.001,
        );
      }
      final out = statisticalOutlierRemoval(cloud, cell: 0.05);
      // Count surviving plane points (the outliers have z >= 5).
      var keptPlane = 0, keptOutliers = 0;
      for (var i = 0; i < out.length; i++) {
        if (out.z(i) < 1) {
          keptPlane++;
        } else {
          keptOutliers++;
        }
      }
      expect(keptOutliers, 0, reason: 'all 20 outliers removed');
      expect(keptPlane / planeCount, greaterThan(0.99));
    });
  });

  group('detectPlanes', () {
    test('box room: finds floor, ceiling and walls with accurate normals and offsets', () {
      final r = math.Random(99);
      const h = 2.5;
      const perFace = 2000;
      const noise = 0.003;
      final cloud = PointCloud(capacity: perFace * 6);
      void add(double x, double y, double z, double nx, double ny, double nz) {
        cloud.add(
          x + nx * gauss(r, noise),
          y + ny * gauss(r, noise),
          z + nz * gauss(r, noise),
          128,
          128,
          128,
          noise,
        );
      }

      // Room spans x in [0,4], z in [0,3].
      for (var i = 0; i < perFace; i++) {
        add(r.nextDouble() * 4, 0, r.nextDouble() * 3, 0, 1, 0); // floor
      }
      for (var i = 0; i < perFace; i++) {
        add(r.nextDouble() * 4, h, r.nextDouble() * 3, 0, -1, 0); // ceiling
      }
      for (var i = 0; i < perFace; i++) {
        add(0, r.nextDouble() * h, r.nextDouble() * 3, 1, 0, 0); // x=0 wall
      }
      for (var i = 0; i < perFace; i++) {
        add(4, r.nextDouble() * h, r.nextDouble() * 3, -1, 0, 0); // x=4 wall
      }
      for (var i = 0; i < perFace; i++) {
        add(r.nextDouble() * 4, r.nextDouble() * h, 0, 0, 0, 1); // z=0 wall
      }
      for (var i = 0; i < perFace; i++) {
        add(r.nextDouble() * 4, r.nextDouble() * h, 3, 0, 0, -1); // z=3 wall
      }

      final planes = detectPlanes(cloud);
      expect(planes.length, greaterThanOrEqualTo(6));

      final floor = planes.where((p) => p.kind == PlaneKind.floor).toList();
      expect(floor, hasLength(1));
      expect(
        planes.where((p) => p.kind == PlaneKind.ceiling),
        hasLength(1),
        reason: 'ceiling detected',
      );
      expect(
        planes.where((p) => p.kind == PlaneKind.wall).length,
        greaterThanOrEqualTo(4),
      );

      // Expected planes as (normal, offset d with n.p + d = 0 on the plane).
      final expected = <(Vec3, double, PlaneKind)>[
        (const Vec3(0, 1, 0), 0, PlaneKind.floor),
        (const Vec3(0, 1, 0), -h, PlaneKind.ceiling),
        (const Vec3(1, 0, 0), 0, PlaneKind.wall),
        (const Vec3(1, 0, 0), -4, PlaneKind.wall),
        (const Vec3(0, 0, 1), 0, PlaneKind.wall),
        (const Vec3(0, 0, 1), -3, PlaneKind.wall),
      ];
      for (final (n, off, kind) in expected) {
        // Orient each detected normal along n, then match on normal AND
        // offset so that e.g. the x=0 and x=4 walls are distinguished.
        double orientedD(Plane p) => p.d * (p.normal.dot(n) >= 0 ? 1.0 : -1.0);
        final match = planes.where((p) {
          final dot = p.normal.dot(n).abs();
          final parallel = dot > math.cos(1 * math.pi / 180);
          return parallel && (orientedD(p) - off).abs() < 0.005;
        }).toList();
        expect(match, hasLength(1), reason: 'one plane for $kind at $off');
        final p = match.first;
        final sign = p.normal.dot(n) >= 0 ? 1.0 : -1.0;
        final angle = math.acos((p.normal.dot(n) * sign).clamp(-1.0, 1.0));
        expect(angle * 180 / math.pi, lessThan(1.0), reason: 'normal of $kind');
        expect(p.kind, kind);
      }
    });
  });
}
