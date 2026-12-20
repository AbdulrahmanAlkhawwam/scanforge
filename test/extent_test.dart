import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:scanforge/geometry/calibration.dart';
import 'package:scanforge/geometry/ransac_plane.dart';
import 'package:scanforge/capture/synthetic_source.dart';
import 'package:scanforge/core/geometry.dart';
import 'package:scanforge/geometry/extent.dart';
import 'package:scanforge/pipeline/scan_engine.dart';

void main() {
  rotatedBoxTests();
  late ScanResult res;
  setUpAll(() {
    final r = SyntheticRenderer(width: 160, height: 120);
    final e = ScanEngine(ScanSettings.forMode(ScanMode.room));
    final poses = r.trajectory(yawSteps: 16);
    for (var i = 0; i < poses.length; i++) {
      e.addKeyframe(r.render(i, poses[i]));
    }
    res = e.finalize();
  });

  test('width, length and height come from the points', () {
    final m = {for (final x in res.extents()) x.label: x};
    final w = m['Width']!.length, l = m['Length']!.length;
    // Room is 4 x 3 (axes may be swapped by yaw snapping) and 2.6 high.
    expect([w, l]..sort(), [closeTo(3.0, 0.04), closeTo(4.0, 0.04)]);
    expect(m['Height']!.length, closeTo(2.6, 0.03));
    for (final x in m.values) {
      expect(x.ci95, greaterThan(0));
      expect(x.ci95, lessThan(0.1));
    }
  });

  test('crop trims cloud, mesh and sizes; table measured alone', () {
    // Keep only the table (0.75 m high, centred) by cutting walls and ceiling.
    res.crop = const CropBox(Vec3(-0.7, 0.02, -0.45), Vec3(0.7, 1.0, 0.45));
    expect(res.visibleCloud.length, lessThan(res.cloud.length ~/ 5));
    expect(res.visibleMesh.triangleCount, lessThan(res.mesh.triangleCount));
    final m = {for (final x in res.extents()) x.label: x};
    expect(m['Height']!.length, closeTo(0.75, 0.04));
    res.crop = null;
    expect(res.visibleCloud.length, res.cloud.length);
  });
}

/// A 1.2 x 0.8 x 0.5 m box turned 30° on a 3 x 3 m patch of floor; no walls.
void rotatedBoxTests() {
  test('rotated object without walls is measured along its own axes', () {
    final rnd = math.Random(3);
    double g() =>
        (rnd.nextDouble() + rnd.nextDouble() + rnd.nextDouble() - 1.5) * 0.008;
    final c = PointCloud();
    final floorIdx = <int>[];
    for (var i = 0; i < 40000; i++) {
      floorIdx.add(c.length);
      c.add(
        rnd.nextDouble() * 3 - 1.5,
        g(),
        rnd.nextDouble() * 3 - 1.5,
        90,
        90,
        90,
        0.006,
      );
    }
    const t = 30 * math.pi / 180;
    void box(double u, double y, double w) {
      final x = u * math.cos(t) - w * math.sin(t),
          z = u * math.sin(t) + w * math.cos(t);
      c.add(x + g(), y + g(), z + g(), 200, 50, 50, 0.006);
    }

    for (var i = 0; i < 30000; i++) {
      final a = rnd.nextDouble(), b = rnd.nextDouble();
      switch (i % 5) {
        case 0:
          box(a * 1.2 - 0.6, 0.5, b * 0.8 - 0.4); // top
        case 1:
          box(-0.6, a * 0.5, b * 0.8 - 0.4);
        case 2:
          box(0.6, a * 0.5, b * 0.8 - 0.4);
        case 3:
          box(a * 1.2 - 0.6, b * 0.5, -0.4);
        default:
          box(a * 1.2 - 0.6, b * 0.5, 0.4);
      }
    }
    final floor = fitPlane(c, floorIdx)..kind = PlaneKind.floor;
    final e = measureExtents(
      c,
      Calibration.none,
      defaultRelative: 0.01,
      planes: [floor],
    );
    final m = {for (final x in e.sizes) x.label: x.length};
    final wl = [m['Width']!, m['Length']!]..sort();
    expect(wl[0], closeTo(0.8, 0.03));
    expect(wl[1], closeTo(1.2, 0.03));
    expect(m['Height'], closeTo(0.5, 0.02));
    final deg = e.yaw * 180 / math.pi;
    expect(math.min((deg - 30).abs(), (deg - 60).abs()), lessThan(1.5));
  });
}
