import 'package:flutter_test/flutter_test.dart';
import 'package:scanforge/core/keyframe.dart';
import 'package:scanforge/capture/synthetic_source.dart';
import 'package:scanforge/geometry/ransac_plane.dart';
import 'package:scanforge/pipeline/scan_engine.dart';

void main() {
  arcoreTests();
  test('synthetic room: fused scan recovers room dimensions within 1%', () {
    final r = SyntheticRenderer(width: 160, height: 120);
    final engine = ScanEngine(ScanSettings.forMode(ScanMode.room));
    final poses = r.trajectory(yawSteps: 16);
    for (var i = 0; i < poses.length; i++) {
      engine.addKeyframe(r.render(i, poses[i]));
    }
    final sw = Stopwatch()..start();
    final res = engine.finalize();
    // ignore: avoid_print
    print(
      'finalize ${sw.elapsedMilliseconds} ms, points ${res.cloud.length}, '
      'tris ${res.mesh.triangleCount}, planes ${res.planes.map((p) => '${p.kind.name}:${p.inliers}@${p.centroid.y.toStringAsFixed(2)} n=${p.normal}').toList()}',
    );
    for (final d in res.roomDimensions()) {
      // ignore: avoid_print
      print(
        '${d.label}: ${d.length.toStringAsFixed(4)} ± ${(2 * d.sigma).toStringAsFixed(4)}',
      );
    }
    expect(res.planes.where((p) => p.kind == PlaneKind.floor), hasLength(1));
    expect(
      res.planes.where((p) => p.kind == PlaneKind.wall).length,
      greaterThanOrEqualTo(4),
    );
    final lengths = res.roomDimensions().map((d) => d.length).toList()..sort();
    expect(lengths.length, greaterThanOrEqualTo(2));
    expect(lengths.first, closeTo(r.room.depth, r.room.depth * 0.01));
    expect(lengths.last, closeTo(r.room.width, r.room.width * 0.01));
    final ceiling = res.planes.firstWhere((p) => p.kind == PlaneKind.ceiling);
    expect(ceiling.centroid.y, closeTo(r.room.height, r.room.height * 0.01));
    expect(res.mesh.triangleCount, greaterThan(1000));
  });
}

void arcoreCase(ArcoreEmulation mode, double tolerance) {
  test('ARCore-like depth (${mode.name}) still yields an accurate model', () {
    final r = SyntheticRenderer(width: 160, height: 120, arcore: mode, seed: 3);
    final engine = ScanEngine(
      ScanSettings.forMode(ScanMode.room, sensor: SensorKind.tof),
    );
    final poses = r.trajectory(yawSteps: 16);
    for (var i = 0; i < poses.length; i++) {
      engine.addKeyframe(r.render(i, poses[i]));
    }
    // ignore: avoid_print
    print('${mode.name}: ${engine.totalFilter}');
    expect(
      engine.totalFilter.frac(engine.totalFilter.accepted),
      greaterThan(0.2),
    );
    final res = engine.finalize();
    final lengths = res.roomDimensions().map((d) => d.length).toList()..sort();
    // ignore: avoid_print
    print(
      '${mode.name}: dims $lengths, points ${res.cloud.length}, tris ${res.mesh.triangleCount}',
    );
    expect(lengths.length, greaterThanOrEqualTo(2));
    expect(lengths.first, closeTo(r.room.depth, r.room.depth * tolerance));
    expect(lengths.last, closeTo(r.room.width, r.room.width * tolerance));
    expect(res.mesh.triangleCount, greaterThan(5000));
  });
}

void arcoreTests() {
  arcoreCase(ArcoreEmulation.denseAutomatic, 0.01);
  arcoreCase(ArcoreEmulation.sparseRaw, 0.01);
  test('empty depth gives a clear failure, not an empty model', () {
    final engine = ScanEngine(ScanSettings.forMode(ScanMode.object));
    final r = SyntheticRenderer(width: 64, height: 48);
    for (var i = 0; i < 5; i++) {
      final kf = r.render(i, SyntheticRenderer.pose(0, 1.4, 0, i * 0.3, 0));
      kf.depth.fillRange(0, kf.depth.length, 0);
      engine.addKeyframe(kf);
    }
    expect(engine.stats.hint, contains('No depth'));
    expect(engine.finalize, throwsA(isA<ScanFailure>()));
  });
}
