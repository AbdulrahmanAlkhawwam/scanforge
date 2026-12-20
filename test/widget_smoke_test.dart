import 'dart:io';

import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:scanforge/capture/synthetic_source.dart';
import 'package:scanforge/pipeline/scan_engine.dart';
import 'package:scanforge/storage/project_store.dart';
import 'package:scanforge/ui/home_screen.dart';
import 'package:scanforge/ui/viewer3d.dart';
import 'package:scanforge/ui/viewer_screen.dart';

ScanResult _demoResult() {
  final r = SyntheticRenderer(width: 128, height: 96);
  final engine = ScanEngine(ScanSettings.forMode(ScanMode.room));
  final poses = r.trajectory(yawSteps: 12);
  for (var i = 0; i < poses.length; i++) {
    engine.addKeyframe(r.render(i, poses[i]));
  }
  return engine.finalize();
}

void main() {
  late Directory tmp;
  late ScanResult result;
  setUpAll(() {
    tmp = Directory.systemTemp.createTempSync('scanforge_test');
    result = _demoResult();
  });
  tearDownAll(() => tmp.deleteSync(recursive: true));

  testWidgets('home screen shows empty state and new-scan sheet', (t) async {
    final store = ProjectStore(Directory('${tmp.path}/home'));
    await t.pumpWidget(MaterialApp(home: HomeScreen(store: store)));
    await t.runAsync(
      () => Future<void>.delayed(const Duration(milliseconds: 100)),
    );
    await t.pumpAndSettle();
    expect(find.textContaining('point clouds'), findsOneWidget);
    await t.tap(find.text('New scan'));
    await t.pumpAndSettle();
    expect(find.text('Start scanning'), findsOneWidget);
    expect(find.text('Demo mode (synthetic room)'), findsOneWidget);
  });

  testWidgets('viewer renders cloud, mesh and plan; measuring works', (
    t,
  ) async {
    t.view.physicalSize = const Size(1080, 2000);
    t.view.devicePixelRatio = 2.5;
    addTearDown(t.view.reset);
    final store = ProjectStore(Directory('${tmp.path}/viewer'));
    final id = await t.runAsync(() => store.save(result, name: 'Demo'));
    await t.pumpWidget(
      MaterialApp(
        theme: ThemeData(
          colorScheme: ColorScheme.fromSeed(
            seedColor: Colors.teal,
            brightness: Brightness.dark,
          ),
        ),
        home: ViewerScreen(
          store: store,
          result: result,
          projectId: id!,
          name: 'Demo',
        ),
      ),
    );
    await t.pumpAndSettle();
    // Sizes measured from the points are listed first in the panel.
    expect(find.textContaining('Width '), findsOneWidget);
    expect(find.textContaining('Height '), findsOneWidget);
    await t.dragUntilVisible(
      find.textContaining('Room 1'),
      find.byType(ListView),
      const Offset(0, -60),
    );
    expect(find.textContaining('Room 1'), findsWidgets);
    await t.drag(find.byType(ListView), const Offset(0, 2000));
    await t.pumpAndSettle();
    await expectLater(
      find.byType(ViewerScreen),
      matchesGoldenFile('goldens/viewer_cloud.png'),
    );

    // Two taps in the middle of the viewport create a measurement.
    final viewer = find.byType(Viewer3D);
    final c = t.getCenter(viewer);
    await t.tapAt(c);
    await t.pump(const Duration(milliseconds: 400));
    await t.tapAt(c + const Offset(60, 40));
    await t.pump(const Duration(milliseconds: 400));
    await t.pumpAndSettle();
    expect(result.measurements, isNotEmpty);

    await t.tap(find.text('Mesh'));
    await t.pumpAndSettle();
    await expectLater(
      find.byType(ViewerScreen),
      matchesGoldenFile('goldens/viewer_mesh.png'),
    );
    await t.tap(find.text('Plan'));
    await t.pumpAndSettle();
    await expectLater(
      find.byType(ViewerScreen),
      matchesGoldenFile('goldens/viewer_plan.png'),
    );
  });

  test('project store round-trips a scan', () async {
    final store = ProjectStore(Directory('${tmp.path}/rt'));
    await store.save(result, name: 'RT');
    final list = await store.list();
    expect(list, hasLength(1));
    final loaded = await store.load(list.first);
    expect(loaded.cloud.length, result.cloud.length);
    expect(loaded.mesh.triangleCount, result.mesh.triangleCount);
    expect(loaded.planes.length, result.planes.length);
    final a = result.roomDimensions().map((m) => m.length).toList();
    final b = loaded.roomDimensions().map((m) => m.length).toList();
    for (var i = 0; i < a.length; i++) {
      expect(b[i], closeTo(a[i], 1e-6));
    }
  });
}
