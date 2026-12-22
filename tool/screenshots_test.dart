// Renders the README screenshots from the real app screens, using the
// synthetic demo room. Run with:
//   flutter test tool/screenshots_test.dart
import 'dart:io';
import 'dart:math' as math;
import 'dart:ui' as ui;

import 'package:flutter/material.dart';
import 'package:flutter/rendering.dart';
import 'package:flutter/services.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:scanforge/capture/synthetic_source.dart';
import 'package:scanforge/core/geometry.dart';
import 'package:scanforge/geometry/extent.dart';
import 'package:scanforge/main.dart';
import 'package:scanforge/pipeline/scan_engine.dart';
import 'package:scanforge/storage/project_store.dart';
import 'package:scanforge/ui/viewer3d.dart';
import 'package:scanforge/ui/viewer_screen.dart';

const _ratio = 2.5;
final _root = GlobalKey();

Future<void> _loadFonts() async {
  // The SDK's bundled fonts sit next to the Dart SDK in bin/cache.
  var dir = File(Platform.resolvedExecutable).parent;
  while (!Directory('${dir.path}/material_fonts').existsSync()) {
    if (dir.path == dir.parent.path) throw StateError('No Flutter fonts');
    dir = dir.parent;
  }
  Future<ByteData> read(String f) async => ByteData.sublistView(
    File('${dir.path}/material_fonts/$f').readAsBytesSync(),
  );
  // Text painted on a canvas names no family, which means the placeholder
  // 'FlutterTest' font in tests. Replace that with Roboto too.
  for (final family in ['Roboto', 'FlutterTest']) {
    final roboto = FontLoader(family);
    for (final w in ['Regular', 'Medium', 'Bold']) {
      roboto.addFont(read('Roboto-$w.ttf'));
    }
    await roboto.load();
  }
  final icons = FontLoader('MaterialIcons')
    ..addFont(read('MaterialIcons-Regular.otf'));
  await icons.load();
}

Future<void> _shoot(WidgetTester t, String name) async {
  await t.pumpAndSettle();
  final box =
      _root.currentContext!.findRenderObject()! as RenderRepaintBoundary;
  await t.runAsync(() async {
    final img = await box.toImage(pixelRatio: _ratio);
    final png = await img.toByteData(format: ui.ImageByteFormat.png);
    File('docs/screenshots/$name.png')
      ..createSync(recursive: true)
      ..writeAsBytesSync(png!.buffer.asUint8List());
  });
}

void main() {
  testWidgets('screenshots', (t) async {
    await t.runAsync(_loadFonts);
    debugDisableShadows = false;
    t.view.physicalSize = const Size(1080, 2160);
    t.view.devicePixelRatio = _ratio;
    addTearDown(t.view.reset);

    final renderer = SyntheticRenderer(width: 192, height: 144);
    final engine = ScanEngine(ScanSettings.forMode(ScanMode.room));
    // The standard path plus extra tilts, so no part of the room is missed.
    final poses = [
      ...renderer.trajectory(yawSteps: 16),
      for (final pitch in [-1.2, -0.9, -0.35, 0.15, 0.8])
        for (var i = 0; i < 16; i++)
          SyntheticRenderer.pose(
            0.9 * math.sin(math.pi * i / 8),
            1.4,
            0.9 * math.cos(math.pi * i / 8),
            math.pi * i / 8,
            pitch,
          ),
    ];
    for (var i = 0; i < poses.length; i++) {
      engine.addKeyframe(renderer.render(i, poses[i]));
    }
    final result = engine.finalize();

    final tmp = Directory.systemTemp.createTempSync('scanforge_shots');
    addTearDown(() => tmp.deleteSync(recursive: true));
    final store = ProjectStore(tmp);
    await t.runAsync(() => store.save(result, name: 'Demo room'));

    await t.pumpWidget(
      RepaintBoundary(
        key: _root,
        child: ScanForgeApp(store: store),
      ),
    );
    // The project list comes from real file I/O, so alternate waits and pumps.
    for (var i = 0; i < 50 && find.text('Demo room').evaluate().isEmpty; i++) {
      await t.runAsync(
        () => Future<void>.delayed(const Duration(milliseconds: 50)),
      );
      await t.pump();
    }
    await _shoot(t, 'home');
    await t.tap(find.text('New scan'));
    await _shoot(t, 'new_scan');
    Navigator.of(t.element(find.text('Start scanning'))).pop();
    await t.pumpAndSettle();

    // Open the scan directly: loading from disk uses an isolate.
    final info = (await t.runAsync(store.list))!.first;
    Navigator.of(t.element(find.text('ScanForge'))).push(
      MaterialPageRoute<void>(
        builder: (_) => ViewerScreen(
          store: store,
          result: result,
          projectId: info.id,
          name: 'Demo room',
        ),
      ),
    );
    await t.pumpAndSettle();
    await _shoot(t, 'point_cloud');
    // Cut away the ceiling and the two near walls with the crop tool, so the
    // inside of the room is visible.
    final b = result.cloud.bounds();
    result.crop = CropBox(
      Vec3(b.minX - 1, b.minY - 1, b.minZ - 1),
      Vec3(b.maxX - 0.15, b.maxY - 0.4, b.maxZ - 0.15),
    );
    await t.tap(find.text('Mesh'));
    await t.pumpAndSettle();
    final c = t.getCenter(find.byType(Viewer3D));
    await t.tapAt(c - const Offset(70, 0));
    await t.pump(const Duration(milliseconds: 400));
    await t.tapAt(c + const Offset(70, 30));
    await t.pump(const Duration(milliseconds: 400));
    await _shoot(t, 'mesh');
    result.crop = null;
    await t.tap(find.text('Plan'));
    await _shoot(t, 'floor_plan');
    await t.tap(find.byTooltip('Adjust shape (crop)'));
    await _shoot(t, 'crop');
    await t.tap(find.text('Cancel'));
    await t.pumpAndSettle();
    await t.tap(find.byTooltip('Export'));
    await _shoot(t, 'export');
    debugDisableShadows = true;
  }, timeout: const Timeout(Duration(minutes: 3)));
}
