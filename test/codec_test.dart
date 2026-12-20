import 'dart:math';
import 'dart:typed_data';

import 'package:flutter_test/flutter_test.dart';
import 'package:scanforge/core/keyframe.dart';

/// Rounds to float32 precision so that values survive the codec exactly.
double f32(double v) => Float32List.fromList([v])[0];

Keyframe makeKeyframe({
  int w = 7,
  int h = 5,
  SensorKind sensor = SensorKind.lidar,
  int seed = 42,
}) {
  final r = Random(seed);
  final n = w * h;
  final depth = Float32List(n);
  for (var i = 0; i < n; i++) {
    depth[i] = f32(r.nextDouble() * 6);
  }
  final conf = Uint8List.fromList([for (var i = 0; i < n; i++) r.nextInt(3)]);
  final rgb = Uint8List.fromList([
    for (var i = 0; i < n * 3; i++) r.nextInt(256),
  ]);
  final pose = Float64List.fromList([
    for (var i = 0; i < 16; i++) f32(r.nextDouble() * 2 - 1),
  ]);
  return Keyframe(
    id: 123456,
    timestamp: 1234.5678901234,
    width: w,
    height: h,
    intrinsics: Intrinsics(f32(1500.25), f32(1499.5), f32(320.125), f32(240.0)),
    camToWorld: pose,
    depth: depth,
    confidence: conf,
    rgb: rgb,
    confMax: 2,
    sensor: sensor,
    tracking: 1,
  );
}

void expectSameKeyframe(Keyframe a, Keyframe b) {
  expect(b.id, a.id);
  expect(b.timestamp, a.timestamp);
  expect(b.width, a.width);
  expect(b.height, a.height);
  expect(b.intrinsics.fx, a.intrinsics.fx);
  expect(b.intrinsics.fy, a.intrinsics.fy);
  expect(b.intrinsics.cx, a.intrinsics.cx);
  expect(b.intrinsics.cy, a.intrinsics.cy);
  expect(b.camToWorld, orderedEquals(a.camToWorld));
  expect(b.depth, orderedEquals(a.depth));
  expect(b.confidence, orderedEquals(a.confidence));
  expect(b.rgb, orderedEquals(a.rgb));
  expect(b.confMax, a.confMax);
  expect(b.sensor, a.sensor);
  expect(b.tracking, a.tracking);
}

void main() {
  group('KeyframeCodec round trip', () {
    test('encode then decode preserves every field', () {
      final k = makeKeyframe();
      final bytes = KeyframeCodec.encode(k);
      expect(
        bytes.length,
        KeyframeCodec.headerSize + 7 * 5 * 8,
        reason: 'header + 8 bytes per pixel',
      );
      expectSameKeyframe(k, KeyframeCodec.decode(bytes));
    });

    test(
      'depth float32 values survive exactly, including 0 invalid pixels',
      () {
        final k = makeKeyframe(seed: 9);
        k.depth[0] = 0;
        k.depth[3] = f32(0.0001);
        k.depth[k.depth.length - 1] = f32(5.5);
        final d = KeyframeCodec.decode(KeyframeCodec.encode(k));
        expect(d.depth, orderedEquals(k.depth));
        expect(d.depth[0], 0);
      },
    );

    test('non-finite depth decodes to 0 (invalid)', () {
      final k = makeKeyframe(w: 2, h: 2);
      k.depth[1] = double.nan;
      k.depth[2] = double.infinity;
      final bytes = KeyframeCodec.encode(k);
      final d = KeyframeCodec.decode(bytes);
      expect(d.depth[1], 0);
      expect(d.depth[2], 0);
      expect(d.depth[0], k.depth[0]);
    });

    test('sensor kinds and tracking state round-trip', () {
      for (final s in SensorKind.values) {
        final k = makeKeyframe(sensor: s, w: 3, h: 3);
        expect(KeyframeCodec.decode(KeyframeCodec.encode(k)).sensor, s);
      }
    });

    test('confMax 255 (ARCore) round-trips', () {
      final k = makeKeyframe(w: 3, h: 3);
      final src = Keyframe(
        id: k.id,
        timestamp: k.timestamp,
        width: k.width,
        height: k.height,
        intrinsics: k.intrinsics,
        camToWorld: k.camToWorld,
        depth: k.depth,
        confidence: k.confidence,
        rgb: k.rgb,
        confMax: 255,
        sensor: k.sensor,
        tracking: 0,
      );
      final d = KeyframeCodec.decode(KeyframeCodec.encode(src));
      expect(d.confMax, 255);
      expect(d.tracking, 0);
    });
  });

  group('KeyframeCodec decode errors', () {
    test('bad magic throws FormatException', () {
      final bytes = KeyframeCodec.encode(makeKeyframe());
      bytes[0] ^= 0xFF;
      expect(
        () => KeyframeCodec.decode(bytes),
        throwsA(isA<FormatException>()),
      );
    });

    test('buffer shorter than the header throws FormatException', () {
      expect(
        () => KeyframeCodec.decode(Uint8List(KeyframeCodec.headerSize - 1)),
        throwsA(isA<FormatException>()),
      );
      expect(
        () => KeyframeCodec.decode(Uint8List(0)),
        throwsA(isA<FormatException>()),
      );
    });

    test('truncated payload throws FormatException', () {
      final bytes = KeyframeCodec.encode(makeKeyframe());
      expect(
        () => KeyframeCodec.decode(
          Uint8List.sublistView(bytes, 0, bytes.length - 1),
        ),
        throwsA(isA<FormatException>()),
      );
    });

    test('trailing extra bytes throw FormatException', () {
      final bytes = KeyframeCodec.encode(makeKeyframe());
      final longer = Uint8List(bytes.length + 4)
        ..setRange(0, bytes.length, bytes);
      expect(
        () => KeyframeCodec.decode(longer),
        throwsA(isA<FormatException>()),
      );
    });

    test('unsupported version throws FormatException', () {
      final bytes = KeyframeCodec.encode(makeKeyframe());
      bytes[4] = 99;
      expect(
        () => KeyframeCodec.decode(bytes),
        throwsA(isA<FormatException>()),
      );
    });
  });
}
