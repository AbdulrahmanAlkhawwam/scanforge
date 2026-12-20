import 'dart:io';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:flutter_test/flutter_test.dart';
import 'package:scanforge/core/geometry.dart';
import 'package:scanforge/export/png.dart';
import 'package:scanforge/export/texture_atlas.dart';

int _crcRef(List<int> data) {
  var c = 0xFFFFFFFF;
  for (final b in data) {
    c ^= b;
    for (var k = 0; k < 8; k++) {
      c = (c & 1) != 0 ? 0xEDB88320 ^ (c >> 1) : c >> 1;
    }
  }
  return c ^ 0xFFFFFFFF;
}

class Chunk {
  Chunk(this.type, this.data, this.crcOk);
  final String type;
  final Uint8List data;
  final bool crcOk;
}

List<Chunk> parseChunks(Uint8List png) {
  final bd = ByteData.sublistView(png);
  var o = 8;
  final out = <Chunk>[];
  while (o < png.length) {
    final len = bd.getUint32(o);
    final type = String.fromCharCodes(png.sublist(o + 4, o + 8));
    final data = Uint8List.sublistView(png, o + 8, o + 8 + len);
    final crc = bd.getUint32(o + 8 + len);
    out.add(Chunk(type, data, crc == _crcRef(png.sublist(o + 4, o + 8 + len))));
    o += 12 + len;
  }
  expect(o, png.length);
  return out;
}

void main() {
  group('encodePngRgb', () {
    test('crc32 matches known vector', () {
      expect(crc32('123456789'.codeUnits), 0xCBF43926);
      expect(crc32(const []), 0);
    });

    for (final dims in [
      [1, 1],
      [3, 2],
      [17, 33],
      [256, 5],
    ]) {
      test('valid PNG ${dims[0]}x${dims[1]} round trips pixels', () {
        final w = dims[0], h = dims[1];
        final r = math.Random(w * 31 + h);
        final rgb = Uint8List.fromList(
          List.generate(w * h * 3, (_) => r.nextInt(256)),
        );
        final png = encodePngRgb(w, h, rgb);
        expect(png.sublist(0, 8), [137, 80, 78, 71, 13, 10, 26, 10]);
        final chunks = parseChunks(png);
        expect(chunks.map((c) => c.type).toList(), ['IHDR', 'IDAT', 'IEND']);
        for (final c in chunks) {
          expect(c.crcOk, true, reason: c.type);
        }
        final ihdr = ByteData.sublistView(chunks[0].data);
        expect(chunks[0].data.length, 13);
        expect(ihdr.getUint32(0), w);
        expect(ihdr.getUint32(4), h);
        expect(ihdr.getUint8(8), 8);
        expect(ihdr.getUint8(9), 2);
        expect(
          [ihdr.getUint8(10), ihdr.getUint8(11), ihdr.getUint8(12)],
          [0, 0, 0],
        );
        expect(chunks[2].data, isEmpty);

        final raw = ZLibDecoder().convert(chunks[1].data);
        expect(raw.length, h * (w * 3 + 1));
        for (var y = 0; y < h; y++) {
          expect(raw[y * (w * 3 + 1)], 0, reason: 'filter byte row $y');
          expect(
            raw.sublist(y * (w * 3 + 1) + 1, (y + 1) * (w * 3 + 1)),
            rgb.sublist(y * w * 3, (y + 1) * w * 3),
          );
        }
      });
    }
  });

  group('bakeAtlas', () {
    TriMesh mesh(int n, {List<int> color = const [255, 0, 0]}) {
      final v = Float32List(n * 9);
      final c = Uint8List(n * 9);
      final idx = Uint32List(n * 3);
      for (var i = 0; i < n * 3; i++) {
        v[i * 3] = i.toDouble();
        c[i * 3] = color[0];
        c[i * 3 + 1] = color[1];
        c[i * 3 + 2] = color[2];
        idx[i] = i;
      }
      return TriMesh(v, c, idx);
    }

    for (final n in [1, 2, 10, 100, 1000]) {
      test('uvs in [0,1], length 6*tri, uniform red atlas ($n tris)', () {
        final m = mesh(n);
        final a = bakeAtlas(m);
        expect(a.uvs.length, 6 * n);
        for (final u in a.uvs) {
          expect(u, inInclusiveRange(0.0, 1.0));
        }
        expect(a.rgb.length, a.width * a.height * 3);
        // Every triangle's cell (sampled at its uv corners) is pure red.
        for (var t = 0; t < n; t++) {
          for (var k = 0; k < 3; k++) {
            final u = a.uvs[t * 6 + k * 2], v = a.uvs[t * 6 + k * 2 + 1];
            final px = (u * a.width).floor().clamp(0, a.width - 1);
            final py = ((1 - v) * a.height).floor().clamp(0, a.height - 1);
            final o = (py * a.width + px) * 3;
            expect(a.rgb.sublist(o, o + 3), [255, 0, 0], reason: 't=$t k=$k');
          }
        }
        // All pixels of occupied cells are red.
        final perRow = a.width ~/ 4;
        for (var t = 0; t < n; t++) {
          final x0 = (t % perRow) * 4, y0 = (t ~/ perRow) * 4;
          for (var py = 0; py < 4; py++) {
            for (var px = 0; px < 4; px++) {
              final o = ((y0 + py) * a.width + x0 + px) * 3;
              expect(a.rgb.sublist(o, o + 3), [255, 0, 0]);
            }
          }
        }
      });
    }

    test('cells are disjoint between triangles', () {
      final a = bakeAtlas(mesh(50));
      final cells = <String>{};
      for (var t = 0; t < 50; t++) {
        final u = a.uvs[t * 6], v = a.uvs[t * 6 + 1];
        cells.add('${(u * a.width) ~/ 4},${((1 - v) * a.height) ~/ 4}');
      }
      expect(cells.length, 50);
    });

    test('gradient interpolates vertex colors', () {
      final m = TriMesh(
        Float32List(9),
        Uint8List.fromList([255, 0, 0, 0, 255, 0, 0, 0, 255]),
        Uint32List.fromList([0, 1, 2]),
      );
      final a = bakeAtlas(m, cell: 8);
      expect(a.width, 8);
      expect(a.rgb.sublist(0, 3), [255, 0, 0]); // corner A
      final b = (0 * 8 + 7) * 3;
      expect(a.rgb.sublist(b, b + 3), [0, 255, 0]); // corner B
      final c = (7 * 8 + 0) * 3;
      expect(a.rgb.sublist(c, c + 3), [0, 0, 255]); // corner C
    });

    test('empty mesh yields valid atlas', () {
      final a = bakeAtlas(TriMesh(Float32List(0), Uint8List(0), Uint32List(0)));
      expect(a.uvs, isEmpty);
      expect(a.width, greaterThan(0));
      expect(a.height, greaterThan(0));
    });

    test('maxSize is respected and toPng decodes', () {
      final a = bakeAtlas(mesh(5000), maxSize: 128);
      expect(a.width, lessThanOrEqualTo(128));
      expect(a.height, lessThanOrEqualTo(128 * 4));
      final png = a.toPng();
      final chunks = parseChunks(png);
      expect(chunks.every((c) => c.crcOk), true);
    });
  });
}
