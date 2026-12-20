import 'dart:convert';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:flutter_test/flutter_test.dart';
import 'package:scanforge/core/geometry.dart';
import 'package:scanforge/export/exporters.dart';
import 'package:scanforge/storage/ply_reader.dart';

PointCloud makeCloud(int n) {
  final c = PointCloud(capacity: 4);
  final r = math.Random(3);
  for (var i = 0; i < n; i++) {
    c.add(
      r.nextDouble() * 4 - 2,
      r.nextDouble() * 2.6,
      r.nextDouble() * 3 - 1.5,
      r.nextInt(256),
      r.nextInt(256),
      r.nextInt(256),
      0.001 + r.nextDouble() * 0.02,
    );
  }
  return c;
}

/// A grid-ish mesh of [n] well-formed triangles (not degenerate).
TriMesh makeMesh(int n) {
  final v = Float32List(n * 3 * 3);
  final col = Uint8List(n * 3 * 3);
  final idx = Uint32List(n * 3);
  final r = math.Random(5);
  for (var t = 0; t < n; t++) {
    final ox = r.nextDouble() * 3, oy = r.nextDouble() * 2, oz = r.nextDouble();
    final pts = [
      [ox, oy, oz],
      [ox + 0.3, oy, oz + 0.05],
      [ox, oy + 0.25, oz + 0.1],
    ];
    for (var k = 0; k < 3; k++) {
      final vi = t * 3 + k;
      v[vi * 3] = pts[k][0];
      v[vi * 3 + 1] = pts[k][1];
      v[vi * 3 + 2] = pts[k][2];
      col[vi * 3] = r.nextInt(256);
      col[vi * 3 + 1] = r.nextInt(256);
      col[vi * 3 + 2] = r.nextInt(256);
      idx[vi] = vi;
    }
  }
  return TriMesh(v, col, idx);
}

int headerLength(Uint8List b) {
  final s = latin1.decode(b.sublist(0, math.min(b.length, 2000)));
  final i = s.indexOf('end_header\n');
  return i + 'end_header\n'.length;
}

class Dxf {
  Dxf(this.pairs);
  final List<MapEntry<int, String>> pairs;

  static Dxf parse(String s) {
    final lines = s.split('\n');
    if (lines.last.isEmpty) lines.removeLast();
    expect(lines.length.isEven, isTrue, reason: 'DXF must be code/value pairs');
    final out = <MapEntry<int, String>>[];
    for (var i = 0; i < lines.length; i += 2) {
      out.add(MapEntry(int.parse(lines[i].trim()), lines[i + 1]));
    }
    return Dxf(out);
  }

  List<String> get sections {
    final r = <String>[];
    for (var i = 0; i + 1 < pairs.length; i++) {
      if (pairs[i].key == 0 &&
          pairs[i].value == 'SECTION' &&
          pairs[i + 1].key == 2) {
        r.add(pairs[i + 1].value);
      }
    }
    return r;
  }

  /// Pairs between SECTION name and its ENDSEC.
  List<MapEntry<int, String>> section(String name) {
    final start = pairs.indexWhere((p) => p.key == 2 && p.value == name);
    final end = pairs.indexWhere(
      (p) => p.key == 0 && p.value == 'ENDSEC',
      start,
    );
    return pairs.sublist(start + 1, end);
  }

  /// Entities as list of code->values maps; entity type under key 0.
  List<Map<int, List<String>>> get entities {
    final res = <Map<int, List<String>>>[];
    for (final p in section('ENTITIES')) {
      if (p.key == 0) {
        res.add({
          0: [p.value],
        });
      } else {
        res.last.putIfAbsent(p.key, () => []).add(p.value);
      }
    }
    return res;
  }

  Set<String> get layerNames {
    final s = section('TABLES');
    final names = <String>{};
    var inLayerTable = false;
    var inLayer = false;
    for (var i = 0; i < s.length; i++) {
      final p = s[i];
      if (p.key == 0 && p.value == 'TABLE') {
        inLayerTable = s[i + 1].key == 2 && s[i + 1].value == 'LAYER';
        inLayer = false;
      } else if (p.key == 0 && p.value == 'ENDTAB') {
        inLayerTable = false;
      } else if (inLayerTable && p.key == 0 && p.value == 'LAYER') {
        inLayer = true;
      } else if (inLayerTable && inLayer && p.key == 2) {
        names.add(p.value);
        inLayer = false;
      }
    }
    return names;
  }

  String headerVar(String name) {
    final h = section('HEADER');
    final i = h.indexWhere((p) => p.key == 9 && p.value == name);
    return h[i + 1].value;
  }
}

void main() {
  group('PLY binary', () {
    for (final sigma in [false, true]) {
      test('point cloud round trip includeSigma=$sigma', () {
        final cloud = makeCloud(137);
        final bytes = exportPlyBinary(cloud, includeSigma: sigma);
        final hl = headerLength(bytes);
        final header = latin1.decode(bytes.sublist(0, hl));
        expect(
          header.startsWith('ply\nformat binary_little_endian 1.0\n'),
          true,
        );
        expect(header, contains('element vertex 137\n'));
        expect(header.contains('property float sigma'), sigma);
        expect(header.contains('element face'), false);
        final stride = sigma ? 19 : 15;
        expect(bytes.length, hl + 137 * stride);

        final ply = readPly(bytes);
        expect(ply.positions, cloud.positions);
        expect(ply.colors, cloud.colors);
        expect(ply.faces, isNull);
        if (sigma) {
          expect(ply.sigmas, cloud.sigmas);
        } else {
          expect(ply.sigmas, isNull);
        }
      });
    }

    test('empty cloud', () {
      final bytes = exportPlyBinary(PointCloud());
      expect(bytes.length, headerLength(bytes));
      final ply = readPly(bytes);
      expect(ply.positions, isEmpty);
    });

    test('mesh round trip, length == header + n*15 + faces*13', () {
      final mesh = makeMesh(40);
      final bytes = exportPlyBinary(PointCloud(), mesh: mesh);
      final hl = headerLength(bytes);
      final header = latin1.decode(bytes.sublist(0, hl));
      expect(header, contains('element vertex ${mesh.vertexCount}\n'));
      expect(header, contains('element face 40\n'));
      expect(header, contains('property list uchar int vertex_indices'));
      expect(bytes.length, hl + mesh.vertexCount * 15 + 40 * 13);
      final ply = readPly(bytes);
      expect(ply.positions, mesh.vertices);
      expect(ply.colors, mesh.colors);
      expect(ply.faces, mesh.indices);
    });

    test('mesh with includeSigma does not emit sigma (mesh has none)', () {
      final mesh = makeMesh(3);
      final bytes = exportPlyBinary(
        PointCloud(),
        mesh: mesh,
        includeSigma: true,
      );
      final hl = headerLength(bytes);
      expect(latin1.decode(bytes.sublist(0, hl)).contains('sigma'), false);
      expect(bytes.length, hl + mesh.vertexCount * 15 + 3 * 13);
      expect(readPly(bytes).faces, mesh.indices);
    });
  });

  group('PLY ascii', () {
    test('round trip', () {
      final cloud = makeCloud(60);
      final s = exportPlyAscii(cloud);
      expect(
        s
            .split('\n')
            .where((l) => !l.startsWith('comment'))
            .any((l) => l.contains(',')),
        false,
      );
      final ply = readPly(Uint8List.fromList(utf8.encode(s)));
      expect(ply.positions.length, 180);
      expect(ply.colors, cloud.colors);
      for (var i = 0; i < 180; i++) {
        expect(ply.positions[i], closeTo(cloud.positions[i], 1e-6));
      }
    });
  });

  group('XYZ / PTS', () {
    test('line counts and fields', () {
      final cloud = makeCloud(25);
      final xyz = exportXyz(cloud);
      final lines = xyz.trim().split('\n');
      expect(lines.length, 25);
      for (final l in lines) {
        expect(l.split(' ').length, 6);
        expect(l.contains(','), false);
      }
      final pts = exportPts(cloud);
      final pl = pts.trim().split('\n');
      expect(pl.first, '25');
      expect(pl.length, 26);
      for (final l in pl.skip(1)) {
        final f = l.split(' ');
        expect(f.length, 7);
        final inten = int.parse(f[3]);
        expect(inten, inInclusiveRange(-1024, 2040 - 1024 + 1));
      }
    });

    test('empty cloud', () {
      expect(exportXyz(PointCloud()), '');
      expect(exportPts(PointCloud()), '0\n');
    });
  });

  group('STL binary', () {
    test('size, header, unit normals', () {
      final mesh = makeMesh(50);
      final b = exportStlBinary(mesh);
      expect(b.length, 84 + 50 * 50);
      expect(latin1.decode(b.sublist(0, 5)).toLowerCase(), isNot('solid'));
      final bd = ByteData.sublistView(b);
      expect(bd.getUint32(80, Endian.little), 50);
      for (var t = 0; t < 50; t++) {
        final o = 84 + t * 50;
        final nx = bd.getFloat32(o, Endian.little),
            ny = bd.getFloat32(o + 4, Endian.little),
            nz = bd.getFloat32(o + 8, Endian.little);
        expect(math.sqrt(nx * nx + ny * ny + nz * nz), closeTo(1, 1e-5));
        expect(bd.getUint16(o + 48, Endian.little), 0);
      }
    });

    test('Z-up conversion maps Y-up (0,1,0) to (0,0,1)', () {
      final mesh = TriMesh(
        Float32List.fromList([0, 1, 0, 1, 1, 0, 0, 1, 1]),
        Uint8List(9),
        Uint32List.fromList([0, 1, 2]),
      );
      final bd = ByteData.sublistView(exportStlBinary(mesh));
      // first vertex at 84 + 12
      expect(bd.getFloat32(96, Endian.little), closeTo(0, 1e-6));
      expect(bd.getFloat32(100, Endian.little), closeTo(0, 1e-6));
      expect(bd.getFloat32(104, Endian.little), closeTo(1, 1e-6));
      // Input (0,1,1) -> (0,-1,1)
      expect(bd.getFloat32(120, Endian.little), closeTo(0, 1e-6));
      expect(bd.getFloat32(124, Endian.little), closeTo(-1, 1e-6));
      expect(bd.getFloat32(128, Endian.little), closeTo(1, 1e-6));
    });

    test('zUp=false keeps coordinates', () {
      final mesh = TriMesh(
        Float32List.fromList([0, 1, 0, 1, 1, 0, 0, 1, 1]),
        Uint8List(9),
        Uint32List.fromList([0, 1, 2]),
      );
      final bd = ByteData.sublistView(exportStlBinary(mesh, zUp: false));
      expect(bd.getFloat32(100, Endian.little), closeTo(1, 1e-6));
      expect(bd.getFloat32(104, Endian.little), closeTo(0, 1e-6));
    });

    test('Z-up conversion preserves triangle winding (normal rotates too)', () {
      // Triangle in XZ plane at y=1 with normal +Y (CCW seen from above).
      final mesh = TriMesh(
        Float32List.fromList([0, 1, 0, 0, 1, 1, 1, 1, 0]),
        Uint8List(9),
        Uint32List.fromList([0, 1, 2]),
      );
      final up = ByteData.sublistView(exportStlBinary(mesh, zUp: false));
      final z = ByteData.sublistView(exportStlBinary(mesh));
      expect(up.getFloat32(88, Endian.little), closeTo(1, 1e-5)); // +Y
      expect(z.getFloat32(92, Endian.little), closeTo(1, 1e-5)); // +Z
    });
  });

  group('OBJ', () {
    for (final withUv in [false, true]) {
      test('uvs=$withUv', () {
        final mesh = makeMesh(30);
        final uvs = withUv ? Float32List(30 * 6) : null;
        if (uvs != null) {
          for (var i = 0; i < uvs.length; i++) {
            uvs[i] = (i % 17) / 17.0 + 0.00123;
          }
        }
        final r = exportObj(mesh, uvs: uvs, name: 'room');
        final obj = r['obj']!, mtl = r['mtl']!;
        expect(
          obj
              .split('\n')
              .where((l) => !l.startsWith('#'))
              .any((l) => l.contains(',')),
          false,
        );
        expect(mtl.contains(','), false);
        expect(obj, contains('mtllib room.mtl'));
        final lines = obj.split('\n');
        final nv = lines.where((l) => l.startsWith('v ')).length;
        final nvn = lines.where((l) => l.startsWith('vn ')).length;
        final nvt = lines.where((l) => l.startsWith('vt ')).length;
        final faces = lines.where((l) => l.startsWith('f ')).toList();
        expect(nv, mesh.vertexCount);
        expect(nvn, mesh.vertexCount);
        expect(nvt, withUv ? 3 * 30 : 0);
        expect(faces.length, 30);
        for (final f in faces) {
          final parts = f.substring(2).split(' ');
          expect(parts.length, 3);
          for (final p in parts) {
            final s = p.split('/');
            expect(s.length, 3);
            final vi = int.parse(s[0]), ni = int.parse(s[2]);
            expect(vi, inInclusiveRange(1, nv));
            expect(ni, inInclusiveRange(1, nvn));
            if (withUv) {
              expect(int.parse(s[1]), inInclusiveRange(1, nvt));
            } else {
              expect(s[1], '');
            }
          }
        }
        expect(mtl.contains('map_Kd room_texture.png'), withUv);
        // vertex lines carry 6 numbers
        for (final l in lines.where((l) => l.startsWith('v '))) {
          expect(l.split(' ').length, 7);
        }
      });
    }

    test('vt indices are sequential per triangle corner', () {
      final mesh = makeMesh(4);
      final r = exportObj(mesh, uvs: Float32List(24));
      final faces = r['obj']!.split('\n').where((l) => l.startsWith('f '));
      var expected = 1;
      for (final f in faces) {
        for (final p in f.substring(2).split(' ')) {
          expect(int.parse(p.split('/')[1]), expected++);
        }
      }
    });

    test('Z-up vs Y-up vertices', () {
      final mesh = TriMesh(
        Float32List.fromList([0, 1, 0, 1, 1, 0, 0, 1, 1]),
        Uint8List(9),
        Uint32List.fromList([0, 1, 2]),
      );
      final z = exportObj(mesh)['obj']!.split('\n');
      final y = exportObj(mesh, zUp: false)['obj']!.split('\n');
      expect(
        z
            .firstWhere((l) => l.startsWith('v '))
            .startsWith('v 0.000000 -0.000000'),
        false,
      );
      expect(z.firstWhere((l) => l.startsWith('v ')).split(' ').sublist(1, 4), [
        '0.000000',
        '0.000000',
        '1.000000',
      ]);
      expect(y.firstWhere((l) => l.startsWith('v ')).split(' ').sublist(1, 4), [
        '0.000000',
        '1.000000',
        '0.000000',
      ]);
    });
  });

  group('nearestAci', () {
    test('primary colors', () {
      expect(nearestAci(255, 0, 0), 1);
      expect(nearestAci(255, 255, 0), 2);
      expect(nearestAci(0, 255, 0), 3);
      expect(nearestAci(0, 255, 255), 4);
      expect(nearestAci(0, 0, 255), 5);
      expect(nearestAci(255, 0, 255), 6);
      expect(nearestAci(255, 255, 255), anyOf(7, 255));
    });
    test('always within 1..255', () {
      final r = math.Random(1);
      for (var i = 0; i < 500; i++) {
        final a = nearestAci(r.nextInt(256), r.nextInt(256), r.nextInt(256));
        expect(a, inInclusiveRange(1, 255));
      }
      expect(nearestAci(0, 0, 0), inInclusiveRange(1, 255));
    });
  });

  group('DXF', () {
    final plan = [
      PlanSegment(const Vec3(-2, 0, -1.5), const Vec3(2, 0, -1.5)),
      PlanSegment(const Vec3(2, 0, -1.5), const Vec3(2, 0, 1.5)),
    ];
    final dims = [
      PlanSegment(const Vec3(-2, 0, 0), const Vec3(2, 0, 0), label: 'Width'),
      PlanSegment(
        const Vec3(0, 0, -1.5),
        const Vec3(0, 0, 1.5),
        label: 'Depth',
      ),
    ];

    test('structure and layers', () {
      final cloud = makeCloud(500);
      final mesh = makeMesh(20);
      final s = exportDxf(
        cloud: cloud,
        mesh: mesh,
        plan: plan,
        dimensions: dims,
        dimensionSigma: {dims[0]: 0.002, dims[1]: 0.0015},
      );
      expect(s.contains('\r'), false);
      final d = Dxf.parse(s);
      expect(d.sections, ['HEADER', 'TABLES', 'ENTITIES']);
      expect(d.pairs.last.key, 0);
      expect(d.pairs.last.value, 'EOF');
      expect(d.headerVar(r'$ACADVER'), 'AC1009');
      expect(d.headerVar(r'$INSUNITS'), '6');
      final layers = d.layerNames;
      expect(
        layers,
        containsAll(['SCAN_POINTS', 'SCAN_MESH', 'PLAN', 'DIMENSIONS']),
      );
      final ents = d.entities;
      for (final e in ents) {
        expect(layers, contains(e[8]!.single), reason: '${e[0]}');
      }
      expect(ents.where((e) => e[0]!.single == '3DFACE').length, 20);
      expect(ents.where((e) => e[0]!.single == 'POINT').length, 500);
      expect(ents.where((e) => e[0]!.single == 'LINE').length, 4);
      expect(ents.where((e) => e[0]!.single == 'TEXT').length, 2);
      for (final e in ents) {
        final c = e[62];
        if (c != null) {
          expect(int.parse(c.single), inInclusiveRange(1, 255));
        }
      }
      for (final e in ents.where((e) => e[0]!.single == '3DFACE')) {
        for (final code in [10, 11, 12, 13, 20, 21, 22, 23, 30, 31, 32, 33]) {
          expect(e[code], isNotNull, reason: 'code $code');
          expect(double.tryParse(e[code]!.single), isNotNull);
        }
        // 4th corner duplicates the 3rd for triangles
        expect(e[12], e[13]);
        expect(e[22], e[23]);
        expect(e[32], e[33]);
      }
    });

    test('LAYER table count matches declared layers', () {
      final d = Dxf.parse(exportDxf(cloud: makeCloud(3)));
      final s = d.section('TABLES');
      final i = s.indexWhere((p) => p.key == 2 && p.value == 'LAYER');
      expect(int.parse(s[i + 1].value), d.layerNames.length);
    });

    test('maxPoints limits POINT count', () {
      final cloud = makeCloud(1000);
      for (final mp in [10, 99, 100, 333, 999, 1000, 5000]) {
        final d = Dxf.parse(exportDxf(cloud: cloud, maxPoints: mp));
        final n = d.entities.where((e) => e[0]!.single == 'POINT').length;
        expect(n, lessThanOrEqualTo(mp), reason: 'maxPoints=$mp');
        if (mp < 1000) expect(n, greaterThan(mp ~/ 2), reason: 'maxPoints=$mp');
      }
    });

    test('Z-up in DXF points', () {
      final c = PointCloud()..add(1, 2, 3, 255, 0, 0, 0.01);
      final e = Dxf.parse(exportDxf(cloud: c)).entities.single;
      expect(double.parse(e[10]!.single), closeTo(1, 1e-6));
      expect(double.parse(e[20]!.single), closeTo(-3, 1e-6));
      expect(double.parse(e[30]!.single), closeTo(2, 1e-6));
      expect(e[62]!.single, '1');
    });

    test('empty export still valid', () {
      final d = Dxf.parse(exportDxf());
      expect(d.sections, ['HEADER', 'TABLES', 'ENTITIES']);
      expect(d.entities, isEmpty);
    });

    test('dimension TEXT with sigma uses %%p and no unicode', () {
      final s = exportDxf(dimensions: dims, dimensionSigma: {dims[0]: 0.002});
      expect(s.contains('±'), false);
      final texts = Dxf.parse(s).entities
          .where((e) => e[0]!.single == 'TEXT')
          .map((e) => e[1]!.single)
          .toList();
      expect(texts[0], 'Width: 4.000 m %%p4.0 mm');
      expect(texts[1], 'Depth: 3.000 m');
      expect(texts[1].contains('%%p'), false);
    });

    test('sub-metre dimension prints mm', () {
      final seg = PlanSegment(const Vec3(0, 0, 0), const Vec3(0.25, 0, 0));
      final s = exportDxf(dimensions: [seg], dimensionSigma: {seg: 0.001});
      final t = Dxf.parse(s).entities.firstWhere((e) => e[0]!.single == 'TEXT');
      expect(t[1]!.single, '250.0 mm %%p2.0 mm');
    });

    // Contract: callers pass geometry already in export units (the export
    // service pre-scales everything); unitsPerMeter sets \$INSUNITS and lets
    // labels be printed back in metric-readable form.
    test('unitsPerMeter=1000: INSUNITS 4, labels show correct values', () {
      final mm = [
        for (final d in dims)
          PlanSegment(d.a * 1000, d.b * 1000, label: d.label),
      ];
      final s = exportDxf(
        dimensions: mm,
        dimensionSigma: {mm[0]: 2.0}, // 2 mm 1-sigma, in export units
        unitsPerMeter: 1000,
      );
      final d = Dxf.parse(s);
      expect(d.headerVar(r'$INSUNITS'), '4');
      final texts = d.entities
          .where((e) => e[0]!.single == 'TEXT')
          .map((e) => e[1]!.single)
          .toList();
      expect(texts[0], 'Width: 4.000 m %%p4.0 mm');
      expect(texts[1], 'Depth: 3.000 m');
    });

    test(
      'unitsPerMeter=1000: pre-scaled coordinates are written unchanged',
      () {
        final seg = PlanSegment(const Vec3(0, 0, 0), const Vec3(2000, 0, 0));
        final d = Dxf.parse(exportDxf(plan: [seg], unitsPerMeter: 1000));
        final line = d.entities.single;
        expect(double.parse(line[11]!.single), closeTo(2000, 1e-3));
      },
    );
  });
}
