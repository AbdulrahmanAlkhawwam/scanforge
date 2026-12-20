import 'dart:convert';
import 'dart:math' as math;
import 'dart:typed_data';

import '../core/geometry.dart';

/// Locale-independent number formatting (always '.' decimal separator).
String _f(double v, [int digits = 6]) {
  if (v.isNaN || v.isInfinite) return '0';
  final s = v.toStringAsFixed(digits);
  return s == '-0.${'0' * digits}' ? '0.${'0' * digits}' : s;
}

// ---------------------------------------------------------------- PLY

/// Binary little-endian PLY with xyz float + rgb uchar (+ optional faces).
Uint8List exportPlyBinary(
  PointCloud cloud, {
  TriMesh? mesh,
  bool includeSigma = false,
}) {
  final useMesh = mesh != null;
  final n = useMesh ? mesh.vertexCount : cloud.length;
  final pos = useMesh ? mesh.vertices : cloud.positions;
  final col = useMesh ? mesh.colors : cloud.colors;
  final header = StringBuffer()
    ..write('ply\n')
    ..write('format binary_little_endian 1.0\n')
    ..write('comment ScanForge export, units: meters\n')
    ..write('element vertex $n\n')
    ..write('property float x\nproperty float y\nproperty float z\n')
    ..write('property uchar red\nproperty uchar green\nproperty uchar blue\n');
  final withSigma = includeSigma && !useMesh;
  if (withSigma) header.write('property float sigma\n');
  if (useMesh) {
    header
      ..write('element face ${mesh.triangleCount}\n')
      ..write('property list uchar int vertex_indices\n');
  }
  header.write('end_header\n');
  final h = ascii.encode(header.toString());
  final faceBytes = useMesh ? mesh.triangleCount * 13 : 0;
  final stride = withSigma ? 19 : 15;
  final out = Uint8List(h.length + n * stride + faceBytes);
  out.setRange(0, h.length, h);
  final bd = ByteData.sublistView(out);
  var o = h.length;
  for (var i = 0; i < n; i++) {
    bd.setFloat32(o, pos[i * 3], Endian.little);
    bd.setFloat32(o + 4, pos[i * 3 + 1], Endian.little);
    bd.setFloat32(o + 8, pos[i * 3 + 2], Endian.little);
    out[o + 12] = col[i * 3];
    out[o + 13] = col[i * 3 + 1];
    out[o + 14] = col[i * 3 + 2];
    if (withSigma) bd.setFloat32(o + 15, cloud.sigma(i), Endian.little);
    o += stride;
  }
  if (useMesh) {
    final idx = mesh.indices;
    for (var t = 0; t < mesh.triangleCount; t++) {
      out[o] = 3;
      bd.setInt32(o + 1, idx[t * 3], Endian.little);
      bd.setInt32(o + 5, idx[t * 3 + 1], Endian.little);
      bd.setInt32(o + 9, idx[t * 3 + 2], Endian.little);
      o += 13;
    }
  }
  return out;
}

String exportPlyAscii(PointCloud cloud) {
  final sb = StringBuffer()
    ..write('ply\nformat ascii 1.0\ncomment ScanForge export, units: meters\n')
    ..write('element vertex ${cloud.length}\n')
    ..write('property float x\nproperty float y\nproperty float z\n')
    ..write('property uchar red\nproperty uchar green\nproperty uchar blue\n')
    ..write('end_header\n');
  final c = cloud.colors;
  for (var i = 0; i < cloud.length; i++) {
    sb.write(
      '${_f(cloud.x(i))} ${_f(cloud.y(i))} ${_f(cloud.z(i))} '
      '${c[i * 3]} ${c[i * 3 + 1]} ${c[i * 3 + 2]}\n',
    );
  }
  return sb.toString();
}

// ---------------------------------------------------------------- XYZ / PTS

/// "x y z r g b" per line — readable by CloudCompare, ReCap, MeshLab.
String exportXyz(PointCloud cloud) {
  final sb = StringBuffer();
  final c = cloud.colors;
  for (var i = 0; i < cloud.length; i++) {
    sb.write(
      '${_f(cloud.x(i))} ${_f(cloud.y(i))} ${_f(cloud.z(i))} '
      '${c[i * 3]} ${c[i * 3 + 1]} ${c[i * 3 + 2]}\n',
    );
  }
  return sb.toString();
}

/// Leica PTS: count line then "x y z intensity r g b".
String exportPts(PointCloud cloud) {
  final sb = StringBuffer('${cloud.length}\n');
  final c = cloud.colors;
  for (var i = 0; i < cloud.length; i++) {
    final r = c[i * 3], g = c[i * 3 + 1], b = c[i * 3 + 2];
    final intensity = ((0.299 * r + 0.587 * g + 0.114 * b) * 8).round() - 1024;
    sb.write(
      '${_f(cloud.x(i))} ${_f(cloud.y(i))} ${_f(cloud.z(i))} '
      '$intensity $r $g $b\n',
    );
  }
  return sb.toString();
}

// ---------------------------------------------------------------- OBJ

/// Wavefront OBJ with vertex colors ("v x y z r g b") and normals.
/// Returns {'obj': ..., 'mtl': ...}. Coordinates are converted to Z-up
/// (3ds Max / AutoCAD convention) when [zUp] is true.
Map<String, String> exportObj(
  TriMesh mesh, {
  String name = 'scan',
  bool zUp = true,
  Float32List? uvs,
}) {
  final normals = computeVertexNormals(mesh);
  final obj = StringBuffer()
    ..write(
      '# ScanForge OBJ export, units: meters${zUp ? ', Z-up' : ', Y-up'}\n',
    )
    ..write('mtllib $name.mtl\n')
    ..write('o $name\n');
  final v = mesh.vertices, c = mesh.colors;
  for (var i = 0; i < mesh.vertexCount; i++) {
    final p = _axis(v[i * 3], v[i * 3 + 1], v[i * 3 + 2], zUp);
    obj.write(
      'v ${_f(p.x)} ${_f(p.y)} ${_f(p.z)} '
      '${_f(c[i * 3] / 255, 4)} ${_f(c[i * 3 + 1] / 255, 4)} ${_f(c[i * 3 + 2] / 255, 4)}\n',
    );
  }
  for (var i = 0; i < mesh.vertexCount; i++) {
    final n = _axis(
      normals[i * 3],
      normals[i * 3 + 1],
      normals[i * 3 + 2],
      zUp,
    );
    obj.write('vn ${_f(n.x, 5)} ${_f(n.y, 5)} ${_f(n.z, 5)}\n');
  }
  if (uvs != null) {
    for (var i = 0; i < uvs.length; i += 2) {
      obj.write('vt ${_f(uvs[i])} ${_f(uvs[i + 1])}\n');
    }
  }
  obj.write('usemtl scan_material\ns 1\n');
  final idx = mesh.indices;
  for (var t = 0; t < mesh.triangleCount; t++) {
    final a = idx[t * 3] + 1, b = idx[t * 3 + 1] + 1, d = idx[t * 3 + 2] + 1;
    if (uvs != null) {
      final u = t * 3 + 1;
      obj.write('f $a/$u/$a $b/${u + 1}/$b $d/${u + 2}/$d\n');
    } else {
      obj.write('f $a//$a $b//$b $d//$d\n');
    }
  }
  final mtl =
      '# ScanForge material\n'
      'newmtl scan_material\n'
      'Ka 1.0 1.0 1.0\nKd 1.0 1.0 1.0\nKs 0.0 0.0 0.0\nd 1.0\nillum 1\n'
      '${uvs != null ? 'map_Kd ${name}_texture.png\n' : ''}';
  return {'obj': obj.toString(), 'mtl': mtl};
}

Vec3 _axis(double x, double y, double z, bool zUp) =>
    zUp ? Vec3(x, -z, y) : Vec3(x, y, z); // Y-up (AR) -> Z-up, right-handed

Float32List computeVertexNormals(TriMesh mesh) {
  final n = Float32List(mesh.vertices.length);
  final v = mesh.vertices, idx = mesh.indices;
  for (var t = 0; t < mesh.triangleCount; t++) {
    final a = idx[t * 3], b = idx[t * 3 + 1], c = idx[t * 3 + 2];
    final pa = Vec3(v[a * 3], v[a * 3 + 1], v[a * 3 + 2]);
    final fn = (Vec3(v[b * 3], v[b * 3 + 1], v[b * 3 + 2]) - pa).cross(
      Vec3(v[c * 3], v[c * 3 + 1], v[c * 3 + 2]) - pa,
    );
    for (final k in [a, b, c]) {
      n[k * 3] += fn.x;
      n[k * 3 + 1] += fn.y;
      n[k * 3 + 2] += fn.z;
    }
  }
  for (var i = 0; i < n.length; i += 3) {
    final l = math.sqrt(
      n[i] * n[i] + n[i + 1] * n[i + 1] + n[i + 2] * n[i + 2],
    );
    if (l > 0) {
      n[i] /= l;
      n[i + 1] /= l;
      n[i + 2] /= l;
    }
  }
  return n;
}

// ---------------------------------------------------------------- STL

Uint8List exportStlBinary(TriMesh mesh, {bool zUp = true}) {
  final t = mesh.triangleCount;
  final out = Uint8List(84 + t * 50);
  final header = ascii.encode('ScanForge binary STL, units: meters');
  out.setRange(0, header.length, header);
  final bd = ByteData.sublistView(out);
  bd.setUint32(80, t, Endian.little);
  final v = mesh.vertices, idx = mesh.indices;
  var o = 84;
  for (var i = 0; i < t; i++) {
    final ps = [
      for (var k = 0; k < 3; k++)
        _axis(
          v[idx[i * 3 + k] * 3],
          v[idx[i * 3 + k] * 3 + 1],
          v[idx[i * 3 + k] * 3 + 2],
          zUp,
        ),
    ];
    final nrm = (ps[1] - ps[0]).cross(ps[2] - ps[0]).normalized();
    for (final p in [nrm, ...ps]) {
      bd.setFloat32(o, p.x, Endian.little);
      bd.setFloat32(o + 4, p.y, Endian.little);
      bd.setFloat32(o + 8, p.z, Endian.little);
      o += 12;
    }
    bd.setUint16(o, 0, Endian.little);
    o += 2;
  }
  return out;
}

// ---------------------------------------------------------------- DXF (R12)

/// Line segment on the floor plan, in world meters (X, Z horizontal plane).
class PlanSegment {
  const PlanSegment(this.a, this.b, {this.label});
  final Vec3 a, b;
  final String? label;
  double get length => (b - a).length;
}

/// AutoCAD DXF R12 (AC1009) ASCII. World Y-up is converted to CAD Z-up.
/// All geometry (cloud, mesh, plan, dimensions, sigmas) must already be in
/// export units; [unitsPerMeter] (1 = m, 1000 = mm) sets `$INSUNITS` and is
/// used to print dimension labels as readable metric lengths.
/// Layers: SCAN_POINTS (POINT), SCAN_MESH (3DFACE), PLAN (POLYLINE/LINE),
/// DIMENSIONS (TEXT with measured lengths ± uncertainty).
String exportDxf({
  PointCloud? cloud,
  TriMesh? mesh,
  List<PlanSegment> plan = const [],
  List<PlanSegment> dimensions = const [],
  Map<PlanSegment, double> dimensionSigma = const {},
  int maxPoints = 200000,
  double unitsPerMeter = 1.0,
}) {
  final sb = StringBuffer();
  void g(int code, Object value) {
    sb
      ..write(code)
      ..write('\n')
      ..write(value is double ? _f(value) : value)
      ..write('\n');
  }

  final bounds = Aabb.empty();
  void inc(Vec3 p) => bounds.include(p.x, p.y, p.z);
  Vec3 cad(double x, double y, double z) => _axis(x, y, z, true);
  if (cloud != null) {
    for (var i = 0; i < cloud.length; i++) {
      inc(cad(cloud.x(i), cloud.y(i), cloud.z(i)));
    }
  }
  if (mesh != null) {
    final v = mesh.vertices;
    for (var i = 0; i < mesh.vertexCount; i++) {
      inc(cad(v[i * 3], v[i * 3 + 1], v[i * 3 + 2]));
    }
  }
  for (final s in [...plan, ...dimensions]) {
    inc(cad(s.a.x, s.a.y, s.a.z));
    inc(cad(s.b.x, s.b.y, s.b.z));
  }
  if (bounds.isEmpty) bounds.include(0, 0, 0);

  // HEADER
  g(0, 'SECTION');
  g(2, 'HEADER');
  g(9, r'$ACADVER');
  g(1, 'AC1009');
  g(9, r'$INSUNITS');
  g(70, unitsPerMeter == 1000 ? 4 : 6); // 4 = mm, 6 = m
  g(9, r'$EXTMIN');
  g(10, bounds.minX);
  g(20, bounds.minY);
  g(30, bounds.minZ);
  g(9, r'$EXTMAX');
  g(10, bounds.maxX);
  g(20, bounds.maxY);
  g(30, bounds.maxZ);
  g(0, 'ENDSEC');

  // TABLES
  const layers = {'SCAN_POINTS': 7, 'SCAN_MESH': 8, 'PLAN': 1, 'DIMENSIONS': 3};
  g(0, 'SECTION');
  g(2, 'TABLES');
  g(0, 'TABLE');
  g(2, 'LTYPE');
  g(70, 1);
  g(0, 'LTYPE');
  g(2, 'CONTINUOUS');
  g(70, 0);
  g(3, 'Solid line');
  g(72, 65);
  g(73, 0);
  g(40, 0.0);
  g(0, 'ENDTAB');
  g(0, 'TABLE');
  g(2, 'LAYER');
  g(70, layers.length);
  layers.forEach((name, color) {
    g(0, 'LAYER');
    g(2, name);
    g(70, 0);
    g(62, color);
    g(6, 'CONTINUOUS');
  });
  g(0, 'ENDTAB');
  g(0, 'ENDSEC');

  // ENTITIES
  g(0, 'SECTION');
  g(2, 'ENTITIES');
  if (cloud != null) {
    final step = math.max(1, (cloud.length / maxPoints).ceil());
    final c = cloud.colors;
    for (var i = 0; i < cloud.length; i += step) {
      final p = cad(cloud.x(i), cloud.y(i), cloud.z(i));
      g(0, 'POINT');
      g(8, 'SCAN_POINTS');
      g(62, nearestAci(c[i * 3], c[i * 3 + 1], c[i * 3 + 2]));
      g(10, p.x);
      g(20, p.y);
      g(30, p.z);
    }
  }
  if (mesh != null) {
    final v = mesh.vertices, idx = mesh.indices, c = mesh.colors;
    for (var t = 0; t < mesh.triangleCount; t++) {
      final ia = idx[t * 3];
      final ps = [
        for (var k = 0; k < 3; k++)
          cad(
            v[idx[t * 3 + k] * 3],
            v[idx[t * 3 + k] * 3 + 1],
            v[idx[t * 3 + k] * 3 + 2],
          ),
      ];
      g(0, '3DFACE');
      g(8, 'SCAN_MESH');
      g(62, nearestAci(c[ia * 3], c[ia * 3 + 1], c[ia * 3 + 2]));
      for (var k = 0; k < 4; k++) {
        final p = ps[math.min(k, 2)];
        g(10 + k, p.x);
        g(20 + k, p.y);
        g(30 + k, p.z);
      }
    }
  }
  for (final s in plan) {
    final a = cad(s.a.x, s.a.y, s.a.z), b = cad(s.b.x, s.b.y, s.b.z);
    g(0, 'LINE');
    g(8, 'PLAN');
    g(10, a.x);
    g(20, a.y);
    g(30, a.z);
    g(11, b.x);
    g(21, b.y);
    g(31, b.z);
  }
  for (final s in dimensions) {
    final a = cad(s.a.x, s.a.y, s.a.z), b = cad(s.b.x, s.b.y, s.b.z);
    g(0, 'LINE');
    g(8, 'DIMENSIONS');
    g(10, a.x);
    g(20, a.y);
    g(30, a.z);
    g(11, b.x);
    g(21, b.y);
    g(31, b.z);
    final mid = (a + b) * 0.5;
    final sigma = dimensionSigma[s];
    final text =
        '${s.label != null ? '${s.label}: ' : ''}${formatLength(s.length / unitsPerMeter)}'
        '${sigma != null ? ' ±${formatLength(2 * sigma / unitsPerMeter)}' : ''}';
    g(0, 'TEXT');
    g(8, 'DIMENSIONS');
    g(10, mid.x);
    g(20, mid.y);
    g(30, mid.z);
    g(40, math.max(0.02 * unitsPerMeter, s.length * 0.04));
    g(1, _dxfText(text));
  }
  g(0, 'ENDSEC');
  g(0, 'EOF');
  return sb.toString();
}

String _dxfText(String s) =>
    s.replaceAll('±', '%%p').replaceAll(RegExp(r'[\r\n]'), ' ');

String formatLength(double meters) {
  if (meters.abs() < 1) return '${(meters * 1000).toStringAsFixed(1)} mm';
  return '${meters.toStringAsFixed(3)} m';
}

/// Nearest AutoCAD Color Index (1..255) for an sRGB color.
int nearestAci(int r, int g, int b) {
  var best = 7, bestD = 1 << 30;
  for (var i = 1; i < 256; i++) {
    final c = _aci[i];
    final dr = r - c[0], dg = g - c[1], db = b - c[2];
    final d = 2 * dr * dr + 4 * dg * dg + 3 * db * db;
    if (d < bestD) {
      bestD = d;
      best = i;
    }
  }
  return best;
}

final List<List<int>> _aci = _buildAci();

List<List<int>> _buildAci() {
  final t = List<List<int>>.filled(256, const [0, 0, 0]);
  const base = [
    [0, 0, 0],
    [255, 0, 0],
    [255, 255, 0],
    [0, 255, 0],
    [0, 255, 255],
    [0, 0, 255],
    [255, 0, 255],
    [255, 255, 255],
    [128, 128, 128],
    [192, 192, 192],
  ];
  for (var i = 0; i < 10; i++) {
    t[i] = base[i];
  }
  // 10..249: 24 hues x 10 shades (5 brightness levels, full/half saturation).
  const brightness = [1.0, 0.65, 0.5, 0.3, 0.15];
  for (var i = 10; i < 250; i++) {
    final hue = ((i - 10) ~/ 10) * 15.0;
    final k = (i - 10) % 10;
    final v = brightness[k ~/ 2];
    final s = k.isEven ? 1.0 : 0.5;
    t[i] = _hsv(hue, s, v);
  }
  // 250..255: grays.
  const grays = [51, 91, 132, 173, 214, 255];
  for (var i = 0; i < 6; i++) {
    t[250 + i] = [grays[i], grays[i], grays[i]];
  }
  return t;
}

List<int> _hsv(double h, double s, double v) {
  final c = v * s, x = c * (1 - ((h / 60) % 2 - 1).abs()), m = v - c;
  late double r, g, b;
  if (h < 60) {
    r = c;
    g = x;
    b = 0;
  } else if (h < 120) {
    r = x;
    g = c;
    b = 0;
  } else if (h < 180) {
    r = 0;
    g = c;
    b = x;
  } else if (h < 240) {
    r = 0;
    g = x;
    b = c;
  } else if (h < 300) {
    r = x;
    g = 0;
    b = c;
  } else {
    r = c;
    g = 0;
    b = x;
  }
  return [
    ((r + m) * 255).round(),
    ((g + m) * 255).round(),
    ((b + m) * 255).round(),
  ];
}
