import 'dart:convert';
import 'dart:typed_data';

import '../core/geometry.dart';

class PlyData {
  PlyData(this.positions, this.colors, this.sigmas, this.faces);
  final Float32List positions;
  final Uint8List colors;
  final Float32List? sigmas;
  final Uint32List? faces;

  PointCloud toCloud({double defaultSigma = 0.01}) => PointCloud.fromLists(
    Float32List.fromList(positions),
    Uint8List.fromList(colors),
    sigmas != null
        ? Float32List.fromList(sigmas!)
        : (Float32List(positions.length ~/ 3)
            ..fillRange(0, positions.length ~/ 3, defaultSigma)),
  );

  TriMesh toMesh() => TriMesh(positions, colors, faces ?? Uint32List(0));
}

/// Reads binary_little_endian or ascii PLY with x/y/z, optional
/// red/green/blue, sigma, and triangle faces.
PlyData readPly(Uint8List bytes) {
  const marker = 'end_header';
  var headerEnd = -1;
  for (var i = 0; i < bytes.length - marker.length && i < 65536; i++) {
    var ok = true;
    for (var k = 0; k < marker.length; k++) {
      if (bytes[i + k] != marker.codeUnitAt(k)) {
        ok = false;
        break;
      }
    }
    if (ok) {
      headerEnd = i + marker.length;
      while (headerEnd < bytes.length && bytes[headerEnd] != 10) {
        headerEnd++;
      }
      headerEnd++;
      break;
    }
  }
  if (headerEnd < 0) throw const FormatException('PLY: no end_header');
  final lines = ascii
      .decode(bytes.sublist(0, headerEnd), allowInvalid: true)
      .split('\n');
  if (lines.first.trim() != 'ply') {
    throw const FormatException('PLY: bad magic');
  }
  var format = '';
  final elements = <_Element>[];
  for (final raw in lines) {
    final t = raw.trim().split(RegExp(r'\s+'));
    if (t.first == 'format') format = t[1];
    if (t.first == 'element') elements.add(_Element(t[1], int.parse(t[2])));
    if (t.first == 'property') {
      if (t[1] == 'list') {
        elements.last.props.add(_Prop(t[4], t[3], countType: t[2]));
      } else {
        elements.last.props.add(_Prop(t[2], t[1]));
      }
    }
  }
  final vtx = elements.firstWhere(
    (e) => e.name == 'vertex',
    orElse: () => throw const FormatException('PLY: no vertex'),
  );
  final n = vtx.count;
  final pos = Float32List(n * 3),
      col = Uint8List(n * 3)..fillRange(0, n * 3, 200);
  final hasSigma = vtx.props.any((p) => p.name == 'sigma');
  final sig = hasSigma ? Float32List(n) : null;
  final faceEl = elements.where((e) => e.name == 'face').firstOrNull;
  final faces = <int>[];

  void storeVertex(int i, String name, num v) {
    switch (name) {
      case 'x':
        pos[i * 3] = v.toDouble();
      case 'y':
        pos[i * 3 + 1] = v.toDouble();
      case 'z':
        pos[i * 3 + 2] = v.toDouble();
      case 'red':
        col[i * 3] = v.toInt();
      case 'green':
        col[i * 3 + 1] = v.toInt();
      case 'blue':
        col[i * 3 + 2] = v.toInt();
      case 'sigma':
        sig![i] = v.toDouble();
    }
  }

  if (format == 'ascii') {
    final body = ascii
        .decode(bytes.sublist(headerEnd), allowInvalid: true)
        .split('\n');
    var line = 0;
    for (final e in elements) {
      for (var i = 0; i < e.count; i++) {
        final t = body[line++].trim().split(RegExp(r'\s+'));
        var k = 0;
        for (final p in e.props) {
          if (p.countType != null) {
            final c = int.parse(t[k++]);
            final ids = [for (var j = 0; j < c; j++) int.parse(t[k++])];
            if (e.name == 'face') _triangulate(ids, faces);
          } else {
            final v = num.parse(t[k++]);
            if (e.name == 'vertex') storeVertex(i, p.name, v);
          }
        }
      }
    }
  } else if (format == 'binary_little_endian') {
    final bd = ByteData.sublistView(bytes);
    var o = headerEnd;
    num read(String type) {
      final (v, size) = switch (type) {
        'float' || 'float32' => (bd.getFloat32(o, Endian.little), 4),
        'double' || 'float64' => (bd.getFloat64(o, Endian.little), 8),
        'uchar' || 'uint8' => (bd.getUint8(o), 1),
        'char' || 'int8' => (bd.getInt8(o), 1),
        'short' || 'int16' => (bd.getInt16(o, Endian.little), 2),
        'ushort' || 'uint16' => (bd.getUint16(o, Endian.little), 2),
        'int' || 'int32' => (bd.getInt32(o, Endian.little), 4),
        'uint' || 'uint32' => (bd.getUint32(o, Endian.little), 4),
        _ => throw FormatException('PLY: type $type'),
      };
      o += size;
      return v;
    }

    for (final e in elements) {
      for (var i = 0; i < e.count; i++) {
        for (final p in e.props) {
          if (p.countType != null) {
            final c = read(p.countType!).toInt();
            final ids = [for (var j = 0; j < c; j++) read(p.type).toInt()];
            if (e.name == 'face') _triangulate(ids, faces);
          } else {
            final v = read(p.type);
            if (e.name == 'vertex') storeVertex(i, p.name, v);
          }
        }
      }
    }
  } else {
    throw FormatException('PLY: unsupported format $format');
  }
  return PlyData(
    pos,
    col,
    sig,
    faceEl == null ? null : Uint32List.fromList(faces),
  );
}

void _triangulate(List<int> ids, List<int> out) {
  for (var j = 1; j + 1 < ids.length; j++) {
    out
      ..add(ids[0])
      ..add(ids[j])
      ..add(ids[j + 1]);
  }
}

class _Element {
  _Element(this.name, this.count);
  final String name;
  final int count;
  final List<_Prop> props = [];
}

class _Prop {
  _Prop(this.name, this.type, {this.countType});
  final String name, type;
  final String? countType;
}
