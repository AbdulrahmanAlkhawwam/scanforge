import 'dart:math' as math;
import 'dart:typed_data';

/// Growable, packed point cloud: positions in meters (world frame, Y up),
/// 8-bit RGB color and a per-point 1-sigma position uncertainty in meters.
class PointCloud {
  PointCloud({int capacity = 1024})
    : _pos = Float32List(capacity * 3),
      _col = Uint8List(capacity * 3),
      _sig = Float32List(capacity);

  PointCloud.fromLists(
    Float32List positions,
    Uint8List colors,
    Float32List sigmas,
  ) : assert(positions.length == colors.length),
      assert(positions.length == sigmas.length * 3),
      _pos = positions,
      _col = colors,
      _sig = sigmas,
      _count = sigmas.length;

  Float32List _pos;
  Uint8List _col;
  Float32List _sig;
  int _count = 0;

  int get length => _count;
  bool get isEmpty => _count == 0;

  Float32List get positions => Float32List.sublistView(_pos, 0, _count * 3);
  Uint8List get colors => Uint8List.sublistView(_col, 0, _count * 3);
  Float32List get sigmas => Float32List.sublistView(_sig, 0, _count);

  double x(int i) => _pos[i * 3];
  double y(int i) => _pos[i * 3 + 1];
  double z(int i) => _pos[i * 3 + 2];
  double sigma(int i) => _sig[i];

  void add(double x, double y, double z, int r, int g, int b, double sigma) {
    if (_count == _sig.length) _grow();
    final o = _count * 3;
    _pos[o] = x;
    _pos[o + 1] = y;
    _pos[o + 2] = z;
    _col[o] = r;
    _col[o + 1] = g;
    _col[o + 2] = b;
    _sig[_count] = sigma;
    _count++;
  }

  void _grow() {
    final cap = math.max(16, _sig.length * 2);
    _pos = Float32List(cap * 3)..setRange(0, _count * 3, _pos);
    _col = Uint8List(cap * 3)..setRange(0, _count * 3, _col);
    _sig = Float32List(cap)..setRange(0, _count, _sig);
  }

  Aabb bounds() {
    final b = Aabb.empty();
    for (var i = 0; i < _count; i++) {
      b.include(x(i), y(i), z(i));
    }
    return b;
  }

  /// Applies a uniform scale about the origin (used by calibration).
  void scale(double s) {
    for (var i = 0; i < _count * 3; i++) {
      _pos[i] *= s;
    }
    for (var i = 0; i < _count; i++) {
      _sig[i] *= s;
    }
  }
}

/// Indexed triangle mesh with per-vertex color.
class TriMesh {
  TriMesh(this.vertices, this.colors, this.indices)
    : assert(vertices.length == colors.length),
      assert(indices.length % 3 == 0);

  final Float32List vertices; // xyz
  final Uint8List colors; // rgb
  final Uint32List indices; // 3 per triangle

  int get vertexCount => vertices.length ~/ 3;
  int get triangleCount => indices.length ~/ 3;
}

class Vec3 {
  const Vec3(this.x, this.y, this.z);
  final double x, y, z;
  Vec3 operator +(Vec3 o) => Vec3(x + o.x, y + o.y, z + o.z);
  Vec3 operator -(Vec3 o) => Vec3(x - o.x, y - o.y, z - o.z);
  Vec3 operator *(double s) => Vec3(x * s, y * s, z * s);
  Vec3 operator /(double s) => Vec3(x / s, y / s, z / s);
  double dot(Vec3 o) => x * o.x + y * o.y + z * o.z;
  Vec3 cross(Vec3 o) =>
      Vec3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x);
  double get length => math.sqrt(x * x + y * y + z * z);
  Vec3 normalized() {
    final l = length;
    return l == 0 ? this : Vec3(x / l, y / l, z / l);
  }

  @override
  String toString() =>
      'Vec3(${x.toStringAsFixed(4)}, ${y.toStringAsFixed(4)}, ${z.toStringAsFixed(4)})';
}

class Aabb {
  Aabb.empty()
    : minX = double.infinity,
      minY = double.infinity,
      minZ = double.infinity,
      maxX = double.negativeInfinity,
      maxY = double.negativeInfinity,
      maxZ = double.negativeInfinity;

  double minX, minY, minZ, maxX, maxY, maxZ;

  bool get isEmpty => minX > maxX;
  void include(double x, double y, double z) {
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
  }

  Vec3 get size => isEmpty
      ? const Vec3(0, 0, 0)
      : Vec3(maxX - minX, maxY - minY, maxZ - minZ);
  Vec3 get center =>
      Vec3((minX + maxX) / 2, (minY + maxY) / 2, (minZ + maxZ) / 2);
}
