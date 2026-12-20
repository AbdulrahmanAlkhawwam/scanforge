import 'dart:math' as math;
import 'dart:typed_data';

import '../core/geometry.dart';
import 'color.dart';

const int _off = 1 << 20;
int voxelKey(int ix, int iy, int iz) =>
    ((ix + _off) << 42) | ((iy + _off) << 21) | (iz + _off);

/// Inverse-variance weighted voxel fusion of point samples. Each voxel keeps
/// a weighted mean position (sub-voxel precision is preserved), a linear-light
/// mean color and the fused 1-sigma uncertainty sqrt(1/sum(w)).
class VoxelGrid {
  VoxelGrid(this.voxelSize, {this.sigmaFloor = 0.0005});

  final double voxelSize;
  final double sigmaFloor;
  final Map<int, int> _slots = {};
  int _n = 0;
  Float64List _acc = Float64List(8 * 1024); // w, wx, wy, wz, wr, wg, wb, count

  int get length => _n;

  void add(double x, double y, double z, int r, int g, int b, double sigma) {
    final inv = 1.0 / voxelSize;
    final key = voxelKey(
      (x * inv).floor(),
      (y * inv).floor(),
      (z * inv).floor(),
    );
    var s = _slots[key];
    if (s == null) {
      if ((_n + 1) * 8 > _acc.length) {
        _acc = Float64List(_acc.length * 2)..setRange(0, _n * 8, _acc);
      }
      s = _n++;
      _slots[key] = s;
    }
    final w = 1.0 / (sigma * sigma);
    final o = s * 8;
    _acc[o] += w;
    _acc[o + 1] += w * x;
    _acc[o + 2] += w * y;
    _acc[o + 3] += w * z;
    _acc[o + 4] += w * srgbToLinear[r];
    _acc[o + 5] += w * srgbToLinear[g];
    _acc[o + 6] += w * srgbToLinear[b];
    _acc[o + 7] += 1;
  }

  void addCloud(PointCloud c) {
    final col = c.colors;
    for (var i = 0; i < c.length; i++) {
      add(
        c.x(i),
        c.y(i),
        c.z(i),
        col[i * 3],
        col[i * 3 + 1],
        col[i * 3 + 2],
        c.sigma(i),
      );
    }
  }

  /// Voxels observed fewer than [minCount] times are treated as unreliable.
  PointCloud extract({int minCount = 2}) {
    final out = PointCloud(capacity: math.max(16, _n));
    for (var s = 0; s < _n; s++) {
      final o = s * 8;
      if (_acc[o + 7] < minCount) continue;
      final w = _acc[o];
      out.add(
        _acc[o + 1] / w,
        _acc[o + 2] / w,
        _acc[o + 3] / w,
        linearToSrgb(_acc[o + 4] / w),
        linearToSrgb(_acc[o + 5] / w),
        linearToSrgb(_acc[o + 6] / w),
        math.max(sigmaFloor, math.sqrt(1 / w)),
      );
    }
    return out;
  }

  /// Fraction of voxels with at least [minCount] observations.
  double coverage({int minCount = 3}) {
    if (_n == 0) return 0;
    var c = 0;
    for (var s = 0; s < _n; s++) {
      if (_acc[s * 8 + 7] >= minCount) c++;
    }
    return c / _n;
  }
}
