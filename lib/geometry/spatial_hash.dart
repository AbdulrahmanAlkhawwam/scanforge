import 'dart:typed_data';
import 'dart:math' as math;

import '../core/geometry.dart';
import 'voxel_fusion.dart' show voxelKey;

/// Uniform-grid spatial index for radius / k-nearest queries.
class SpatialHash {
  SpatialHash(this.cloud, this.cell) {
    final inv = 1 / cell;
    for (var i = 0; i < cloud.length; i++) {
      final k = voxelKey(
        (cloud.x(i) * inv).floor(),
        (cloud.y(i) * inv).floor(),
        (cloud.z(i) * inv).floor(),
      );
      (_cells[k] ??= <int>[]).add(i);
    }
  }

  final PointCloud cloud;
  final double cell;
  final Map<int, List<int>> _cells = {};

  /// Returns up to [k] nearest neighbour distances (excluding [i]) within the
  /// 27-cell neighbourhood, sorted ascending.
  List<double> knnDistances(int i, int k) {
    // Fixed-size insertion buffer of squared distances: no per-point list
    // growth or full sort (this ran for every point and dominated Finish).
    final inv = 1 / cell;
    final px = cloud.x(i), py = cloud.y(i), pz = cloud.z(i);
    final cx = (px * inv).floor(),
        cy = (py * inv).floor(),
        cz = (pz * inv).floor();
    final best = _buf.length >= k ? _buf : (_buf = Float64List(k));
    var n = 0;
    for (var dx = -1; dx <= 1; dx++) {
      for (var dy = -1; dy <= 1; dy++) {
        for (var dz = -1; dz <= 1; dz++) {
          final list = _cells[voxelKey(cx + dx, cy + dy, cz + dz)];
          if (list == null) continue;
          for (final j in list) {
            if (j == i) continue;
            final ex = cloud.x(j) - px,
                ey = cloud.y(j) - py,
                ez = cloud.z(j) - pz;
            final d = ex * ex + ey * ey + ez * ez;
            if (n < k) {
              var p = n++;
              while (p > 0 && best[p - 1] > d) {
                best[p] = best[p - 1];
                p--;
              }
              best[p] = d;
            } else if (d < best[k - 1]) {
              var p = k - 1;
              while (p > 0 && best[p - 1] > d) {
                best[p] = best[p - 1];
                p--;
              }
              best[p] = d;
            }
          }
        }
      }
    }
    return [for (var q = 0; q < n; q++) math.sqrt(best[q])];
  }

  Float64List _buf = Float64List(16);

  /// Index of the point nearest to (x,y,z) within [radius], or -1.
  int nearest(double x, double y, double z, double radius) {
    final inv = 1 / cell;
    final r = (radius / cell).ceil();
    final cx = (x * inv).floor(),
        cy = (y * inv).floor(),
        cz = (z * inv).floor();
    var best = -1;
    var bestD = radius * radius;
    for (var dx = -r; dx <= r; dx++) {
      for (var dy = -r; dy <= r; dy++) {
        for (var dz = -r; dz <= r; dz++) {
          final list = _cells[voxelKey(cx + dx, cy + dy, cz + dz)];
          if (list == null) continue;
          for (final j in list) {
            final ex = cloud.x(j) - x, ey = cloud.y(j) - y, ez = cloud.z(j) - z;
            final d = ex * ex + ey * ey + ez * ez;
            if (d <= bestD) {
              bestD = d;
              best = j;
            }
          }
        }
      }
    }
    return best;
  }
}
