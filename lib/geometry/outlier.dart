import 'dart:math' as math;

import '../core/geometry.dart';

import 'dart:typed_data';

import 'spatial_hash.dart';
import 'voxel_fusion.dart' show voxelKey;

/// Statistical outlier removal: drops points whose mean distance to their k
/// nearest neighbours exceeds mean + stdRatio * std of that statistic.
PointCloud statisticalOutlierRemoval(
  PointCloud c, {
  int k = 8,
  double stdRatio = 2.0,
  required double cell,
}) {
  if (c.length < k + 2) return c;
  final hash = SpatialHash(c, cell);
  final md = List<double>.filled(c.length, 0);
  for (var i = 0; i < c.length; i++) {
    final ds = hash.knnDistances(i, k);
    // Missing neighbours count as far away (isolated points).
    var sum = 0.0;
    for (var j = 0; j < k; j++) {
      sum += j < ds.length ? ds[j] : cell * 2;
    }
    md[i] = sum / k;
  }
  final mean = md.reduce((a, b) => a + b) / md.length;
  var varSum = 0.0;
  for (final d in md) {
    varSum += (d - mean) * (d - mean);
  }
  final std = math.sqrt(varSum / md.length);
  final limit = mean + stdRatio * std;
  final out = PointCloud(capacity: c.length);
  final col = c.colors;
  for (var i = 0; i < c.length; i++) {
    if (md[i] <= limit) {
      out.add(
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
  return out;
}

/// Fast outlier removal for voxel-fused clouds: a point survives if at least
/// [minNeighbours] other points lie in the 3x3x3 block of [cell]-sized cells
/// around it. Linear time (27 hash lookups per point), unlike the k-NN based
/// [statisticalOutlierRemoval], which is far too slow for >1M points on a phone.
PointCloud gridOutlierRemoval(
  PointCloud c, {
  required double cell,
  int minNeighbours = 4,
}) {
  final inv = 1 / cell;
  final counts = <int, int>{};
  final keys = Int64List(c.length);
  for (var i = 0; i < c.length; i++) {
    final k = voxelKey(
      (c.x(i) * inv).floor(),
      (c.y(i) * inv).floor(),
      (c.z(i) * inv).floor(),
    );
    keys[i] = k;
    counts[k] = (counts[k] ?? 0) + 1;
  }
  // Neighbour total per occupied cell, computed once per cell.
  const off = 1 << 20;
  final total = <int, int>{};
  for (final k in counts.keys) {
    final x = ((k >> 42) & 0x1FFFFF) - off,
        y = ((k >> 21) & 0x1FFFFF) - off,
        z = (k & 0x1FFFFF) - off;
    var n = 0;
    for (var dx = -1; dx <= 1; dx++) {
      for (var dy = -1; dy <= 1; dy++) {
        for (var dz = -1; dz <= 1; dz++) {
          n += counts[voxelKey(x + dx, y + dy, z + dz)] ?? 0;
        }
      }
    }
    total[k] = n;
  }
  final out = PointCloud(capacity: c.length + 1);
  final col = c.colors;
  for (var i = 0; i < c.length; i++) {
    if (total[keys[i]]! - 1 >= minNeighbours) {
      out.add(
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
  return out;
}

/// Uniform random subsample (deterministic) of at most [maxPoints] points.
PointCloud subsample(PointCloud c, int maxPoints, {int seed = 11}) {
  if (c.length <= maxPoints) return c;
  final rnd = math.Random(seed);
  final out = PointCloud(capacity: maxPoints + 1);
  final col = c.colors;
  final p = maxPoints / c.length;
  for (var i = 0; i < c.length; i++) {
    if (rnd.nextDouble() < p) {
      out.add(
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
  return out;
}
