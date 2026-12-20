import 'dart:math' as math;
import 'dart:typed_data';

import '../core/geometry.dart';
import '../core/keyframe.dart';
import 'color.dart';
import 'noise_model.dart';
import 'unproject.dart';
import 'voxel_fusion.dart' show voxelKey;

const int _bs = 8; // block side in voxels
const int _bv = _bs * _bs * _bs;

class _Block {
  final Float32List tsdf = Float32List(_bv)..fillRange(0, _bv, 1);
  final Float32List weight = Float32List(_bv);
  final Float32List color = Float32List(_bv * 3); // linear RGB running mean
  final Float32List colorW = Float32List(_bv);
}

/// Sparse voxel-hashed truncated signed distance volume. Positive values are
/// free space (towards the camera), negative are behind surfaces. Each depth
/// sample updates voxels along its ray inside the truncation band with weight
/// (a/σ)², so precise near-range samples dominate.
class TsdfVolume {
  TsdfVolume(this.voxelSize, {double? truncation, this.maxWeight = 200})
    : truncation = truncation ?? voxelSize * 3;

  final double voxelSize, truncation, maxWeight;
  final Map<int, _Block> _blocks = {};
  int integratedFrames = 0;

  int get blockCount => _blocks.length;

  /// Voxel-hashing integration (Nießner et al. 2013): blocks are allocated
  /// around filtered samples, then every voxel of those blocks is projected
  /// into the depth image and updated with the projective SDF. Unlike ray
  /// stepping this leaves no holes between rays at long range.
  void integrate(Keyframe kf, FilterParams params) {
    final w = kf.width, h = kf.height, k = kf.intrinsics, m = kf.camToWorld;
    final model = NoiseModel.forSensor(kf.sensor);
    final sigmaRef = model.sigmaPoint(1.0, k.fx);
    // Noisy ARCore depth: floor the weight so far/low-confidence samples still
    // build surface; precise sensors keep the full inverse-variance range.
    final minW = kf.sensor == SensorKind.tof ? 0.25 : 0.05;
    final valid = Float32List(w * h); // filtered depth, 0 = rejected
    final weight = Float32List(w * h);
    final blockSize = voxelSize * _bs;
    final touched = <int>{};
    final o = kf.origin;
    forEachSample(kf, params.copyWith(stride: 1), (
      x,
      y,
      z,
      r,
      g,
      b,
      sigma,
      depth,
      i,
    ) {
      valid[i] = depth;
      // Weight relative to a sample at 1 m: near/precise samples dominate.
      weight[i] = (math.pow(sigmaRef / sigma, 2).toDouble()).clamp(minW, 1.0);
      if ((i % w) % 2 != 0 || (i ~/ w) % 2 != 0) return;
      final dx = x - o.x, dy = y - o.y, dz = z - o.z;
      final dist = math.sqrt(dx * dx + dy * dy + dz * dz);
      for (final t in [-truncation, 0.0, truncation]) {
        final f = 1 + t / dist;
        touched.add(
          voxelKey(
            ((o.x + dx * f) / blockSize).floor(),
            ((o.y + dy * f) / blockSize).floor(),
            ((o.z + dz * f) / blockSize).floor(),
          ),
        );
      }
    });
    const off = 1 << 20;
    for (final key in touched) {
      final blk = _blocks.putIfAbsent(key, _Block.new);
      final bx = ((key >> 42) & 0x1FFFFF) - off,
          by = ((key >> 21) & 0x1FFFFF) - off,
          bz = (key & 0x1FFFFF) - off;
      for (var li = 0; li < _bv; li++) {
        final ix = bx * _bs + li ~/ (_bs * _bs),
            iy = by * _bs + (li ~/ _bs) % _bs,
            iz = bz * _bs + li % _bs;
        // Voxel centre -> camera space: R^T (c - t).
        final cx = (ix + 0.5) * voxelSize - m[12];
        final cy = (iy + 0.5) * voxelSize - m[13];
        final cz = (iz + 0.5) * voxelSize - m[14];
        final px = m[0] * cx + m[1] * cy + m[2] * cz;
        final py = m[4] * cx + m[5] * cy + m[6] * cz;
        final zc = -(m[8] * cx + m[9] * cy + m[10] * cz);
        if (zc <= 0.05) continue;
        final u = (k.fx * px / zc + k.cx).round(),
            v = (-k.fy * py / zc + k.cy).round();
        if (u < 0 || v < 0 || u >= w || v >= h) continue;
        final pi = v * w + u;
        final d = valid[pi];
        if (d <= 0) continue;
        final sdf = d - zc;
        if (sdf < -truncation) continue; // occluded: behind the surface band
        final tsdfVal = math.min(1.0, sdf / truncation);
        final wt = weight[pi];
        final ow = blk.weight[li];
        blk.tsdf[li] = (blk.tsdf[li] * ow + tsdfVal * wt) / (ow + wt);
        blk.weight[li] = math.min(maxWeight, ow + wt);
        if (sdf.abs() < voxelSize * 1.5) {
          final cw = blk.colorW[li], ncw = cw + wt;
          blk.color[li * 3] =
              (blk.color[li * 3] * cw + srgbToLinear[kf.rgb[pi * 3]] * wt) /
              ncw;
          blk.color[li * 3 + 1] =
              (blk.color[li * 3 + 1] * cw +
                  srgbToLinear[kf.rgb[pi * 3 + 1]] * wt) /
              ncw;
          blk.color[li * 3 + 2] =
              (blk.color[li * 3 + 2] * cw +
                  srgbToLinear[kf.rgb[pi * 3 + 2]] * wt) /
              ncw;
          blk.colorW[li] = math.min(maxWeight, ncw);
        }
      }
    }
    integratedFrames++;
  }

  // Lookup with a one-entry block cache.
  int _ck = -1;
  _Block? _cb;
  _Block? _block(int ix, int iy, int iz) {
    final k = voxelKey(ix >> 3, iy >> 3, iz >> 3);
    if (k != _ck) {
      _ck = k;
      _cb = _blocks[k];
    }
    return _cb;
  }

  /// Extracts a watertight-where-observed surface with Naive Surface Nets:
  /// one vertex per sign-changing cell at the mean of its edge crossings, and
  /// one quad per sign-changing edge. Vertex colors come from nearby voxels.
  TriMesh extractMesh({double minWeight = 0.3}) {
    final cellVertex = <int, int>{};
    final verts = <double>[];
    final cols = <int>[];
    final vals = Float64List(8);
    final cornerCol = Float64List(24);
    final cornerCw = Float64List(8);

    bool corners(int x, int y, int z) {
      for (var c = 0; c < 8; c++) {
        final ix = x + (c & 1),
            iy = y + ((c >> 1) & 1),
            iz = z + ((c >> 2) & 1);
        final b = _block(ix, iy, iz);
        if (b == null) return false;
        final li = ((ix & 7) * _bs + (iy & 7)) * _bs + (iz & 7);
        if (b.weight[li] < minWeight) return false;
        vals[c] = b.tsdf[li];
        cornerCw[c] = b.colorW[li];
        cornerCol[c * 3] = b.color[li * 3];
        cornerCol[c * 3 + 1] = b.color[li * 3 + 1];
        cornerCol[c * 3 + 2] = b.color[li * 3 + 2];
      }
      return true;
    }

    const edges = [
      [0, 1], [2, 3], [4, 5], [6, 7], // x
      [0, 2], [1, 3], [4, 6], [5, 7], // y
      [0, 4], [1, 5], [2, 6], [3, 7], // z
    ];

    // Pass 1: vertices.
    for (final e in _blocks.entries) {
      final k = e.key;
      const off = 1 << 20;
      final bx = ((k >> 42) & 0x1FFFFF) - off,
          by = ((k >> 21) & 0x1FFFFF) - off,
          bz = (k & 0x1FFFFF) - off;
      final blk = e.value;
      for (var li = 0; li < _bv; li++) {
        if (blk.weight[li] < minWeight) continue;
        final x = bx * _bs + li ~/ (_bs * _bs),
            y = by * _bs + (li ~/ _bs) % _bs,
            z = bz * _bs + li % _bs;
        if (!corners(x, y, z)) continue;
        var neg = 0;
        for (var c = 0; c < 8; c++) {
          if (vals[c] < 0) neg++;
        }
        if (neg == 0 || neg == 8) continue;
        var sx = 0.0, sy = 0.0, sz = 0.0, n = 0;
        for (final ed in edges) {
          final va = vals[ed[0]], vb = vals[ed[1]];
          if ((va < 0) == (vb < 0)) continue;
          final t = va / (va - vb);
          final a = ed[0], b = ed[1];
          sx += (a & 1) + t * ((b & 1) - (a & 1));
          sy += ((a >> 1) & 1) + t * (((b >> 1) & 1) - ((a >> 1) & 1));
          sz += ((a >> 2) & 1) + t * (((b >> 2) & 1) - ((a >> 2) & 1));
          n++;
        }
        cellVertex[voxelKey(x, y, z)] = verts.length ~/ 3;
        verts
          ..add((x + 0.5 + sx / n) * voxelSize)
          ..add((y + 0.5 + sy / n) * voxelSize)
          ..add((z + 0.5 + sz / n) * voxelSize);
        // Color: corners weighted by closeness to the surface and color weight.
        var wr = 0.0, wg = 0.0, wb = 0.0, ws = 0.0;
        for (var c = 0; c < 8; c++) {
          final w = cornerCw[c] / (vals[c].abs() + 0.05);
          wr += cornerCol[c * 3] * w;
          wg += cornerCol[c * 3 + 1] * w;
          wb += cornerCol[c * 3 + 2] * w;
          ws += w;
        }
        if (ws > 0) {
          cols
            ..add(linearToSrgb(wr / ws))
            ..add(linearToSrgb(wg / ws))
            ..add(linearToSrgb(wb / ws));
        } else {
          cols
            ..add(160)
            ..add(160)
            ..add(160);
        }
      }
    }

    // Pass 2: faces, one quad per sign-changing voxel edge.
    final idx = <int>[];
    double? val(int x, int y, int z) {
      final b = _block(x, y, z);
      if (b == null) return null;
      final li = ((x & 7) * _bs + (y & 7)) * _bs + (z & 7);
      return b.weight[li] < minWeight ? null : b.tsdf[li];
    }

    const axes = [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ];
    for (final e in _blocks.entries) {
      final k = e.key;
      const off = 1 << 20;
      final bx = ((k >> 42) & 0x1FFFFF) - off,
          by = ((k >> 21) & 0x1FFFFF) - off,
          bz = (k & 0x1FFFFF) - off;
      final blk = e.value;
      for (var li = 0; li < _bv; li++) {
        if (blk.weight[li] < minWeight) continue;
        final x = bx * _bs + li ~/ (_bs * _bs),
            y = by * _bs + (li ~/ _bs) % _bs,
            z = bz * _bs + li % _bs;
        final v0 = blk.tsdf[li];
        for (var a = 0; a < 3; a++) {
          final ea = axes[a], eb = axes[(a + 1) % 3], ec = axes[(a + 2) % 3];
          final v1 = val(x + ea[0], y + ea[1], z + ea[2]);
          if (v1 == null || (v0 < 0) == (v1 < 0)) continue;
          final q0 = cellVertex[voxelKey(x, y, z)];
          final q1 = cellVertex[voxelKey(x - eb[0], y - eb[1], z - eb[2])];
          final q2 =
              cellVertex[voxelKey(
                x - eb[0] - ec[0],
                y - eb[1] - ec[1],
                z - eb[2] - ec[2],
              )];
          final q3 = cellVertex[voxelKey(x - ec[0], y - ec[1], z - ec[2])];
          if (q0 == null || q1 == null || q2 == null || q3 == null) continue;
          if (v1 >= 0) {
            // Free space on the +a side: normal must point along +a.
            idx.addAll([q0, q1, q2, q0, q2, q3]);
          } else {
            idx.addAll([q0, q2, q1, q0, q3, q2]);
          }
        }
      }
    }
    return TriMesh(
      Float32List.fromList(verts),
      Uint8List.fromList(cols),
      Uint32List.fromList(idx),
    );
  }
}
