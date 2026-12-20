import 'dart:math' as math;
import 'dart:typed_data';

import '../core/geometry.dart';
import 'linalg.dart';

enum PlaneKind { floor, ceiling, wall, other }

/// Plane n·p + d = 0 with |n| = 1, refined by least squares over inliers.
class Plane {
  Plane({
    required this.normal,
    required this.d,
    required this.inliers,
    required this.rms,
    required this.centroid,
    this.kind = PlaneKind.other,
    this.inlierIndices = const [],
  });

  final Vec3 normal;
  final double d;
  final int inliers;
  final double rms; // RMS point-to-plane residual, m
  final Vec3 centroid;
  PlaneKind kind;
  final List<int> inlierIndices;

  double distance(Vec3 p) => normal.dot(p) + d;

  /// 1-sigma uncertainty of the plane offset. Averaging N residuals shrinks
  /// random error by sqrt(N) but never below the sensor's systematic floor.
  double offsetSigma(double systematicFloor) =>
      math.max(systematicFloor, rms / math.sqrt(math.max(1, inliers)));

  Plane transformed(RigidTransform t) {
    final n = t.rotate(normal);
    final c = t.apply(centroid);
    return Plane(
      normal: n,
      d: -n.dot(c),
      inliers: inliers,
      rms: rms,
      centroid: c,
      kind: kind,
      inlierIndices: inlierIndices,
    );
  }

  Map<String, Object> toJson() => {
    'n': [normal.x, normal.y, normal.z],
    'd': d,
    'inliers': inliers,
    'rms': rms,
    'c': [centroid.x, centroid.y, centroid.z],
    'kind': kind.name,
  };

  static Plane fromJson(Map<String, dynamic> j) {
    Vec3 v(String k) {
      final l = (j[k] as List).cast<num>();
      return Vec3(l[0].toDouble(), l[1].toDouble(), l[2].toDouble());
    }

    return Plane(
      normal: v('n'),
      d: (j['d'] as num).toDouble(),
      inliers: j['inliers'] as int,
      rms: (j['rms'] as num).toDouble(),
      centroid: v('c'),
      kind: PlaneKind.values.byName(j['kind'] as String),
    );
  }
}

class RansacParams {
  const RansacParams({
    this.threshold = 0.02,
    this.iterations = 400,
    this.minInliers = 500,
    this.minInlierFraction = 0.02,
    this.maxPlanes = 12,
    this.sampleLimit = 8000,
    this.seed = 7,
  });
  final double threshold, minInlierFraction;
  final int iterations, minInliers, maxPlanes, sampleLimit, seed;
}

/// Least-squares plane through points via PCA (smallest eigenvector).
/// Least-squares plane via weighted PCA (smallest eigenvector). Each point
/// is weighted by 1/σ², so precise near-range samples dominate noisy far ones.
Plane fitPlane(PointCloud c, List<int> idx) {
  var sw = 0.0, mx = 0.0, my = 0.0, mz = 0.0;
  for (final i in idx) {
    final s = c.sigma(i);
    final w = s > 0 ? 1 / (s * s) : 1.0;
    sw += w;
    mx += w * c.x(i);
    my += w * c.y(i);
    mz += w * c.z(i);
  }
  final n = idx.length;
  mx /= sw;
  my /= sw;
  mz /= sw;
  var xx = 0.0, xy = 0.0, xz = 0.0, yy = 0.0, yz = 0.0, zz = 0.0;
  for (final i in idx) {
    final s = c.sigma(i);
    final w = s > 0 ? 1 / (s * s) : 1.0;
    final dx = c.x(i) - mx, dy = c.y(i) - my, dz = c.z(i) - mz;
    xx += w * dx * dx;
    xy += w * dx * dy;
    xz += w * dx * dz;
    yy += w * dy * dy;
    yz += w * dy * dz;
    zz += w * dz * dz;
  }
  final (vals, vecs) = symmetricEigen3([
    [xx, xy, xz],
    [xy, yy, yz],
    [xz, yz, zz],
  ]);
  final normal = vecs[0];
  final centroid = Vec3(mx, my, mz);
  return Plane(
    normal: normal,
    d: -normal.dot(centroid),
    inliers: n,
    rms: math.sqrt(math.max(0, vals[0]) / sw),
    centroid: centroid,
    inlierIndices: idx,
  );
}

/// Sequential RANSAC: repeatedly finds the largest plane, refines it by least
/// squares, removes its inliers and continues.
List<Plane> detectPlanes(
  PointCloud c, [
  RansacParams p = const RansacParams(),
]) {
  final rnd = math.Random(p.seed);
  // Per-point inlier band: 2.5σ of that point, never tighter than the base
  // threshold and at most 15 cm, so noisy far samples still join their wall.
  double thrOf(int i) =>
      (2.5 * c.sigma(i)).clamp(p.threshold, math.max(p.threshold, 0.15));
  var remaining = List<int>.generate(c.length, (i) => i);
  final planes = <Plane>[];
  final minCount = math.max(
    p.minInliers,
    (c.length * p.minInlierFraction).round(),
  );
  while (planes.length < p.maxPlanes && remaining.length >= minCount) {
    // Score hypotheses on a subsample for speed.
    final sample = remaining.length <= p.sampleLimit
        ? remaining
        : List<int>.generate(
            p.sampleLimit,
            (_) => remaining[rnd.nextInt(remaining.length)],
          );
    // Packed copy of the sample: the scoring loop below runs
    // iterations x sample.length times and dominates the cost.
    final sn = sample.length;
    final sx = Float64List(sn), sy = Float64List(sn), sz = Float64List(sn);
    final st = Float64List(sn);
    for (var k = 0; k < sn; k++) {
      final i = sample[k];
      sx[k] = c.x(i);
      sy[k] = c.y(i);
      sz[k] = c.z(i);
      st[k] = thrOf(i);
    }
    Vec3? bestN;
    var bestD = 0.0, bestScore = 0;
    for (var it = 0; it < p.iterations; it++) {
      final a = rnd.nextInt(sn), b = rnd.nextInt(sn), d = rnd.nextInt(sn);
      final ux = sx[b] - sx[a], uy = sy[b] - sy[a], uz = sz[b] - sz[a];
      final vx = sx[d] - sx[a], vy = sy[d] - sy[a], vz = sz[d] - sz[a];
      var nx = uy * vz - uz * vy,
          ny = uz * vx - ux * vz,
          nz = ux * vy - uy * vx;
      final nl = math.sqrt(nx * nx + ny * ny + nz * nz);
      if (nl < 1e-9) continue;
      nx /= nl;
      ny /= nl;
      nz /= nl;
      final off = -(nx * sx[a] + ny * sy[a] + nz * sz[a]);
      var score = 0;
      for (var k = 0; k < sn; k++) {
        final e = nx * sx[k] + ny * sy[k] + nz * sz[k] + off;
        final t = st[k];
        if (e < t && e > -t) score++;
      }
      if (score > bestScore) {
        bestScore = score;
        bestN = Vec3(nx, ny, nz);
        bestD = off;
      }
    }
    if (bestN == null) break;
    // Two refinement passes: inliers -> LSQ plane -> inliers again.
    var n = bestN, off = bestD;
    late Plane plane;
    var inl = <int>[];
    for (var pass = 0; pass < 2; pass++) {
      inl = [
        for (final i in remaining)
          if ((n.x * c.x(i) + n.y * c.y(i) + n.z * c.z(i) + off).abs() <
              thrOf(i))
            i,
      ];
      if (inl.length < 3) break;
      plane = fitPlane(c, inl);
      n = plane.normal;
      off = plane.d;
    }
    if (inl.length < minCount) break;
    planes.add(plane);
    final inSet = inl.toSet();
    remaining = [
      for (final i in remaining)
        if (!inSet.contains(i)) i,
    ];
  }
  final merged = mergeCoplanar(c, planes, math.min(p.threshold * 1.5, 0.05));
  classifyPlanes(merged);
  return merged;
}

/// Noisy depth makes thick surfaces split into parallel sheets a few cm
/// apart. Merges planes whose normals agree within 3° and whose offsets
/// differ by less than [maxGap], refitting each merged plane by least squares.
List<Plane> mergeCoplanar(PointCloud c, List<Plane> planes, double maxGap) {
  final out = <Plane>[];
  final used = List<bool>.filled(planes.length, false);
  final cosTol = math.cos(3 * math.pi / 180);
  for (var i = 0; i < planes.length; i++) {
    if (used[i]) continue;
    var group = [...planes[i].inlierIndices];
    var base = planes[i];
    var mergedAny = false;
    for (var j = i + 1; j < planes.length; j++) {
      if (used[j]) continue;
      final q = planes[j];
      final cosA = base.normal.dot(q.normal);
      if (cosA.abs() < cosTol) continue;
      if (base.distance(q.centroid).abs() > maxGap) continue;
      group.addAll(q.inlierIndices);
      used[j] = true;
      mergedAny = true;
    }
    if (mergedAny && group.length >= 3) base = fitPlane(c, group);
    out.add(base);
  }
  return out;
}

/// Labels planes using gravity (world +Y is up in ARKit/ARCore).
void classifyPlanes(List<Plane> planes) {
  Plane? floor, ceiling;
  for (final pl in planes) {
    final ny = pl.normal.y.abs();
    if (ny > 0.95) {
      if (floor == null || pl.centroid.y < floor.centroid.y) floor = pl;
      if (ceiling == null || pl.centroid.y > ceiling.centroid.y) ceiling = pl;
      pl.kind = PlaneKind.other;
    } else if (ny < 0.15) {
      pl.kind = PlaneKind.wall;
    } else {
      pl.kind = PlaneKind.other;
    }
  }
  floor?.kind = PlaneKind.floor;
  if (ceiling != null &&
      ceiling != floor &&
      ceiling.centroid.y - floor!.centroid.y > 1.5) {
    ceiling.kind = PlaneKind.ceiling;
  }
}
