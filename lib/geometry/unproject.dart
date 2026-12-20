import 'dart:math' as math;

import '../core/geometry.dart';
import '../core/keyframe.dart';
import 'noise_model.dart';

class FilterParams {
  const FilterParams({
    this.minConfidence,
    this.minDepth = 0.25,
    this.maxDepth = 4.5,
    this.edgeSigmas = 3.0,
    this.minIncidenceCos = 0.25,
    this.stride = 1,
  });

  /// Fraction of the sensor's max confidence. Null = sensor default:
  /// LiDAR 0.5 (ARKit medium+), ARCore depth 0.15 (its confidence is low on
  /// most pixels; low-confidence samples are down-weighted instead).
  final double? minConfidence;

  double confidenceFor(SensorKind s) =>
      minConfidence ?? (s == SensorKind.tof ? 0.15 : 0.5);
  final double minDepth, maxDepth;

  /// Reject pixels whose neighbour depth jumps more than this many sigmas
  /// (flying pixels at object silhouettes).
  final double edgeSigmas;

  /// Reject grazing-angle samples (|n . view| below this).
  final double minIncidenceCos;
  final int stride;

  FilterParams copyWith({double? minDepth, double? maxDepth, int? stride}) =>
      FilterParams(
        minConfidence: minConfidence,
        minDepth: minDepth ?? this.minDepth,
        maxDepth: maxDepth ?? this.maxDepth,
        edgeSigmas: edgeSigmas,
        minIncidenceCos: minIncidenceCos,
        stride: stride ?? this.stride,
      );
}

/// Callback receiving a filtered world-space sample.
typedef SampleSink = void Function(
  double x,
  double y,
  double z,
  int r,
  int g,
  int b,
  double sigma,
  double depth,
  int pixel,
);

/// Camera-space position of pixel (u,v) with depth d (image y down; camera
/// looks down -Z, +Y up).
(double, double, double) pixelToCamera(
  Intrinsics k,
  double u,
  double v,
  double d,
) => ((u - k.cx) * d / k.fx, -(v - k.cy) * d / k.fy, -d);

/// Why samples were rejected; drives on-screen scanning hints and logs.
class FilterStats {
  int total = 0, noDepth = 0, tooNear = 0, tooFar = 0, lowConfidence = 0;
  int isolated = 0, edge = 0, grazing = 0, accepted = 0;

  void addAll(FilterStats o) {
    total += o.total;
    noDepth += o.noDepth;
    tooNear += o.tooNear;
    tooFar += o.tooFar;
    lowConfidence += o.lowConfidence;
    isolated += o.isolated;
    edge += o.edge;
    grazing += o.grazing;
    accepted += o.accepted;
  }

  double frac(int n) => total == 0 ? 0 : n / total;

  Map<String, int> toJson() => {
    'total': total,
    'noDepth': noDepth,
    'tooNear': tooNear,
    'tooFar': tooFar,
    'lowConfidence': lowConfidence,
    'isolated': isolated,
    'edge': edge,
    'grazing': grazing,
    'accepted': accepted,
  };

  @override
  String toString() =>
      'accepted $accepted/$total '
      '(noDepth $noDepth, near $tooNear, far $tooFar, conf $lowConfidence, '
      'isolated $isolated, edge $edge, grazing $grazing)';
}

/// Unprojects and filters a keyframe, calling [sink] per accepted sample.
/// Returns the number of accepted samples. Tolerates the holes typical of
/// ARCore raw depth: normals and edge checks use whichever neighbours exist
/// (central difference if both, one-sided otherwise).
int forEachSample(
  Keyframe kf,
  FilterParams p,
  SampleSink sink, [
  FilterStats? stats,
]) {
  final st = stats ?? FilterStats();
  final w = kf.width, h = kf.height, depth = kf.depth, k = kf.intrinsics;
  final model = NoiseModel.forSensor(kf.sensor);
  final minConf = (p.confidenceFor(kf.sensor) * kf.confMax).ceil();
  final confMax = kf.confMax.toDouble();
  final startAccepted = st.accepted;
  // Noisy sensors: estimate normals over a 2-pixel baseline so per-pixel
  // noise doesn't make every sample look like a grazing hit.
  final bl = kf.sensor == SensorKind.tof ? 2 : 1;
  for (var v = bl; v < h - bl; v += p.stride) {
    for (var u = bl; u < w - bl; u += p.stride) {
      st.total++;
      final i = v * w + u;
      final d = depth[i];
      if (!(d > 0)) {
        st.noDepth++;
        continue;
      }
      if (d < p.minDepth) {
        st.tooNear++;
        continue;
      }
      if (d > p.maxDepth) {
        st.tooFar++;
        continue;
      }
      final conf = kf.confidence[i];
      if (conf < minConf) {
        st.lowConfidence++;
        continue;
      }
      final sz = model.sigmaZ(d);
      final lim =
          (p.edgeSigmas * sz + d * 0.03) * bl; // allow slope on smooth surfaces
      // A neighbour is usable if it has depth and is on the same surface.
      double nb(int j) {
        final x = depth[j];
        return (x > 0 && (x - d).abs() <= lim) ? x : 0;
      }

      final rawL = depth[i - bl],
          rawR = depth[i + bl],
          rawU = depth[i - w * bl],
          rawD = depth[i + w * bl];
      final dl = nb(i - bl),
          dr = nb(i + bl),
          du = nb(i - w * bl),
          dd = nb(i + w * bl);
      final hasH = dl > 0 || dr > 0, hasV = du > 0 || dd > 0;
      if (!hasH || !hasV) {
        // Distinguish depth discontinuities (flying pixels) from sparse holes.
        final jumps = [
          rawL,
          rawR,
          rawU,
          rawD,
        ].any((x) => x > 0 && (x - d).abs() > lim);
        jumps ? st.edge++ : st.isolated++;
        continue;
      }
      // Tangents from central or one-sided differences, in camera space.
      final uf = u.toDouble(), vf = v.toDouble();
      final (px, py, pz) = pixelToCamera(k, uf, vf, d);
      final (ax, ay, az) = dl > 0
          ? pixelToCamera(k, uf - bl, vf, dl)
          : (px, py, pz);
      final (bx, by, bz) = dr > 0
          ? pixelToCamera(k, uf + bl, vf, dr)
          : (px, py, pz);
      final (cx, cy, cz) = du > 0
          ? pixelToCamera(k, uf, vf - bl, du)
          : (px, py, pz);
      final (ex, ey, ez) = dd > 0
          ? pixelToCamera(k, uf, vf + bl, dd)
          : (px, py, pz);
      final tx = bx - ax, ty = by - ay, tz = bz - az;
      final sx = ex - cx, sy = ey - cy, sZ = ez - cz;
      final nx = ty * sZ - tz * sy,
          ny = tz * sx - tx * sZ,
          nz = tx * sy - ty * sx;
      final nl = math.sqrt(nx * nx + ny * ny + nz * nz);
      final pl = math.sqrt(px * px + py * py + pz * pz);
      if (nl == 0) {
        st.isolated++;
        continue;
      }
      final cosI = ((nx * px + ny * py + nz * pz) / (nl * pl)).abs();
      if (cosI < p.minIncidenceCos) {
        st.grazing++;
        continue;
      }
      final wp = kf.toWorld(px, py, pz);
      // Grazing and low-confidence samples are noisier: inflate sigma so
      // fusion trusts them less instead of discarding them.
      final confPenalty = 1 + 1.5 * (1 - conf / confMax);
      final sigma =
          model.sigmaPoint(d, k.fx) / math.max(cosI, 0.3) * confPenalty;
      sink(
        wp.x,
        wp.y,
        wp.z,
        kf.rgb[i * 3],
        kf.rgb[i * 3 + 1],
        kf.rgb[i * 3 + 2],
        sigma,
        d,
        i,
      );
      st.accepted++;
    }
  }
  return st.accepted - startAccepted;
}

PointCloud unprojectKeyframe(
  Keyframe kf, [
  FilterParams p = const FilterParams(),
]) {
  final cloud = PointCloud(
    capacity: kf.width * kf.height ~/ (p.stride * p.stride) + 16,
  );
  forEachSample(
    kf,
    p,
    (x, y, z, r, g, b, s, _, _) => cloud.add(x, y, z, r, g, b, s),
  );
  return cloud;
}
