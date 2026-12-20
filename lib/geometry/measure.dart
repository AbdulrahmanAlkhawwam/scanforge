import 'dart:math' as math;

import '../core/geometry.dart';
import 'calibration.dart';
import 'noise_model.dart';
import 'ransac_plane.dart';

enum MeasureKind { pointToPoint, planeToPlane }

/// A length with its propagated 1-sigma uncertainty. UI and exports show
/// length ± 2σ (~95% confidence).
class Measurement {
  Measurement({
    required this.a,
    required this.b,
    required this.length,
    required this.sigma,
    required this.kind,
    this.label = '',
  });

  final Vec3 a, b;
  final double length, sigma;
  final MeasureKind kind;
  String label;

  double get ci95 => 2 * sigma;

  Map<String, Object> toJson() => {
    'a': [a.x, a.y, a.z],
    'b': [b.x, b.y, b.z],
    'length': length,
    'sigma': sigma,
    'kind': kind.name,
    'label': label,
  };

  static Measurement fromJson(Map<String, dynamic> j) {
    Vec3 v(String k) {
      final l = (j[k] as List).cast<num>();
      return Vec3(l[0].toDouble(), l[1].toDouble(), l[2].toDouble());
    }

    return Measurement(
      a: v('a'),
      b: v('b'),
      length: (j['length'] as num).toDouble(),
      sigma: (j['sigma'] as num).toDouble(),
      kind: MeasureKind.values.byName(j['kind'] as String),
      label: j['label'] as String? ?? '',
    );
  }
}

/// Point-to-point distance. Positions are in the (uncalibrated) scan frame;
/// calibration scale is applied to both value and uncertainty.
///  σ² = σa² + σb² + (k·L)²   where k is the relative scale/drift error,
/// i.e. the calibration's σ_s if calibrated, else the sensor default.
Measurement measurePoints(
  Vec3 a,
  double sigmaA,
  Vec3 b,
  double sigmaB,
  Calibration cal, {
  required double defaultRelative,
}) {
  final raw = (b - a).length;
  final s = cal.scale;
  final rel = cal.isCalibrated ? cal.relativeSigma : defaultRelative;
  final len = raw * s;
  final sigma = math.sqrt(
    (sigmaA * sigmaA + sigmaB * sigmaB) * s * s + (rel * len) * (rel * len),
  );
  return Measurement(
    a: a * s,
    b: b * s,
    length: len,
    sigma: sigma,
    kind: MeasureKind.pointToPoint,
  );
}

/// Distance between two (near-)parallel planes, e.g. wall to wall. Uses many
/// thousands of points so random noise largely averages out.
Measurement? measurePlanes(
  Plane p,
  Plane q,
  Calibration cal, {
  required double defaultRelative,
  required double systematicFloor,
  double maxAngleDeg = 5,
}) {
  final cosA = p.normal.dot(q.normal);
  if (cosA.abs() < math.cos(maxAngleDeg * math.pi / 180)) return null;
  // Distance measured along p's normal, between p and q's centroid, and
  // symmetrically from q to p's centroid; average the two.
  final d1 = p.distance(q.centroid).abs();
  final d2 = q.distance(p.centroid).abs();
  final raw = (d1 + d2) / 2;
  final s = cal.scale;
  final rel = cal.isCalibrated ? cal.relativeSigma : defaultRelative;
  final sp = p.offsetSigma(systematicFloor),
      sq = q.offsetSigma(systematicFloor);
  final len = raw * s;
  final sigma = math.sqrt(
    (sp * sp + sq * sq) * s * s + (rel * len) * (rel * len),
  );
  final a = q.centroid + p.normal * (-p.distance(q.centroid));
  return Measurement(
    a: a * s,
    b: q.centroid * s,
    length: len,
    sigma: sigma,
    kind: MeasureKind.planeToPlane,
  );
}

/// What the user (or the floor-plan extractor) asked to measure, stored in
/// the raw scan frame so it can be re-evaluated whenever the calibration
/// changes.
class MeasureSpec {
  MeasureSpec.points(
    Vec3 this.a,
    double this.sigmaA,
    Vec3 this.b,
    double this.sigmaB, {
    this.label = '',
  }) : kind = MeasureKind.pointToPoint,
       planeA = null,
       planeB = null;

  MeasureSpec.planes(int this.planeA, int this.planeB, {this.label = ''})
    : kind = MeasureKind.planeToPlane,
      a = null,
      b = null,
      sigmaA = null,
      sigmaB = null;

  final MeasureKind kind;
  final Vec3? a, b;
  final double? sigmaA, sigmaB;
  final int? planeA, planeB;
  String label;

  Measurement? evaluate(List<Plane> planes, Calibration cal, NoiseModel noise) {
    final Measurement? m;
    if (kind == MeasureKind.pointToPoint) {
      m = measurePoints(
        a!,
        sigmaA!,
        b!,
        sigmaB!,
        cal,
        defaultRelative: noise.relativeScale,
      );
    } else {
      if (planeA! >= planes.length || planeB! >= planes.length) return null;
      m = measurePlanes(
        planes[planeA!],
        planes[planeB!],
        cal,
        defaultRelative: noise.relativeScale,
        systematicFloor: noise.systematicFloor,
      );
    }
    return m?..label = label;
  }

  Map<String, Object?> toJson() => {
    'kind': kind.name,
    'label': label,
    if (a != null) 'a': [a!.x, a!.y, a!.z],
    if (b != null) 'b': [b!.x, b!.y, b!.z],
    'sa': sigmaA,
    'sb': sigmaB,
    'pa': planeA,
    'pb': planeB,
  };

  static MeasureSpec fromJson(Map<String, dynamic> j) {
    Vec3 v(String k) {
      final l = (j[k] as List).cast<num>();
      return Vec3(l[0].toDouble(), l[1].toDouble(), l[2].toDouble());
    }

    final label = j['label'] as String? ?? '';
    if (j['kind'] == MeasureKind.planeToPlane.name) {
      return MeasureSpec.planes(j['pa'] as int, j['pb'] as int, label: label);
    }
    return MeasureSpec.points(
      v('a'),
      (j['sa'] as num).toDouble(),
      v('b'),
      (j['sb'] as num).toDouble(),
      label: label,
    );
  }
}
