import 'dart:math' as math;

import '../core/geometry.dart';

/// Eigen-decomposition of a symmetric 3x3 matrix (Jacobi rotations).
/// Returns eigenvalues ascending with matching unit eigenvectors.
(List<double>, List<Vec3>) symmetricEigen3(List<List<double>> m) {
  final a = [
    for (final r in m) [...r],
  ];
  final v = [
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
  ];
  for (var sweep = 0; sweep < 50; sweep++) {
    final off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
    if (off < 1e-15) break;
    for (var p = 0; p < 2; p++) {
      for (var q = p + 1; q < 3; q++) {
        if (a[p][q].abs() < 1e-18) continue;
        final theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
        final t = theta.sign == 0
            ? 1.0
            : theta.sign / (theta.abs() + math.sqrt(theta * theta + 1));
        final c = 1 / math.sqrt(t * t + 1), s = t * c;
        for (var k = 0; k < 3; k++) {
          final akp = a[k][p], akq = a[k][q];
          a[k][p] = c * akp - s * akq;
          a[k][q] = s * akp + c * akq;
        }
        for (var k = 0; k < 3; k++) {
          final apk = a[p][k], aqk = a[q][k];
          a[p][k] = c * apk - s * aqk;
          a[q][k] = s * apk + c * aqk;
        }
        for (var k = 0; k < 3; k++) {
          final vkp = v[k][p], vkq = v[k][q];
          v[k][p] = c * vkp - s * vkq;
          v[k][q] = s * vkp + c * vkq;
        }
      }
    }
  }
  final idx = [0, 1, 2]..sort((i, j) => a[i][i].compareTo(a[j][j]));
  return (
    [for (final i in idx) a[i][i]],
    [for (final i in idx) Vec3(v[0][i], v[1][i], v[2][i]).normalized()],
  );
}

/// Row-major 3x3 rotation applied as R * p, plus translation.
class RigidTransform {
  const RigidTransform(this.r, this.t);
  static const identity = RigidTransform([
    1,
    0,
    0,
    0,
    1,
    0,
    0,
    0,
    1,
  ], Vec3(0, 0, 0));
  final List<double> r; // row-major 3x3
  final Vec3 t;

  Vec3 apply(Vec3 p) => Vec3(
    r[0] * p.x + r[1] * p.y + r[2] * p.z + t.x,
    r[3] * p.x + r[4] * p.y + r[5] * p.z + t.y,
    r[6] * p.x + r[7] * p.y + r[8] * p.z + t.z,
  );
  Vec3 rotate(Vec3 p) => Vec3(
    r[0] * p.x + r[1] * p.y + r[2] * p.z,
    r[3] * p.x + r[4] * p.y + r[5] * p.z,
    r[6] * p.x + r[7] * p.y + r[8] * p.z,
  );

  /// this ∘ other (apply other first).
  RigidTransform compose(RigidTransform o) {
    final m = List<double>.filled(9, 0);
    for (var i = 0; i < 3; i++) {
      for (var j = 0; j < 3; j++) {
        for (var k = 0; k < 3; k++) {
          m[i * 3 + j] += r[i * 3 + k] * o.r[k * 3 + j];
        }
      }
    }
    return RigidTransform(m, rotate(o.t) + t);
  }

  /// Rotation taking unit vector [from] onto unit vector [to] (Rodrigues).
  static RigidTransform rotationBetween(Vec3 from, Vec3 to) {
    final f = from.normalized(), tt = to.normalized();
    final v = f.cross(tt);
    final c = f.dot(tt);
    if (c > 1 - 1e-12) return identity;
    if (c < -1 + 1e-12) {
      // 180°: rotate about any axis perpendicular to f.
      final axis =
          (f.x.abs() < 0.9
                  ? f.cross(const Vec3(1, 0, 0))
                  : f.cross(const Vec3(0, 1, 0)))
              .normalized();
      return axisAngle(axis, math.pi);
    }
    final k = 1 / (1 + c);
    return RigidTransform([
      v.x * v.x * k + c, v.x * v.y * k - v.z, v.x * v.z * k + v.y, //
      v.y * v.x * k + v.z, v.y * v.y * k + c, v.y * v.z * k - v.x, //
      v.z * v.x * k - v.y, v.z * v.y * k + v.x, v.z * v.z * k + c,
    ], const Vec3(0, 0, 0));
  }

  static RigidTransform axisAngle(Vec3 axis, double angle) {
    final a = axis.normalized(),
        c = math.cos(angle),
        s = math.sin(angle),
        t = 1 - c;
    return RigidTransform([
      t * a.x * a.x + c, t * a.x * a.y - s * a.z, t * a.x * a.z + s * a.y, //
      t * a.x * a.y + s * a.z, t * a.y * a.y + c, t * a.y * a.z - s * a.x, //
      t * a.x * a.z - s * a.y, t * a.y * a.z + s * a.x, t * a.z * a.z + c,
    ], const Vec3(0, 0, 0));
  }

  Map<String, Object> toJson() => {
    'r': r,
    't': [t.x, t.y, t.z],
  };
  static RigidTransform fromJson(Map<String, dynamic> j) {
    final t = (j['t'] as List).cast<num>();
    return RigidTransform([
      for (final v in (j['r'] as List).cast<num>()) v.toDouble(),
    ], Vec3(t[0].toDouble(), t[1].toDouble(), t[2].toDouble()));
  }
}
