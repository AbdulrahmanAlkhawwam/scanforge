import 'dart:math' as math;

import '../core/keyframe.dart';

/// Depth noise model sigma(z) = a + b*z^2 (meters). Defaults are published
/// ballpark figures for phone LiDAR / ToF / ARCore depth-from-motion and are
/// labelled as estimates in the UI; calibration corrects the scale term.
class NoiseModel {
  const NoiseModel(this.a, this.b, this.relativeScale);
  final double a; // constant term, m
  final double b; // quadratic term, m / m^2
  /// 1-sigma relative scale/drift error before calibration (e.g. 0.01 = 1%).
  final double relativeScale;

  static NoiseModel forSensor(SensorKind s) => switch (s) {
    SensorKind.lidar => const NoiseModel(0.003, 0.0015, 0.008),
    SensorKind.tof => const NoiseModel(0.008, 0.010, 0.02),
    SensorKind.synthetic => const NoiseModel(0.002, 0.001, 0.001),
  };

  double sigmaZ(double z) => a + b * z * z;

  /// Combined 1-sigma 3D position noise for a pixel at depth z.
  double sigmaPoint(double z, double fx, {double sigmaPx = 0.5}) {
    final sz = sigmaZ(z);
    final sxy = z * sigmaPx / fx;
    return math.sqrt(sz * sz + 2 * sxy * sxy);
  }

  /// Floor on fused uncertainty: averaging cannot remove systematic error.
  double get systematicFloor => a * 0.5;
}
