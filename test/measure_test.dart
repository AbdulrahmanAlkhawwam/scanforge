import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:scanforge/core/geometry.dart';
import 'package:scanforge/core/keyframe.dart';
import 'package:scanforge/geometry/calibration.dart';
import 'package:scanforge/geometry/measure.dart';
import 'package:scanforge/geometry/noise_model.dart';
import 'package:scanforge/geometry/ransac_plane.dart';

double gauss(math.Random r, double sigma) {
  final u1 = 1.0 - r.nextDouble(), u2 = r.nextDouble();
  return sigma * math.sqrt(-2 * math.log(u1)) * math.cos(2 * math.pi * u2);
}

Plane horizontal(double y, {double ny = 1}) => Plane(
  normal: Vec3(0, ny, 0),
  d: -ny * y,
  inliers: 5000,
  rms: 0.002,
  centroid: Vec3(0, y, 0),
);

Plane vertical(double x) => Plane(
  normal: const Vec3(1, 0, 0),
  d: -x,
  inliers: 5000,
  rms: 0.002,
  centroid: Vec3(x, 1, 1),
);

void main() {
  group('measurePoints', () {
    test('length is exact (scale 1, no calibration)', () {
      final m = measurePoints(
        const Vec3(0, 0, 0),
        0.001,
        const Vec3(3, 4, 0),
        0.001,
        Calibration.none,
        defaultRelative: 0,
      );
      expect(m.length, closeTo(5, 1e-12));
      expect(m.kind, MeasureKind.pointToPoint);
      expect(m.ci95, closeTo(2 * m.sigma, 1e-15));
    });

    test('sigma grows with the input sigmas', () {
      double sig(double sa, double sb) => measurePoints(
        const Vec3(0, 0, 0),
        sa,
        const Vec3(1, 0, 0),
        sb,
        Calibration.none,
        defaultRelative: 0,
      ).sigma;
      expect(sig(0.01, 0.01), greaterThan(sig(0.005, 0.005)));
      expect(sig(0.01, 0.02), greaterThan(sig(0.01, 0.01)));
      expect(sig(0.01, 0.01), closeTo(math.sqrt(2) * 0.01, 1e-12));
    });

    test('with Calibration.none the defaultRelative term is used', () {
      final m = measurePoints(
        const Vec3(0, 0, 0),
        0,
        const Vec3(2, 0, 0),
        0,
        Calibration.none,
        defaultRelative: 0.02,
      );
      expect(m.sigma, closeTo(0.02 * 2, 1e-12));
    });

    test(
      'Monte Carlo: empirical length std matches reported sigma within 10%',
      () {
        final r = math.Random(31337);
        const sigmaPos = 0.005;
        const a = Vec3(0, 0, 0), b = Vec3(2, 0, 0);
        final reported = measurePoints(
          a,
          sigmaPos,
          b,
          sigmaPos,
          Calibration.none,
          defaultRelative: 0,
        ).sigma;
        final lengths = <double>[];
        for (var i = 0; i < 5000; i++) {
          final pa = Vec3(
            a.x + gauss(r, sigmaPos),
            a.y + gauss(r, sigmaPos),
            a.z + gauss(r, sigmaPos),
          );
          final pb = Vec3(
            b.x + gauss(r, sigmaPos),
            b.y + gauss(r, sigmaPos),
            b.z + gauss(r, sigmaPos),
          );
          lengths.add((pb - pa).length);
        }
        final mean = lengths.reduce((x, y) => x + y) / lengths.length;
        var v = 0.0;
        for (final l in lengths) {
          v += (l - mean) * (l - mean);
        }
        final empirical = math.sqrt(v / (lengths.length - 1));
        expect(
          (empirical - reported).abs() / reported,
          lessThan(0.10),
          reason: 'empirical $empirical vs reported $reported',
        );
      },
    );
  });

  group('calibration', () {
    test(
      'a single reference (measured 1.0, true 1.01) scales length by 1.01',
      () {
        const cal = Calibration(
          references: [
            CalibrationReference(
              measured: 1.0,
              measuredSigma: 0.001,
              trueLength: 1.01,
              trueSigma: 0.001,
            ),
          ],
        );
        expect(cal.scale, closeTo(1.01, 1e-12));
        final m = measurePoints(
          const Vec3(0, 0, 0),
          0.001,
          const Vec3(2, 0, 0),
          0.001,
          cal,
          defaultRelative: 0.5,
        );
        expect(m.length, closeTo(2.02, 1e-12));
        // Calibrated: the sensor default is ignored in favour of the cal error.
        expect(m.sigma, lessThan(0.5 * 2));
      },
    );

    test('multiple references: inverse-variance weighted scale and smaller relativeSigma', () {
      const r1 = CalibrationReference(
        measured: 1.0,
        measuredSigma: 0.01,
        trueLength: 1.01,
        trueSigma: 0.01,
      );
      const r2 = CalibrationReference(
        measured: 2.0,
        measuredSigma: 0.01,
        trueLength: 2.04,
        trueSigma: 0.01,
      );
      const cal = Calibration(references: [r1, r2]);

      final w1 = 1 / math.pow(r1.relativeSigma, 2);
      final w2 = 1 / math.pow(r2.relativeSigma, 2);
      final expectedScale = (w1 * r1.scale + w2 * r2.scale) / (w1 + w2);
      expect(cal.scale, closeTo(expectedScale, 1e-12));
      // Weighted toward the reference with the smaller relative error.
      expect(cal.scale, greaterThan(1.01));
      expect(cal.scale, lessThan(1.02));

      expect(cal.relativeSigma, closeTo(math.sqrt(1 / (w1 + w2)), 1e-12));
      expect(cal.relativeSigma, lessThan(r1.relativeSigma));
      expect(cal.relativeSigma, lessThan(r2.relativeSigma));
    });

    test('Calibration.none is identity with zero relative sigma', () {
      expect(Calibration.none.scale, 1);
      expect(Calibration.none.relativeSigma, 0);
      expect(Calibration.none.isCalibrated, isFalse);
    });
  });

  group('measurePlanes', () {
    test('perpendicular planes return null', () {
      final floor = horizontal(0);
      final wall = vertical(3);
      expect(
        measurePlanes(
          floor,
          wall,
          Calibration.none,
          defaultRelative: 0.01,
          systematicFloor: 0.001,
        ),
        isNull,
      );
    });

    test('parallel planes give the correct distance', () {
      final floor = horizontal(0);
      final ceiling = horizontal(2.5, ny: -1); // normal flipped: still parallel
      final m = measurePlanes(
        floor,
        ceiling,
        Calibration.none,
        defaultRelative: 0,
        systematicFloor: 0.001,
      );
      expect(m, isNotNull);
      expect(m!.length, closeTo(2.5, 1e-9));
      expect(m.kind, MeasureKind.planeToPlane);
      final sp = floor.offsetSigma(0.001), sq = ceiling.offsetSigma(0.001);
      expect(m.sigma, closeTo(math.sqrt(sp * sp + sq * sq), 1e-12));
    });

    test('wall-to-wall distance along x', () {
      final m = measurePlanes(
        vertical(0),
        vertical(4),
        Calibration.none,
        defaultRelative: 0,
        systematicFloor: 0.001,
      );
      expect(m!.length, closeTo(4, 1e-9));
    });
  });

  group('MeasureSpec', () {
    final noise = NoiseModel.forSensor(SensorKind.lidar);
    final planes = [horizontal(0), horizontal(2.5, ny: -1), vertical(3)];

    test('point spec JSON round-trip preserves fields', () {
      final spec = MeasureSpec.points(
        const Vec3(0.1, 0.2, 0.3),
        0.004,
        const Vec3(1.1, 2.2, 3.3),
        0.005,
        label: 'desk',
      );
      final back = MeasureSpec.fromJson(spec.toJson());
      expect(back.kind, MeasureKind.pointToPoint);
      expect(back.a!.x, spec.a!.x);
      expect(back.a!.y, spec.a!.y);
      expect(back.a!.z, spec.a!.z);
      expect(back.b!.x, spec.b!.x);
      expect(back.b!.y, spec.b!.y);
      expect(back.b!.z, spec.b!.z);
      expect(back.sigmaA, spec.sigmaA);
      expect(back.sigmaB, spec.sigmaB);
      expect(back.label, 'desk');
    });

    test('plane spec JSON round-trip preserves indices', () {
      final spec = MeasureSpec.planes(0, 1, label: 'height');
      final back = MeasureSpec.fromJson(spec.toJson());
      expect(back.kind, MeasureKind.planeToPlane);
      expect(back.planeA, 0);
      expect(back.planeB, 1);
      expect(back.label, 'height');
    });

    test('point evaluate() matches direct measurePoints call', () {
      const a = Vec3(0, 0, 0), b = Vec3(1, 2, 2);
      const cal = Calibration(
        references: [
          CalibrationReference(
            measured: 1,
            measuredSigma: 0.002,
            trueLength: 1.01,
            trueSigma: 0.001,
          ),
        ],
      );
      final spec = MeasureSpec.points(a, 0.003, b, 0.004, label: 'x');
      final viaSpec = spec.evaluate(planes, cal, noise)!;
      final direct = measurePoints(
        a,
        0.003,
        b,
        0.004,
        cal,
        defaultRelative: noise.relativeScale,
      );
      expect(viaSpec.length, closeTo(direct.length, 1e-12));
      expect(viaSpec.sigma, closeTo(direct.sigma, 1e-12));
      expect(viaSpec.label, 'x');
    });

    test('plane evaluate() matches direct measurePlanes call', () {
      final spec = MeasureSpec.planes(0, 1);
      final viaSpec = spec.evaluate(planes, Calibration.none, noise)!;
      final direct = measurePlanes(
        planes[0],
        planes[1],
        Calibration.none,
        defaultRelative: noise.relativeScale,
        systematicFloor: noise.systematicFloor,
      )!;
      expect(viaSpec.length, closeTo(direct.length, 1e-12));
      expect(viaSpec.sigma, closeTo(direct.sigma, 1e-12));
    });

    test('plane evaluate() returns null for out-of-range plane index', () {
      expect(
        MeasureSpec.planes(0, 9).evaluate(planes, Calibration.none, noise),
        isNull,
      );
    });
  });
}
