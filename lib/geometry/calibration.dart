import 'dart:math' as math;

/// One user reference: a scanned length and its known true length.
class CalibrationReference {
  const CalibrationReference({
    required this.measured,
    required this.measuredSigma,
    required this.trueLength,
    required this.trueSigma,
  });
  final double measured, measuredSigma, trueLength, trueSigma;

  double get scale => trueLength / measured;
  double get relativeSigma => math.sqrt(
    math.pow(measuredSigma / measured, 2) + math.pow(trueSigma / trueLength, 2),
  );

  Map<String, Object> toJson() => {
    'measured': measured,
    'measuredSigma': measuredSigma,
    'trueLength': trueLength,
    'trueSigma': trueSigma,
  };
  static CalibrationReference fromJson(Map<String, dynamic> j) =>
      CalibrationReference(
        measured: (j['measured'] as num).toDouble(),
        measuredSigma: (j['measuredSigma'] as num).toDouble(),
        trueLength: (j['trueLength'] as num).toDouble(),
        trueSigma: (j['trueSigma'] as num).toDouble(),
      );
}

/// Uniform scale correction estimated from one or more known references
/// (inverse-variance weighted mean). Scan-frame lengths × [scale] = true.
class Calibration {
  const Calibration({this.references = const []});
  static const none = Calibration();

  final List<CalibrationReference> references;
  bool get isCalibrated => references.isNotEmpty;

  double get scale {
    if (references.isEmpty) return 1;
    var sw = 0.0, s = 0.0;
    for (final r in references) {
      final w = 1 / math.pow(r.relativeSigma, 2);
      sw += w;
      s += w * r.scale;
    }
    return s / sw;
  }

  /// 1-sigma relative error of [scale].
  double get relativeSigma {
    if (references.isEmpty) return 0;
    var sw = 0.0;
    for (final r in references) {
      sw += 1 / math.pow(r.relativeSigma, 2);
    }
    return math.sqrt(1 / sw);
  }

  Calibration add(CalibrationReference r) =>
      Calibration(references: [...references, r]);

  Map<String, Object> toJson() => {
    'references': [for (final r in references) r.toJson()],
  };
  static Calibration fromJson(Map<String, dynamic> j) => Calibration(
    references: [
      for (final r in (j['references'] as List? ?? const []))
        CalibrationReference.fromJson(r as Map<String, dynamic>),
    ],
  );
}
