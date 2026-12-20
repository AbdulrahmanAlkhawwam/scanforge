import 'dart:math' as math;
import 'dart:typed_data';

/// sRGB <-> linear helpers; colors are averaged in linear light so fused
/// colors are not darkened (more lifelike).
final Float32List srgbToLinear = Float32List.fromList(
  List.generate(256, (i) {
    final c = i / 255.0;
    return c <= 0.04045
        ? c / 12.92
        : math.pow((c + 0.055) / 1.055, 2.4).toDouble();
  }),
);

int linearToSrgb(double l) {
  if (!(l > 0)) return 0;
  if (l >= 1) return 255;
  final c = l <= 0.0031308 ? l * 12.92 : 1.055 * math.pow(l, 1 / 2.4) - 0.055;
  return (c * 255 + 0.5).floor().clamp(0, 255);
}
