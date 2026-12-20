import 'dart:math' as math;
import 'dart:typed_data';

import '../core/geometry.dart';
import 'png.dart';

class TextureAtlas {
  TextureAtlas(this.width, this.height, this.rgb, this.uvs);
  final int width, height;
  final Uint8List rgb;

  /// 6 floats per triangle (u,v for each corner, OBJ convention v=0 bottom).
  final Float32List uvs;
  Uint8List toPng() => encodePngRgb(width, height, rgb);
}

/// Bakes per-vertex colors into a texture: every triangle gets its own
/// [cell]x[cell] patch (gradient-filled), so programs that ignore vertex
/// colors (3ds Max, AutoCAD, SketchUp) still show the scanned color.
TextureAtlas bakeAtlas(TriMesh mesh, {int cell = 4, int maxSize = 8192}) {
  final n = math.max(1, mesh.triangleCount);
  var c = cell;
  var perRow = math.sqrt(n).ceil();
  while (perRow * c > maxSize && c > 2) {
    c--;
  }
  if (perRow * c > maxSize) perRow = maxSize ~/ c; // extremely large meshes
  final rows = (n / perRow).ceil();
  final w = perRow * c, h = math.min(maxSize, math.max(c, rows * c));
  final rgb = Uint8List(w * h * 3);
  final uvs = Float32List(mesh.triangleCount * 6);
  final col = mesh.colors, idx = mesh.indices;
  for (var t = 0; t < mesh.triangleCount; t++) {
    final x0 = (t % perRow) * c, y0 = (t ~/ perRow) * c;
    if (y0 >= h) break;
    final ia = idx[t * 3], ib = idx[t * 3 + 1], ic = idx[t * 3 + 2];
    // Corner pixel-centre positions inside the cell.
    final ax = x0 + 0.5, ay = y0 + 0.5, bx = x0 + c - 0.5, cy = y0 + c - 0.5;
    uvs[t * 6] = ax / w;
    uvs[t * 6 + 1] = 1 - ay / h;
    uvs[t * 6 + 2] = bx / w;
    uvs[t * 6 + 3] = 1 - ay / h;
    uvs[t * 6 + 4] = ax / w;
    uvs[t * 6 + 5] = 1 - cy / h;
    for (var py = 0; py < c; py++) {
      for (var px = 0; px < c; px++) {
        final u = c == 1 ? 0.0 : (px / (c - 1)).clamp(0.0, 1.0);
        final v = c == 1 ? 0.0 : (py / (c - 1)).clamp(0.0, 1.0);
        var wa = 1 - u - v, wb = u, wc = v;
        if (wa < 0) {
          final s = wb + wc;
          wb /= s;
          wc /= s;
          wa = 0;
        }
        final o = ((y0 + py) * w + x0 + px) * 3;
        for (var k = 0; k < 3; k++) {
          rgb[o + k] =
              (col[ia * 3 + k] * wa +
                      col[ib * 3 + k] * wb +
                      col[ic * 3 + k] * wc)
                  .round()
                  .clamp(0, 255);
        }
      }
    }
  }
  return TextureAtlas(w, h, rgb, uvs);
}
