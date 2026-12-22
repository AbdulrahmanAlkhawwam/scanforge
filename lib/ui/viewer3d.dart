import 'dart:math' as math;
import 'dart:typed_data';
import 'dart:ui' show Vertices, VertexMode;

import 'package:flutter/material.dart';

import '../core/geometry.dart';

enum RenderMode { cloud, mesh }

/// Orbit camera around [target]; Y is up.
class OrbitCamera {
  OrbitCamera({
    this.yaw = 0.6,
    this.pitch = 0.5,
    this.distance = 5,
    this.target = const Vec3(0, 1, 0),
  });
  double yaw, pitch, distance;
  Vec3 target;

  /// Returns (sx, sy, depth) for a world point; depth <= 0 means behind.
  (double, double, double) project(double x, double y, double z, Size size) {
    final cy = math.cos(yaw),
        sy = math.sin(yaw),
        cp = math.cos(pitch),
        sp = math.sin(pitch);
    final px = x - target.x, py = y - target.y, pz = z - target.z;
    final x1 = cy * px - sy * pz, z1 = sy * px + cy * pz;
    final y2 = cp * py - sp * z1, z2 = sp * py + cp * z1;
    final depth = distance - z2;
    final f = size.shortestSide * 1.1;
    return (
      size.width / 2 + f * x1 / depth,
      size.height / 2 - f * y2 / depth,
      depth,
    );
  }
}

class Viewer3D extends StatefulWidget {
  const Viewer3D({
    super.key,
    required this.cloud,
    this.mesh,
    this.mode = RenderMode.cloud,
    this.onPick,
    this.markers = const [],
    this.lines = const [],
    this.autoFit = true,
  });

  final PointCloud cloud;
  final TriMesh? mesh;
  final RenderMode mode;

  /// Called with the index of the tapped cloud point.
  final void Function(int index)? onPick;
  final List<Vec3> markers;
  final List<(Vec3, Vec3, String)> lines;
  final bool autoFit;

  @override
  State<Viewer3D> createState() => _Viewer3DState();
}

class _Viewer3DState extends State<Viewer3D> {
  final cam = OrbitCamera();
  bool _fitted = false;
  double _startDist = 5;
  bool _interacting = false;
  Size _size = Size.zero;

  void _fit() {
    final b = widget.cloud.bounds();
    if (b.isEmpty) return;
    cam.target = b.center;
    final s = b.size;
    cam.distance = math.max(0.5, math.max(s.x, math.max(s.y, s.z)) * 1.6);
    _fitted = true;
  }

  @override
  void didUpdateWidget(covariant Viewer3D old) {
    super.didUpdateWidget(old);
    if (!_fitted && widget.autoFit) _fit();
  }

  void _tap(Offset p) {
    final c = widget.cloud;
    if (widget.onPick == null || c.isEmpty) return;
    var best = -1;
    var bestScore = double.infinity;
    const radius = 22.0;
    // Prefer the nearest (smallest depth) point under the finger.
    final step = math.max(1, c.length ~/ 400000);
    for (var i = 0; i < c.length; i += step) {
      final (sx, sy, d) = cam.project(c.x(i), c.y(i), c.z(i), _size);
      if (d <= 0) continue;
      final dx = sx - p.dx, dy = sy - p.dy;
      final r2 = dx * dx + dy * dy;
      if (r2 > radius * radius) continue;
      final score = d + math.sqrt(r2) * 0.002 * d;
      if (score < bestScore) {
        bestScore = score;
        best = i;
      }
    }
    if (best >= 0) widget.onPick!(best);
  }

  @override
  Widget build(BuildContext context) {
    if (!_fitted && widget.autoFit) _fit();
    return LayoutBuilder(
      builder: (context, box) {
        _size = box.biggest;
        return GestureDetector(
          onScaleStart: (_) => setState(() {
            _startDist = cam.distance;
            _interacting = true;
          }),
          onScaleEnd: (_) => setState(() => _interacting = false),
          onScaleUpdate: (d) => setState(() {
            if (d.pointerCount >= 2) {
              cam.distance = (_startDist / d.scale).clamp(0.1, 200);
            } else {
              cam.yaw -= d.focalPointDelta.dx * 0.01;
              cam.pitch = (cam.pitch + d.focalPointDelta.dy * 0.01).clamp(
                -1.55,
                1.55,
              );
            }
          }),
          onTapUp: (d) => _tap(d.localPosition),
          onDoubleTap: () => setState(_fit),
          child: CustomPaint(
            size: Size.infinite,
            painter: _ScenePainter(
              cam: cam,
              cloud: widget.cloud,
              mesh: widget.mesh,
              mode: widget.mode,
              markers: widget.markers,
              lines: widget.lines,
              version: Object.hash(
                cam.yaw,
                cam.pitch,
                cam.distance,
                cam.target.x,
                _interacting,
              ),
              // Level of detail: light while moving, full when still.
              pointBudget: _interacting ? 35000 : 150000,
              triBudget: _interacting ? 30000 : 150000,
            ),
          ),
        );
      },
    );
  }
}

class _ScenePainter extends CustomPainter {
  _ScenePainter({
    required this.cam,
    required this.cloud,
    required this.mesh,
    required this.mode,
    required this.markers,
    required this.lines,
    required this.version,
    required this.pointBudget,
    required this.triBudget,
  });

  final OrbitCamera cam;
  final PointCloud cloud;
  final TriMesh? mesh;
  final RenderMode mode;
  final List<Vec3> markers;
  final List<(Vec3, Vec3, String)> lines;
  final int version;
  final int pointBudget, triBudget;

  static const _buckets = 512;

  @override
  void paint(Canvas canvas, Size size) {
    canvas.drawRect(
      Offset.zero & size,
      Paint()..color = const Color(0xFF101418),
    );
    if (mode == RenderMode.mesh && mesh != null && mesh!.triangleCount > 0) {
      _paintMesh(canvas, size, mesh!);
    } else {
      _paintCloud(canvas, size);
    }
    final mp = Paint()..color = Colors.amberAccent;
    for (final m in markers) {
      final (x, y, d) = cam.project(m.x, m.y, m.z, size);
      if (d > 0) canvas.drawCircle(Offset(x, y), 6, mp);
    }
    final lp = Paint()
      ..color = Colors.amberAccent
      ..strokeWidth = 2;
    for (final (a, b, label) in lines) {
      final (ax, ay, ad) = cam.project(a.x, a.y, a.z, size);
      final (bx, by, bd) = cam.project(b.x, b.y, b.z, size);
      if (ad <= 0 || bd <= 0) continue;
      canvas.drawLine(Offset(ax, ay), Offset(bx, by), lp);
      final tp = TextPainter(
        text: TextSpan(
          text: label,
          style: const TextStyle(
            color: Colors.black,
            fontFamily: 'Roboto',
            fontSize: 12,
            fontWeight: FontWeight.w600,
          ),
        ),
        textDirection: TextDirection.ltr,
      )..layout();
      final c = Offset((ax + bx) / 2, (ay + by) / 2);
      final r = Rect.fromCenter(
        center: c,
        width: tp.width + 10,
        height: tp.height + 6,
      );
      canvas.drawRRect(
        RRect.fromRectAndRadius(r, const Radius.circular(4)),
        Paint()..color = Colors.amberAccent,
      );
      tp.paint(canvas, r.topLeft + const Offset(5, 3));
    }
  }

  void _paintCloud(Canvas canvas, Size size) {
    final c = cloud;
    if (c.isEmpty) return;
    final step = math.max(1, (c.length / pointBudget).ceil());
    final n = (c.length + step - 1) ~/ step;
    final sx = Float32List(n), sy = Float32List(n), dep = Float32List(n);
    final ids = Int32List(n);
    var dMin = double.infinity, dMax = 0.0, m = 0;
    for (var i = 0; i < c.length; i += step) {
      final (x, y, d) = cam.project(c.x(i), c.y(i), c.z(i), size);
      if (d <= 0.01) continue;
      sx[m] = x;
      sy[m] = y;
      dep[m] = d;
      ids[m] = i;
      if (d < dMin) dMin = d;
      if (d > dMax) dMax = d;
      m++;
    }
    final order = _depthOrder(dep, m, dMin, dMax);
    final pos = Float32List(m * 6);
    final colors = Int32List(m * 3);
    final col = c.colors;
    final f = size.shortestSide * 1.1;
    for (var k = 0; k < m; k++) {
      final j = order[k];
      // Point splat sized to roughly one voxel on screen, at least 1.5 px.
      final r = math.max(1.5, f * 0.012 / dep[j]);
      final x = sx[j], y = sy[j];
      pos
        ..[k * 6] = x - r
        ..[k * 6 + 1] = y + r
        ..[k * 6 + 2] = x + r
        ..[k * 6 + 3] = y + r
        ..[k * 6 + 4] = x
        ..[k * 6 + 5] = y - r * 1.4;
      final i = ids[j];
      final argb =
          0xFF000000 |
          (col[i * 3] << 16) |
          (col[i * 3 + 1] << 8) |
          col[i * 3 + 2];
      colors[k * 3] = argb;
      colors[k * 3 + 1] = argb;
      colors[k * 3 + 2] = argb;
    }
    canvas.drawVertices(
      Vertices.raw(VertexMode.triangles, pos, colors: colors),
      BlendMode.dst,
      Paint(),
    );
  }

  void _paintMesh(Canvas canvas, Size size, TriMesh mesh) {
    final v = mesh.vertices, idx = mesh.indices, col = mesh.colors;
    final nv = mesh.vertexCount;
    final px = Float32List(nv), py = Float32List(nv), pd = Float32List(nv);
    for (var i = 0; i < nv; i++) {
      final (x, y, d) = cam.project(v[i * 3], v[i * 3 + 1], v[i * 3 + 2], size);
      px[i] = x;
      py[i] = y;
      pd[i] = d;
    }
    final step = math.max(1, (mesh.triangleCount / triBudget).ceil());
    final nt = (mesh.triangleCount + step - 1) ~/ step;
    final dep = Float32List(nt);
    final tri = Int32List(nt);
    var m = 0;
    var dMin = double.infinity, dMax = 0.0;
    // Light from the camera direction plus a little from above.
    final cyw = math.cos(cam.yaw),
        syw = math.sin(cam.yaw),
        cp = math.cos(cam.pitch),
        sp = math.sin(cam.pitch);
    final viewDir =
        Vec3(-syw * cp, sp, cyw * cp) * -1; // towards camera, in world
    for (var t = 0; t < mesh.triangleCount; t += step) {
      final a = idx[t * 3], b = idx[t * 3 + 1], c = idx[t * 3 + 2];
      if (pd[a] <= 0.01 || pd[b] <= 0.01 || pd[c] <= 0.01) continue;
      final d = (pd[a] + pd[b] + pd[c]) / 3;
      dep[m] = d;
      tri[m] = t;
      if (d < dMin) dMin = d;
      if (d > dMax) dMax = d;
      m++;
    }
    final order = _depthOrder(dep, m, dMin, dMax);
    final pos = Float32List(m * 6);
    final colors = Int32List(m * 3);
    for (var k = 0; k < m; k++) {
      final t = tri[order[k]];
      final ia = idx[t * 3], ib = idx[t * 3 + 1], ic = idx[t * 3 + 2];
      final pa = Vec3(v[ia * 3], v[ia * 3 + 1], v[ia * 3 + 2]);
      final n = (Vec3(v[ib * 3], v[ib * 3 + 1], v[ib * 3 + 2]) - pa)
          .cross(Vec3(v[ic * 3], v[ic * 3 + 1], v[ic * 3 + 2]) - pa)
          .normalized();
      final shade =
          0.55 + 0.45 * (n.dot(viewDir).abs() * 0.8 + n.y.abs() * 0.2);
      var o = 0;
      for (final vi in [ia, ib, ic]) {
        pos[k * 6 + o * 2] = px[vi];
        pos[k * 6 + o * 2 + 1] = py[vi];
        final r = (col[vi * 3] * shade).round().clamp(0, 255);
        final g = (col[vi * 3 + 1] * shade).round().clamp(0, 255);
        final b = (col[vi * 3 + 2] * shade).round().clamp(0, 255);
        colors[k * 3 + o] = 0xFF000000 | (r << 16) | (g << 8) | b;
        o++;
      }
    }
    canvas.drawVertices(
      Vertices.raw(VertexMode.triangles, pos, colors: colors),
      BlendMode.dst,
      Paint(),
    );
  }

  /// Back-to-front order via bucket sort on depth (painter's algorithm).
  Int32List _depthOrder(Float32List dep, int m, double dMin, double dMax) {
    final counts = Int32List(_buckets + 1);
    final range = math.max(1e-6, dMax - dMin);
    final bucket = Int32List(m);
    for (var i = 0; i < m; i++) {
      final b =
          (_buckets - 1 - ((dep[i] - dMin) / range * (_buckets - 1)).floor())
              .clamp(0, _buckets - 1);
      bucket[i] = b;
      counts[b + 1]++;
    }
    for (var i = 0; i < _buckets; i++) {
      counts[i + 1] += counts[i];
    }
    final out = Int32List(m);
    for (var i = 0; i < m; i++) {
      out[counts[bucket[i]]++] = i;
    }
    return out;
  }

  @override
  bool shouldRepaint(covariant _ScenePainter old) =>
      old.version != version ||
      old.cloud != cloud ||
      old.mesh != mesh ||
      old.mode != mode ||
      old.markers != markers ||
      old.lines != lines;
}

/// Top-down floor plan: walls plus labelled dimensions.
class FloorPlanView extends StatelessWidget {
  const FloorPlanView({super.key, required this.walls, required this.dims});
  final List<(Vec3, Vec3)> walls;
  final List<(Vec3, Vec3, String)> dims;

  @override
  Widget build(BuildContext context) =>
      CustomPaint(size: Size.infinite, painter: _PlanPainter(walls, dims));
}

class _PlanPainter extends CustomPainter {
  _PlanPainter(this.walls, this.dims);
  final List<(Vec3, Vec3)> walls;
  final List<(Vec3, Vec3, String)> dims;

  @override
  void paint(Canvas canvas, Size size) {
    canvas.drawRect(
      Offset.zero & size,
      Paint()..color = const Color(0xFFF7F5EF),
    );
    if (walls.isEmpty) {
      final tp = TextPainter(
        text: const TextSpan(
          text: 'No walls detected',
          style: TextStyle(color: Colors.black54),
        ),
        textDirection: TextDirection.ltr,
      )..layout();
      tp.paint(canvas, size.center(Offset(-tp.width / 2, 0)));
      return;
    }
    final b = Aabb.empty();
    for (final (a, c) in walls) {
      b.include(a.x, 0, a.z);
      b.include(c.x, 0, c.z);
    }
    final s = b.size;
    final scale = math.min(size.width / (s.x + 1.2), size.height / (s.z + 1.2));
    Offset map(Vec3 p) => Offset(
      size.width / 2 + (p.x - b.center.x) * scale,
      size.height / 2 + (p.z - b.center.z) * scale,
    );
    // 0.5 m grid.
    final grid = Paint()..color = const Color(0x22000000);
    for (var x = (b.minX - 1).floorToDouble(); x <= b.maxX + 1; x += 0.5) {
      canvas.drawLine(
        map(Vec3(x, 0, b.minZ - 1)),
        map(Vec3(x, 0, b.maxZ + 1)),
        grid,
      );
    }
    for (var z = (b.minZ - 1).floorToDouble(); z <= b.maxZ + 1; z += 0.5) {
      canvas.drawLine(
        map(Vec3(b.minX - 1, 0, z)),
        map(Vec3(b.maxX + 1, 0, z)),
        grid,
      );
    }
    final wp = Paint()
      ..color = Colors.black87
      ..strokeWidth = 5
      ..strokeCap = StrokeCap.square;
    for (final (a, c) in walls) {
      canvas.drawLine(map(a), map(c), wp);
    }
    final dp = Paint()
      ..color = Colors.indigo
      ..strokeWidth = 1.5;
    for (var i = 0; i < dims.length; i++) {
      final (a, c, label) = dims[i];
      final pa = map(a), pc = map(c);
      canvas.drawLine(pa, pc, dp);
      canvas.drawCircle(pa, 3, dp);
      canvas.drawCircle(pc, 3, dp);
      final tp = TextPainter(
        text: TextSpan(
          text: label,
          style: const TextStyle(
            color: Colors.indigo,
            fontFamily: 'Roboto',
            fontSize: 13,
            fontWeight: FontWeight.w600,
            backgroundColor: Color(0xEEF7F5EF),
          ),
        ),
        textDirection: TextDirection.ltr,
      )..layout();
      // Stagger labels along their lines so crossing dimensions don't overlap.
      final t = dims.length > 1 ? (i.isEven ? 0.3 : 0.7) : 0.5;
      tp.paint(
        canvas,
        Offset.lerp(pa, pc, t)! - Offset(tp.width / 2, tp.height / 2),
      );
    }
  }

  @override
  bool shouldRepaint(covariant _PlanPainter old) =>
      old.walls != walls || old.dims != dims;
}
