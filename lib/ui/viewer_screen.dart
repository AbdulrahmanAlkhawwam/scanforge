import 'dart:math' as math;
import 'dart:math' show sqrt;

import 'package:flutter/material.dart';
import 'package:path_provider/path_provider.dart';
import 'package:share_plus/share_plus.dart';

import 'dart:io';

import '../core/geometry.dart';
import '../export/export_service.dart';
import '../export/exporters.dart' show formatLength;
import '../geometry/calibration.dart';
import '../geometry/extent.dart';
import '../geometry/measure.dart';
import '../geometry/ransac_plane.dart';
import '../pipeline/scan_engine.dart';
import '../storage/project_store.dart';
import 'viewer3d.dart';

enum ViewTab { cloud, mesh, plan }

class ViewerScreen extends StatefulWidget {
  const ViewerScreen({
    super.key,
    required this.store,
    required this.result,
    required this.projectId,
    required this.name,
  });
  final ProjectStore store;
  final ScanResult result;
  final String projectId, name;

  @override
  State<ViewerScreen> createState() => _ViewerScreenState();
}

class _ViewerScreenState extends State<ViewerScreen> {
  ViewTab _tab = ViewTab.cloud;
  int? _firstPick;
  bool _snapPlanes = true;

  ScanResult get r => widget.result;

  Future<void> _save() =>
      widget.store.save(r, id: widget.projectId, name: widget.name);

  /// Plane a point belongs to (within 2.5 σ of the fit and 3 cm), or null.
  int? _planeOf(Vec3 p) {
    int? best;
    var bestInliers = 0;
    for (var i = 0; i < r.planes.length; i++) {
      final pl = r.planes[i];
      final tol = (pl.rms * 2.5).clamp(0.006, 0.03);
      if (pl.distance(p).abs() < tol && pl.inliers > bestInliers) {
        best = i;
        bestInliers = pl.inliers;
      }
    }
    return best;
  }

  void _onPick(int i) {
    final c = r.visibleCloud;
    if (_firstPick == null) {
      setState(() => _firstPick = i);
      return;
    }
    final j = _firstPick!;
    _firstPick = null;
    if (i == j) {
      setState(() {});
      return;
    }
    final a = Vec3(c.x(j), c.y(j), c.z(j)), b = Vec3(c.x(i), c.y(i), c.z(i));
    MeasureSpec spec = MeasureSpec.points(a, c.sigma(j), b, c.sigma(i));
    if (_snapPlanes) {
      final pa = _planeOf(a), pb = _planeOf(b);
      if (pa != null && pb != null && pa != pb) {
        final ps = MeasureSpec.planes(pa, pb);
        // Only use plane-to-plane if the planes are parallel (e.g. two walls).
        if (ps.evaluate(r.planes, r.calibration, r.noise) != null) spec = ps;
      }
    }
    spec.label = 'M${r.measurements.length + 1}';
    setState(() => r.measurements.add(spec));
    _save();
  }

  String _fmt(Measurement m) =>
      '${formatLength(m.length)} ± ${formatLength(m.ci95)}';

  Future<void> _calibrate() async {
    final ms = [...r.roomDimensions(), ...r.userMeasurements()];
    if (ms.isEmpty) {
      ScaffoldMessenger.of(context).showSnackBar(
        const SnackBar(
          content: Text(
            'Measure a known length first (e.g. a door width, a tape-measured wall or a 1 m reference bar).',
          ),
        ),
      );
      return;
    }
    var sel = 0;
    final trueCtl = TextEditingController(),
        tolCtl = TextEditingController(text: '1');
    final ok = await showDialog<bool>(
      context: context,
      builder: (ctx) => StatefulBuilder(
        builder: (ctx, set) => AlertDialog(
          title: const Text('Calibrate scale'),
          content: SingleChildScrollView(
            child: Column(
              mainAxisSize: MainAxisSize.min,
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                const Text(
                  'Pick a scanned length and enter its true value measured with a tape or laser. '
                  'Longer references give better calibration; several references are averaged.',
                ),
                const SizedBox(height: 12),
                DropdownButton<int>(
                  isExpanded: true,
                  value: sel,
                  items: [
                    for (var i = 0; i < ms.length; i++)
                      DropdownMenuItem(
                        value: i,
                        child: Text('${ms[i].label}: ${_fmt(ms[i])}'),
                      ),
                  ],
                  onChanged: (v) => set(() => sel = v ?? 0),
                ),
                TextField(
                  controller: trueCtl,
                  keyboardType: const TextInputType.numberWithOptions(
                    decimal: true,
                  ),
                  decoration: const InputDecoration(
                    labelText: 'True length (mm)',
                  ),
                ),
                TextField(
                  controller: tolCtl,
                  keyboardType: const TextInputType.numberWithOptions(
                    decimal: true,
                  ),
                  decoration: const InputDecoration(
                    labelText: 'Reference tolerance ± (mm)',
                  ),
                ),
              ],
            ),
          ),
          actions: [
            if (r.calibration.isCalibrated)
              TextButton(
                onPressed: () {
                  r.calibration = Calibration.none;
                  Navigator.pop(ctx, true);
                },
                child: const Text('Reset'),
              ),
            TextButton(
              onPressed: () => Navigator.pop(ctx, false),
              child: const Text('Cancel'),
            ),
            FilledButton(
              onPressed: () {
                final t = double.tryParse(trueCtl.text.replaceAll(',', '.'));
                final tol =
                    double.tryParse(tolCtl.text.replaceAll(',', '.')) ?? 1;
                if (t == null || t <= 0 || tol <= 0) return;
                final m = ms[sel];
                // Convert back to the raw scan frame and strip the scale
                // term so only the sensor noise enters the reference.
                final s = r.calibration.scale;
                final rel = r.calibration.isCalibrated
                    ? r.calibration.relativeSigma
                    : r.noise.relativeScale;
                final noiseVar =
                    m.sigma * m.sigma - (rel * m.length) * (rel * m.length);
                final rawSigma = noiseVar > 0 ? sqrt(noiseVar) / s : 1e-4;
                r.calibration = r.calibration.add(
                  CalibrationReference(
                    measured: m.length / s,
                    measuredSigma: rawSigma,
                    trueLength: t / 1000,
                    trueSigma: tol / 1000 / 2, // entered tolerance taken as 2σ
                  ),
                );
                Navigator.pop(ctx, true);
              },
              child: const Text('Apply'),
            ),
          ],
        ),
      ),
    );
    if (ok == true) {
      setState(() {});
      await _save();
    }
  }

  Future<void> _export() async {
    final formats = <ExportFormat>{
      ExportFormat.plyBinary,
      ExportFormat.obj,
      ExportFormat.dxf,
    };
    var unit = ExportUnit.meters;
    final go = await showModalBottomSheet<bool>(
      context: context,
      isScrollControlled: true,
      showDragHandle: true,
      builder: (ctx) => StatefulBuilder(
        builder: (ctx, set) => SafeArea(
          child: SingleChildScrollView(
            padding: const EdgeInsets.fromLTRB(16, 0, 16, 16),
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.stretch,
              children: [
                Text('Export', style: Theme.of(ctx).textTheme.titleLarge),
                for (final f in ExportFormat.values)
                  CheckboxListTile(
                    dense: true,
                    value: formats.contains(f),
                    title: Text(f.label),
                    onChanged: (v) => set(
                      () => v == true ? formats.add(f) : formats.remove(f),
                    ),
                  ),
                const SizedBox(height: 8),
                SegmentedButton<ExportUnit>(
                  segments: const [
                    ButtonSegment(
                      value: ExportUnit.meters,
                      label: Text('Meters'),
                    ),
                    ButtonSegment(
                      value: ExportUnit.millimeters,
                      label: Text('Millimeters'),
                    ),
                  ],
                  selected: {unit},
                  onSelectionChanged: (s) => set(() => unit = s.first),
                ),
                const SizedBox(height: 12),
                FilledButton.icon(
                  onPressed: formats.isEmpty
                      ? null
                      : () => Navigator.pop(ctx, true),
                  icon: const Icon(Icons.ios_share),
                  label: const Text('Export & share'),
                ),
              ],
            ),
          ),
        ),
      ),
    );
    if (go != true || !mounted) return;
    final messenger = ScaffoldMessenger.of(context);
    messenger.showSnackBar(const SnackBar(content: Text('Exporting…')));
    try {
      final docs = await getApplicationDocumentsDirectory();
      final stamp = DateTime.now().toIso8601String().replaceAll(
        RegExp(r'[:.]'),
        '-',
      );
      final dir = Directory(
        '${docs.path}/ScanForge/${widget.projectId}/exports/$stamp',
      );
      final safeName = widget.name.replaceAll(RegExp(r'[^A-Za-z0-9_-]+'), '_');
      final files = await exportScan(
        r,
        ExportOptions(formats: formats, unit: unit, name: safeName),
        dir,
      );
      messenger.hideCurrentSnackBar();
      await SharePlus.instance.share(
        ShareParams(
          files: [for (final f in files) XFile(f)],
          subject: 'ScanForge export: ${widget.name}',
        ),
      );
    } catch (e) {
      messenger.showSnackBar(SnackBar(content: Text('Export failed: $e')));
    }
  }

  /// Plan view for scans without walls: the object's footprint rectangle
  /// along its own axes, with its width and length.
  Widget _footprintPlan(Extents e) {
    final f = e.footprint;
    if (f.length != 4 || e.sizes.length < 2) {
      return const Center(child: Text('Not enough points for a plan'));
    }
    final w = e.sizes.firstWhere((m) => m.label == 'Width');
    final l = e.sizes.firstWhere((m) => m.label == 'Length');
    return Stack(
      children: [
        FloorPlanView(
          walls: [for (var i = 0; i < 4; i++) (f[i], f[(i + 1) % 4])],
          dims: [
            (f[0], f[1], 'Width ${_fmt(w)}'),
            (f[1], f[2], 'Length ${_fmt(l)}'),
          ],
        ),
        Positioned(
          left: 12,
          top: 8,
          child: Text(
            'Object footprint (no walls found)'
            '${e.yaw != 0 ? ' · turned ${(e.yaw * 180 / math.pi).toStringAsFixed(1)}°' : ''}',
            style: const TextStyle(color: Colors.black54),
          ),
        ),
      ],
    );
  }

  Future<void> _adjustShape() async {
    final full = r.cloud.bounds();
    if (full.isEmpty) return;
    final before = r.crop;
    final cur =
        before ??
        CropBox(
          Vec3(full.minX, full.minY, full.minZ),
          Vec3(full.maxX, full.maxY, full.maxZ),
        );
    var lo = [cur.min.x, cur.min.y, cur.min.z];
    var hi = [cur.max.x, cur.max.y, cur.max.z];
    final fmin = [full.minX, full.minY, full.minZ];
    final fmax = [full.maxX, full.maxY, full.maxZ];
    const names = ['Left – right (X)', 'Bottom – top (Y)', 'Front – back (Z)'];
    final ok = await showModalBottomSheet<String>(
      context: context,
      isScrollControlled: true,
      builder: (ctx) => StatefulBuilder(
        builder: (ctx, setSheet) => SafeArea(
          child: Padding(
            padding: const EdgeInsets.fromLTRB(16, 16, 16, 8),
            child: Column(
              mainAxisSize: MainAxisSize.min,
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                Text('Adjust shape', style: Theme.of(ctx).textTheme.titleLarge),
                const Text(
                  'Drag the handles to cut away floor, walls or stray points. '
                  'Sizes, the 3D view and exports use only what is kept.',
                ),
                for (var a = 0; a < 3; a++) ...[
                  const SizedBox(height: 8),
                  Text(
                    '${names[a]}: ${formatLength((hi[a] - lo[a]) * r.calibration.scale)}',
                  ),
                  RangeSlider(
                    min: fmin[a],
                    max: fmax[a],
                    values: RangeValues(
                      lo[a].clamp(fmin[a], fmax[a]),
                      hi[a].clamp(fmin[a], fmax[a]),
                    ),
                    onChanged: (v) => setSheet(() {
                      lo = [...lo]..[a] = v.start;
                      hi = [...hi]..[a] = v.end;
                    }),
                    onChangeEnd: (_) => setState(
                      () => r.crop = CropBox(
                        Vec3(lo[0], lo[1], lo[2]),
                        Vec3(hi[0], hi[1], hi[2]),
                      ),
                    ),
                  ),
                ],
                Row(
                  children: [
                    TextButton(
                      onPressed: () => Navigator.pop(ctx, 'reset'),
                      child: const Text('Reset'),
                    ),
                    const Spacer(),
                    TextButton(
                      onPressed: () => Navigator.pop(ctx, 'cancel'),
                      child: const Text('Cancel'),
                    ),
                    FilledButton(
                      onPressed: () => Navigator.pop(ctx, 'apply'),
                      child: const Text('Apply'),
                    ),
                  ],
                ),
              ],
            ),
          ),
        ),
      ),
    );
    setState(() {
      _firstPick = null;
      if (ok == 'apply') {
        r.crop = CropBox(Vec3(lo[0], lo[1], lo[2]), Vec3(hi[0], hi[1], hi[2]));
      } else if (ok == 'reset') {
        r.crop = null;
      } else {
        r.crop = before;
      }
    });
    if (ok == 'apply' || ok == 'reset') _save();
  }

  @override
  Widget build(BuildContext context) {
    final dims = r.roomDimensions();
    final user = r.userMeasurements();
    final sizes = r.extents();
    final c = r.visibleCloud;
    final markers = _firstPick == null
        ? const <Vec3>[]
        : [Vec3(c.x(_firstPick!), c.y(_firstPick!), c.z(_firstPick!))];
    final lines = [
      for (final m in user)
        (
          m.a / r.calibration.scale,
          m.b / r.calibration.scale,
          '${m.label} ${_fmt(m)}',
        ),
    ];
    return Scaffold(
      appBar: AppBar(
        title: Text(widget.name, overflow: TextOverflow.ellipsis),
        actions: [
          IconButton(
            tooltip: 'Adjust shape (crop)',
            onPressed: _adjustShape,
            icon: const Icon(Icons.crop),
          ),
          IconButton(
            tooltip: 'Calibrate',
            onPressed: _calibrate,
            icon: const Icon(Icons.straighten),
          ),
          IconButton(
            tooltip: 'Export',
            onPressed: _export,
            icon: const Icon(Icons.ios_share),
          ),
        ],
      ),
      body: Column(
        children: [
          Padding(
            padding: const EdgeInsets.all(8),
            child: SegmentedButton<ViewTab>(
              segments: const [
                ButtonSegment(
                  value: ViewTab.cloud,
                  icon: Icon(Icons.grain),
                  label: Text('Points'),
                ),
                ButtonSegment(
                  value: ViewTab.mesh,
                  icon: Icon(Icons.view_in_ar),
                  label: Text('Mesh'),
                ),
                ButtonSegment(
                  value: ViewTab.plan,
                  icon: Icon(Icons.architecture),
                  label: Text('Plan'),
                ),
              ],
              selected: {_tab},
              onSelectionChanged: (s) => setState(() => _tab = s.first),
            ),
          ),
          Expanded(
            child: _tab == ViewTab.plan
                ? (r.floorPlan.walls.isEmpty
                      ? _footprintPlan(r.objectExtents())
                      : FloorPlanView(
                          walls: [
                            for (final w in r.floorPlan.walls) (w.a, w.b),
                          ],
                          dims: [
                            for (final m in dims)
                              (
                                m.a / r.calibration.scale,
                                m.b / r.calibration.scale,
                                _fmt(m),
                              ),
                          ],
                        ))
                : Viewer3D(
                    key: ValueKey(r.crop),
                    cloud: c,
                    mesh: r.visibleMesh,
                    mode: _tab == ViewTab.mesh
                        ? RenderMode.mesh
                        : RenderMode.cloud,
                    onPick: _onPick,
                    markers: markers,
                    lines: lines,
                  ),
          ),
          _MeasurementsPanel(
            result: r,
            sizes: sizes,
            dims: dims,
            user: user,
            snap: _snapPlanes,
            onSnap: (v) => setState(() => _snapPlanes = v),
            picking: _firstPick != null,
            onDelete: (i) {
              setState(() => r.measurements.removeAt(i));
              _save();
            },
            fmt: _fmt,
          ),
        ],
      ),
    );
  }
}

class _MeasurementsPanel extends StatelessWidget {
  const _MeasurementsPanel({
    required this.result,
    required this.sizes,
    required this.dims,
    required this.user,
    required this.snap,
    required this.onSnap,
    required this.picking,
    required this.onDelete,
    required this.fmt,
  });
  final ScanResult result;
  final List<Measurement> sizes, dims, user;
  final bool snap, picking;
  final ValueChanged<bool> onSnap;
  final ValueChanged<int> onDelete;
  final String Function(Measurement) fmt;

  @override
  Widget build(BuildContext context) {
    final cal = result.calibration;
    final theme = Theme.of(context);
    final ceiling = result.planes
        .where((p) => p.kind == PlaneKind.ceiling)
        .firstOrNull;
    return Material(
      color: theme.colorScheme.surfaceContainer,
      child: SafeArea(
        top: false,
        child: SizedBox(
          height: 220,
          child: ListView(
            padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 6),
            children: [
              Row(
                children: [
                  Expanded(
                    child: Text(
                      picking
                          ? 'Tap the second point…'
                          : 'Tap two points to measure',
                      style: theme.textTheme.titleSmall,
                    ),
                  ),
                  const Text('Snap to planes'),
                  Switch(value: snap, onChanged: onSnap),
                ],
              ),
              Text(
                cal.isCalibrated
                    ? 'Calibrated (${cal.references.length} ref): scale ${cal.scale.toStringAsFixed(4)}, ±${(cal.relativeSigma * 200).toStringAsFixed(2)}%'
                    : 'Not calibrated — scale uncertainty ±${(result.noise.relativeScale * 200).toStringAsFixed(1)}% (95%). Tap the ruler icon to calibrate.',
                style: theme.textTheme.bodySmall?.copyWith(
                  color: cal.isCalibrated
                      ? Colors.greenAccent
                      : Colors.orangeAccent,
                ),
              ),
              if (sizes.isNotEmpty) ...[
                const SizedBox(height: 6),
                Text(
                  'Size from points${result.crop != null ? ' (cropped)' : ''} · ±2σ, 95%',
                  style: theme.textTheme.labelMedium,
                ),
                const SizedBox(height: 4),
                Wrap(
                  spacing: 6,
                  runSpacing: 6,
                  children: [
                    for (final m in sizes)
                      Chip(
                        visualDensity: VisualDensity.compact,
                        padding: EdgeInsets.zero,
                        label: Text(
                          '${m.label} ${fmt(m)}',
                          style: theme.textTheme.bodySmall,
                        ),
                      ),
                  ],
                ),
              ],
              const Divider(),
              for (final m in dims)
                ListTile(
                  dense: true,
                  leading: const Icon(Icons.crop_square),
                  title: Text(m.label),
                  trailing: Text(fmt(m)),
                ),
              if (ceiling != null)
                ListTile(
                  dense: true,
                  leading: const Icon(Icons.height),
                  title: const Text('Ceiling height'),
                  trailing: Text(formatLength(ceiling.centroid.y * cal.scale)),
                ),
              for (var i = 0; i < user.length; i++)
                ListTile(
                  dense: true,
                  leading: Icon(
                    user[i].kind == MeasureKind.planeToPlane
                        ? Icons.view_week_outlined
                        : Icons.straighten,
                  ),
                  title: Text(
                    '${user[i].label} (${user[i].kind == MeasureKind.planeToPlane ? 'plane–plane' : 'point–point'})',
                  ),
                  subtitle: Text('±2σ, 95% confidence'),
                  trailing: Row(
                    mainAxisSize: MainAxisSize.min,
                    children: [
                      Text(fmt(user[i])),
                      IconButton(
                        icon: const Icon(Icons.close, size: 18),
                        onPressed: () => onDelete(i),
                      ),
                    ],
                  ),
                ),
              Padding(
                padding: const EdgeInsets.only(top: 6),
                child: Text(
                  '${result.cloud.length} points · ${result.mesh.triangleCount} triangles · ${result.planes.length} planes · ${result.stats.keyframes} keyframes',
                  style: theme.textTheme.bodySmall,
                ),
              ),
            ],
          ),
        ),
      ),
    );
  }
}
