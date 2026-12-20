import 'dart:isolate';
import 'dart:convert';
import 'dart:io';

import '../core/keyframe.dart';
import '../export/exporters.dart';
import '../geometry/calibration.dart';
import '../geometry/extent.dart';
import '../geometry/floorplan.dart';
import '../geometry/linalg.dart';
import '../geometry/measure.dart';
import '../geometry/ransac_plane.dart';
import '../pipeline/scan_engine.dart';
import 'ply_reader.dart';

class ProjectInfo {
  ProjectInfo(
    this.id,
    this.name,
    this.created,
    this.dir,
    this.points,
    this.mode,
  );
  final String id, name;
  final DateTime created;
  final Directory dir;
  final int points;
  final String mode;
}

/// Projects live in `root/id/` as meta.json + cloud.ply + mesh.ply.
class ProjectStore {
  ProjectStore(this.root);
  final Directory root;

  Future<List<ProjectInfo>> list() async {
    if (!await root.exists()) return [];
    final out = <ProjectInfo>[];
    await for (final e in root.list()) {
      if (e is! Directory) continue;
      final meta = File('${e.path}/meta.json');
      if (!await meta.exists()) continue;
      try {
        final j = jsonDecode(await meta.readAsString()) as Map<String, dynamic>;
        out.add(
          ProjectInfo(
            j['id'] as String,
            j['name'] as String,
            DateTime.parse(j['created'] as String),
            e,
            (j['stats'] as Map<String, dynamic>)['points'] as int,
            j['mode'] as String,
          ),
        );
      } catch (_) {
        // Skip corrupt projects rather than failing the whole list.
      }
    }
    out.sort((a, b) => b.created.compareTo(a.created));
    return out;
  }

  Future<String> save(ScanResult r, {String? id, required String name}) async {
    final pid = id ?? DateTime.now().millisecondsSinceEpoch.toString();
    final dir = Directory('${root.path}/$pid');
    await dir.create(recursive: true);
    await File('${dir.path}/cloud.ply')
        .writeAsBytes(exportPlyBinary(r.cloud, includeSigma: true));
    await File('${dir.path}/mesh.ply')
        .writeAsBytes(exportPlyBinary(r.cloud, mesh: r.mesh));
    final meta = {
      'id': pid,
      'name': name,
      'created': DateTime.now().toIso8601String(),
      'version': 1,
      'sensor': r.sensor.name,
      'mode': r.settings.mode.name,
      'stats': r.stats.toJson(),
      'alignment': r.alignment.toJson(),
      'planes': [for (final p in r.planes) p.toJson()],
      'floorPlan': r.floorPlan.toJson(),
      'calibration': r.calibration.toJson(),
      'measurements': [for (final m in r.measurements) m.toJson()],
      if (r.crop != null) 'crop': r.crop!.toJson(),
    };
    // Write atomically so a crash never leaves a half-written meta.json.
    final tmp = File('${dir.path}/meta.json.tmp');
    await tmp.writeAsString(const JsonEncoder.withIndent(' ').convert(meta));
    await tmp.rename('${dir.path}/meta.json');
    return pid;
  }

  /// Loads a saved scan on a background isolate: parsing tens of MB of PLY
  /// on the UI isolate froze the app for seconds (the screen went black).
  Future<ScanResult> load(ProjectInfo p) => Isolate.run(() => _load(p));

  Future<ScanResult> _load(ProjectInfo p) async {
    final j = jsonDecode(
      await File('${p.dir.path}/meta.json').readAsString(),
    ) as Map<String, dynamic>;
    final cloud = readPly(await File('${p.dir.path}/cloud.ply').readAsBytes())
        .toCloud();
    final mesh = readPly(await File('${p.dir.path}/mesh.ply').readAsBytes())
        .toMesh();
    final s = j['stats'] as Map<String, dynamic>;
    final r = ScanResult(
      cloud: cloud,
      mesh: mesh,
      planes: [
        for (final pl in j['planes'] as List)
          Plane.fromJson(pl as Map<String, dynamic>),
      ],
      floorPlan: FloorPlan.fromJson(j['floorPlan'] as Map<String, dynamic>),
      alignment: RigidTransform.fromJson(
        j['alignment'] as Map<String, dynamic>,
      ),
      sensor: SensorKind.values.byName(j['sensor'] as String),
      settings: ScanSettings.forMode(
        ScanMode.values.byName(j['mode'] as String),
        sensor: SensorKind.values.byName(j['sensor'] as String),
      ),
      stats: ScanStats(
        keyframes: s['keyframes'] as int,
        points: s['points'] as int,
        coverage: (s['coverage'] as num).toDouble(),
        lastAccepted: s['lastAccepted'] as int,
        rejectedTracking: s['rejectedTracking'] as int,
      ),
      calibration: Calibration.fromJson(
        j['calibration'] as Map<String, dynamic>,
      ),
    );
    if (j['crop'] is Map) {
      r.crop = CropBox.fromJson(j['crop'] as Map<String, dynamic>);
    }
    r.measurements.addAll([
      for (final m in j['measurements'] as List? ?? const [])
        MeasureSpec.fromJson(m as Map<String, dynamic>),
    ]);
    return r;
  }

  Future<void> delete(ProjectInfo p) => p.dir.delete(recursive: true);
}
