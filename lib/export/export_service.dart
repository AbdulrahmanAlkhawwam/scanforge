import 'dart:io';
import 'dart:isolate';
import 'dart:typed_data';

import '../core/geometry.dart';
import '../geometry/measure.dart';
import '../pipeline/scan_engine.dart';
import 'exporters.dart';
import 'texture_atlas.dart';

enum ExportFormat { plyBinary, plyAscii, xyz, pts, obj, stl, dxf }

extension ExportFormatInfo on ExportFormat {
  String get label => switch (this) {
    ExportFormat.plyBinary =>
      'PLY point cloud (binary) — CloudCompare, ReCap, Max',
    ExportFormat.plyAscii => 'PLY point cloud (ASCII)',
    ExportFormat.xyz => 'XYZ point cloud (x y z r g b)',
    ExportFormat.pts => 'PTS point cloud (Leica / ReCap)',
    ExportFormat.obj => 'OBJ + MTL + texture — 3ds Max, Blender',
    ExportFormat.stl => 'STL mesh (binary) — 3D printing / CAD',
    ExportFormat.dxf => 'DXF R12 — AutoCAD (mesh, points, plan, dimensions)',
  };
}

enum ExportUnit { meters, millimeters }

class ExportOptions {
  const ExportOptions({
    this.formats = const {
      ExportFormat.plyBinary,
      ExportFormat.obj,
      ExportFormat.dxf,
    },
    this.unit = ExportUnit.meters,
    this.name = 'scan',
  });
  final Set<ExportFormat> formats;
  final ExportUnit unit;
  final String name;
}

/// Writes all requested formats into [outDir] on a background isolate.
/// Calibration scale and unit conversion are applied to every coordinate.
Future<List<String>> exportScan(
  ScanResult r,
  ExportOptions o,
  Directory outDir,
) {
  return Isolate.run(() => _exportSync(r, o, outDir));
}

List<String> _exportSync(ScanResult r, ExportOptions o, Directory outDir) {
  outDir.createSync(recursive: true);
  final unitsPerMeter = o.unit == ExportUnit.millimeters ? 1000.0 : 1.0;
  final s = r.calibration.scale * unitsPerMeter;
  final cloud = PointCloud.fromLists(
    Float32List.fromList(r.visibleCloud.positions),
    Uint8List.fromList(r.visibleCloud.colors),
    Float32List.fromList(r.visibleCloud.sigmas),
  )..scale(s);
  final mv = Float32List.fromList(r.visibleMesh.vertices);
  for (var i = 0; i < mv.length; i++) {
    mv[i] *= s;
  }
  final mesh = TriMesh(mv, r.visibleMesh.colors, r.visibleMesh.indices);
  final files = <String>[];
  final base = '${outDir.path}/${o.name}';
  void write(String path, Object data) {
    final f = File(path);
    if (data is String) {
      f.writeAsStringSync(data);
    } else {
      f.writeAsBytesSync(data as List<int>);
    }
    files.add(path);
  }

  for (final fmt in o.formats) {
    switch (fmt) {
      case ExportFormat.plyBinary:
        write('${base}_cloud.ply', exportPlyBinary(cloud));
        if (mesh.triangleCount > 0) {
          write('${base}_mesh.ply', exportPlyBinary(cloud, mesh: mesh));
        }
      case ExportFormat.plyAscii:
        write('${base}_cloud_ascii.ply', exportPlyAscii(cloud));
      case ExportFormat.xyz:
        write('$base.xyz', exportXyz(cloud));
      case ExportFormat.pts:
        write('$base.pts', exportPts(cloud));
      case ExportFormat.obj:
        final atlas = bakeAtlas(mesh);
        final obj = exportObj(mesh, name: o.name, uvs: atlas.uvs);
        write('$base.obj', obj['obj']!);
        write('$base.mtl', obj['mtl']!);
        write('${base}_texture.png', atlas.toPng());
      case ExportFormat.stl:
        write('$base.stl', exportStlBinary(mesh));
      case ExportFormat.dxf:
        final dims = [...r.roomDimensions(), ...r.userMeasurements()];
        final segs = <PlanSegment>[];
        final sig = <PlanSegment, double>{};
        for (final m in dims) {
          // Measurements are already calibrated; convert to export units.
          final seg = PlanSegment(
            m.a * unitsPerMeter,
            m.b * unitsPerMeter,
            label: m.label.isEmpty ? null : m.label,
          );
          segs.add(seg);
          sig[seg] = m.sigma * unitsPerMeter;
        }
        write(
          '$base.dxf',
          exportDxf(
            cloud: cloud,
            mesh: mesh,
            plan: [
              for (final w in r.floorPlan.walls) PlanSegment(w.a * s, w.b * s),
            ],
            dimensions: segs,
            dimensionSigma: sig,
            unitsPerMeter: unitsPerMeter,
          ),
        );
    }
  }
  write('${base}_README.txt', qualityReport(r, o));
  return files;
}

String qualityReport(ScanResult r, ExportOptions o) {
  final sb = StringBuffer()
    ..writeln('ScanForge export — ${o.name}')
    ..writeln(
      'Units: ${o.unit == ExportUnit.meters ? 'meters' : 'millimeters'}. '
      'Mesh/CAD files are Z-up; PLY/XYZ/PTS keep the scan frame (Y-up, floor at 0).',
    )
    ..writeln(
      'Sensor: ${r.sensor.name}; mode: ${r.settings.mode.name}; '
      'keyframes: ${r.stats.keyframes}; points: ${r.visibleCloud.length}; triangles: ${r.visibleMesh.triangleCount}',
    )
    ..writeln(
      r.calibration.isCalibrated
          ? 'Calibrated with ${r.calibration.references.length} reference(s): scale ${r.calibration.scale.toStringAsFixed(5)} '
                '(±${(r.calibration.relativeSigma * 200).toStringAsFixed(2)}% at 95%).'
          : 'NOT calibrated: lengths carry the sensor\'s default scale uncertainty '
                '(±${(r.noise.relativeScale * 200).toStringAsFixed(1)}% at 95%). Calibrate against a known length for best accuracy.',
    )
    ..writeln()
    ..writeln('Measurements (value ± 95% confidence interval):');
  for (final m in [
    ...r.extents(),
    ...r.roomDimensions(),
    ...r.userMeasurements(),
  ]) {
    sb.writeln(
      '  ${m.label.isEmpty ? (m.kind == MeasureKind.planeToPlane ? 'plane-plane' : 'point-point') : m.label}: '
      '${formatLength(m.length)} ± ${formatLength(m.ci95)}',
    );
  }
  sb
    ..writeln()
    ..writeln(
      'Accuracy note: every phone depth sensor has noise and drift. ScanForge filters, fuses and',
    )
    ..writeln(
      'calibrates to minimise error and reports the remaining uncertainty for every dimension;',
    )
    ..writeln('values are as accurate as the hardware allows, not error-free.');
  return sb.toString();
}
