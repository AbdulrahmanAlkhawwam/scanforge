import 'dart:math' as math;

import '../core/geometry.dart';
import '../core/keyframe.dart';
import '../geometry/alignment.dart';
import '../geometry/calibration.dart';
import '../geometry/extent.dart';
import '../geometry/floorplan.dart';
import '../geometry/linalg.dart';
import '../geometry/measure.dart';
import '../geometry/noise_model.dart';
import '../geometry/outlier.dart';
import '../geometry/ransac_plane.dart';
import '../geometry/tsdf.dart';
import '../geometry/unproject.dart';
import '../geometry/voxel_fusion.dart';

enum ScanMode { object, room }

class ScanSettings {
  const ScanSettings({
    required this.mode,
    required this.cloudVoxel,
    required this.tsdfVoxel,
    required this.filter,
    this.tsdfStride = 2,
  });

  /// Voxel sizes and filters scale with the sensor's noise: LiDAR is good to
  /// a few mm, ARCore depth-from-motion to a few cm.
  factory ScanSettings.forMode(
    ScanMode m, {
    SensorKind sensor = SensorKind.lidar,
  }) {
    final noisy = sensor == SensorKind.tof;
    return switch (m) {
      ScanMode.object => ScanSettings(
        mode: ScanMode.object,
        cloudVoxel: noisy ? 0.005 : 0.003,
        tsdfVoxel: noisy ? 0.008 : 0.006,
        filter: FilterParams(
          minDepth: 0.15,
          maxDepth: 1.5,
          minIncidenceCos: noisy ? 0.12 : 0.25,
        ),
        tsdfStride: 1,
      ),
      ScanMode.room => ScanSettings(
        mode: ScanMode.room,
        cloudVoxel: noisy ? 0.02 : 0.01,
        tsdfVoxel: noisy ? 0.03 : 0.02,
        filter: FilterParams(
          minDepth: 0.25,
          maxDepth: noisy ? 4.0 : 4.5,
          minIncidenceCos: noisy ? 0.12 : 0.25,
        ),
      ),
    };
  }

  final ScanMode mode;
  final double cloudVoxel, tsdfVoxel;
  final FilterParams filter;
  final int tsdfStride;
}

class ScanStats {
  const ScanStats({
    required this.keyframes,
    required this.points,
    required this.coverage,
    required this.lastAccepted,
    required this.rejectedTracking,
    this.lastFilter,
    this.hint = '',
  });
  final int keyframes, points, lastAccepted, rejectedTracking;
  final double coverage;

  /// Rejection breakdown of the most recent keyframe (live only).
  final FilterStats? lastFilter;

  /// Actionable advice derived from [lastFilter], empty when all is well.
  final String hint;

  Map<String, Object> toJson() => {
    'keyframes': keyframes,
    'points': points,
    'coverage': coverage,
    'lastAccepted': lastAccepted,
    'rejectedTracking': rejectedTracking,
  };
}

class ScanFailure implements Exception {
  ScanFailure(this.message);
  final String message;
  @override
  String toString() => message;
}

/// Final, aligned scan: floor at y=0, Y up, walls square to X/Z.
class ScanResult {
  ScanResult({
    required this.cloud,
    required this.mesh,
    required this.planes,
    required this.floorPlan,
    required this.alignment,
    required this.sensor,
    required this.settings,
    required this.stats,
    this.calibration = Calibration.none,
  });

  final PointCloud cloud;
  final TriMesh mesh;
  final List<Plane> planes;
  final FloorPlan floorPlan;
  final RigidTransform alignment;
  final SensorKind sensor;
  final ScanSettings settings;
  final ScanStats stats;
  Calibration calibration;

  final List<MeasureSpec> measurements = [];

  CropBox? _crop;
  PointCloud? _visCloud;
  TriMesh? _visMesh;

  /// User trim box ("adjust shape"); null shows everything.
  CropBox? get crop => _crop;
  set crop(CropBox? b) {
    _crop = b;
    _visCloud = null;
    _visMesh = null;
  }

  /// Cloud / mesh after the user's crop: what is shown, measured and exported.
  PointCloud get visibleCloud =>
      _visCloud ??= _crop == null ? cloud : cropCloud(cloud, _crop!);
  TriMesh get visibleMesh =>
      _visMesh ??= _crop == null ? mesh : cropMesh(mesh, _crop!);

  /// Width, length and height measured directly from the (cropped) points.
  Extents objectExtents() {
    final key = (_crop, calibration);
    if (_extKey == key && _ext != null) return _ext!;
    final box = _crop;
    return _ext = _setKey(
      key,
      measureExtents(
        visibleCloud,
        calibration,
        defaultRelative: noise.relativeScale,
        // Planes cut away by the crop must not define an edge.
        planes: [
          for (final p in planes)
            if (box == null ||
                p.kind == PlaneKind.floor ||
                box.contains(p.centroid.x, p.centroid.y, p.centroid.z))
              p,
        ],
        systematicFloor: noise.systematicFloor,
      ),
    );
  }

  Object? _extKey;
  Extents? _ext;
  Extents _setKey(Object key, Extents e) {
    _extKey = key;
    return e;
  }

  /// Width, length and height measured directly from the (cropped) points.
  List<Measurement> extents() => objectExtents().sizes;

  NoiseModel get noise => NoiseModel.forSensor(sensor);

  /// Room dimensions evaluated with the current calibration.
  List<Measurement> roomDimensions() =>
      floorPlan.evaluate(planes, calibration, noise);

  List<Measurement> userMeasurements() => [
    for (final m in measurements) ?m.evaluate(planes, calibration, noise),
  ];
}

/// Synchronous fusion engine; runs inside a worker isolate in the app and
/// directly in tests.
class ScanEngine {
  ScanEngine(this.settings)
    : grid = VoxelGrid(settings.cloudVoxel),
      tsdf = TsdfVolume(settings.tsdfVoxel);

  final ScanSettings settings;
  final VoxelGrid grid;
  final TsdfVolume tsdf;
  SensorKind sensor = SensorKind.synthetic;
  int _frames = 0, _lastAccepted = 0, _rejected = 0;

  /// Returns false if the keyframe was rejected (tracking not normal).
  bool addKeyframe(Keyframe kf) {
    if (kf.tracking != 2) {
      _rejected++;
      return false;
    }
    sensor = kf.sensor;
    final fs = FilterStats();
    _lastAccepted = forEachSample(
      kf,
      settings.filter,
      (x, y, z, r, g, b, s, _, _) => grid.add(x, y, z, r, g, b, s),
      fs,
    );
    _lastFilter = fs;
    totalFilter.addAll(fs);
    if (_lastAccepted > 0) {
      tsdf.integrate(kf, settings.filter.copyWith(stride: settings.tsdfStride));
    }
    _frames++;
    return true;
  }

  FilterStats? _lastFilter;
  final FilterStats totalFilter = FilterStats();

  /// Turns the dominant rejection reason into advice for the user.
  static String hintFor(FilterStats f, ScanSettings s) {
    if (f.total == 0) return '';
    if (f.frac(f.accepted) > 0.15) return '';
    final reasons = <String, int>{
      'noDepth': f.noDepth,
      'far': f.tooFar,
      'near': f.tooNear,
      'conf': f.lowConfidence,
      'sparse': f.isolated + f.edge,
      'grazing': f.grazing,
    };
    final top = reasons.entries
        .reduce((a, b) => a.value >= b.value ? a : b)
        .key;
    return switch (top) {
      'noDepth' => 'No depth yet — move the phone slowly side to side so depth can be computed',
      'far' =>
        'Too far — move within ${s.filter.maxDepth.toStringAsFixed(1)} m'
            '${s.mode == ScanMode.object ? ' (or use Room mode)' : ''}',
      'near' =>
        'Too close — back off to at least ${s.filter.minDepth.toStringAsFixed(2)} m',
      'conf' => 'Low depth confidence — add light, avoid shiny or plain surfaces, move slowly',
      'sparse' =>
        'Depth is patchy — keep moving slowly and point at textured surfaces',
      _ => 'Face surfaces more directly, not at a steep angle',
    };
  }

  ScanStats get stats => ScanStats(
    keyframes: _frames,
    points: grid.length,
    coverage: grid.coverage(),
    lastAccepted: _lastAccepted,
    rejectedTracking: _rejected,
    lastFilter: _lastFilter,
    hint: _lastFilter == null ? '' : hintFor(_lastFilter!, settings),
  );

  /// Subsampled live preview (unaligned, raw fused points).
  PointCloud preview({int maxPoints = 60000}) {
    final c = grid.extract(minCount: 1);
    if (c.length <= maxPoints) return c;
    final step = c.length / maxPoints;
    final out = PointCloud(capacity: maxPoints + 1);
    final col = c.colors;
    for (var f = 0.0; f < c.length; f += step) {
      final i = f.floor();
      out.add(
        c.x(i),
        c.y(i),
        c.z(i),
        col[i * 3],
        col[i * 3 + 1],
        col[i * 3 + 2],
        c.sigma(i),
      );
    }
    return out;
  }

  /// Inlier band: 2.5x the median fused point sigma, at least two voxels.
  double _ransacThreshold(PointCloud c) {
    final sig = c.sigmas;
    final step = math.max(1, sig.length ~/ 5000);
    final sample = [for (var i = 0; i < sig.length; i += step) sig[i]]..sort();
    final med = sample.isEmpty ? 0.0 : sample[sample.length ~/ 2];
    return (2.5 * med).clamp(math.max(0.01, settings.cloudVoxel * 2), 0.08);
  }

  /// Per-step timings of the last [finalize], for logs.
  final List<String> timings = [];

  ScanResult finalize({void Function(String step)? onStep}) {
    // Keep surfaces seen only once (floors at glancing angles); isolated noise
    // is removed by the neighbour test below instead of a view-count cut.
    var cloud = grid.extract(minCount: 1);
    if (cloud.length < 200) {
      final hint = hintFor(totalFilter, settings);
      throw ScanFailure(
        'Not enough depth data to build a model (${cloud.length} points from $_frames keyframes).\n\n'
        '${hint.isNotEmpty ? '$hint.\n\n' : ''}'
        'Depth statistics: $totalFilter',
      );
    }
    final sw = Stopwatch()..start();
    void step(String label) {
      onStep?.call(label);
      timings.add('$label ${sw.elapsedMilliseconds}ms');
      sw.reset();
    }

    step('Removing stray points');
    cloud = gridOutlierRemoval(
      cloud,
      cell: settings.cloudVoxel * 2,
      minNeighbours: 6,
    );
    step('Finding floor, walls and ceiling');
    // Planes are fitted on a sample: 150k points pin a plane down to well
    // under a millimetre, and keeps this step fast on phones.
    final sample = subsample(cloud, 150000);
    final planes = detectPlanes(
      sample,
      RansacParams(
        threshold: _ransacThreshold(sample),
        minInliers: settings.mode == ScanMode.room ? 400 : 200,
      ),
    );
    step('Aligning to gravity and walls');
    final align = alignToRoom(planes);
    final aligned = transformCloud(cloud, align);
    final alignedPlanes = [for (final p in planes) p.transformed(align)];
    step('Building the 3D mesh');
    final mesh = transformMesh(tsdf.extractMesh(), align);
    step('Drawing the floor plan');
    final plan = extractFloorPlan(alignedPlanes, transformCloud(sample, align));
    step('Done');
    return ScanResult(
      cloud: aligned,
      mesh: mesh,
      planes: alignedPlanes,
      floorPlan: plan,
      alignment: align,
      sensor: sensor,
      settings: settings,
      stats: stats,
    );
  }
}
