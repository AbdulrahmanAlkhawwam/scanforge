import 'dart:async';
import 'dart:math' as math;

import 'package:flutter/foundation.dart';
import 'package:flutter/services.dart';
import 'package:flutter/widgets.dart';

import '../core/keyframe.dart';
import '../pipeline/scan_engine.dart';
import 'synthetic_source.dart';

class CaptureCapabilities {
  const CaptureCapabilities({
    required this.available,
    required this.sensor,
    this.reason = '',
  });
  final bool available;
  final SensorKind sensor;
  final String reason;
}

class TrackingStatus {
  const TrackingStatus({
    required this.state,
    this.reason = '',
    this.fps = 0,
    this.hint = '',
  });
  final int state; // 0 not available, 1 limited, 2 normal
  final String reason, hint;
  final double fps;
}

abstract class CaptureSource {
  Future<CaptureCapabilities> capabilities();
  Stream<Uint8List> get keyframes; // KeyframeCodec-encoded
  Stream<TrackingStatus> get status;
  Future<void> start(ScanMode mode);
  Future<void> pause();
  Future<void> resume();
  Future<void> stop();
  Widget? buildPreview();
}

/// Talks to ios/Runner/ScanForgePlugin.swift and
/// android/.../ScanForgePlugin.kt.
class NativeCaptureSource implements CaptureSource {
  static const _method = MethodChannel('scanforge/capture');
  static const _kf = EventChannel('scanforge/keyframes');
  static const _st = EventChannel('scanforge/status');

  @override
  Future<CaptureCapabilities> capabilities() async {
    try {
      final m =
          await _method.invokeMapMethod<String, Object?>('getCapabilities') ??
          {};
      final lidar = m['lidar'] == true, depth = m['depth'] == true;
      return CaptureCapabilities(
        available: lidar || depth,
        sensor: lidar ? SensorKind.lidar : SensorKind.tof,
        reason:
            (m['reason'] as String?) ??
            (lidar || depth
                ? ''
                : 'This device has no depth sensor or ARCore Depth support.'),
      );
    } on MissingPluginException {
      return const CaptureCapabilities(
        available: false,
        sensor: SensorKind.tof,
        reason: 'AR capture not available on this platform.',
      );
    } on PlatformException catch (e) {
      return CaptureCapabilities(
        available: false,
        sensor: SensorKind.tof,
        reason: e.message ?? e.code,
      );
    }
  }

  @override
  Stream<Uint8List> get keyframes =>
      _kf.receiveBroadcastStream().map((e) => e as Uint8List);

  @override
  Stream<TrackingStatus> get status => _st.receiveBroadcastStream().map((e) {
    final m = (e as Map).cast<String, Object?>();
    return TrackingStatus(
      state: (m['tracking'] as int?) ?? 0,
      reason: (m['reason'] as String?) ?? '',
      fps: ((m['fps'] as num?) ?? 0).toDouble(),
      hint: (m['hint'] as String?) ?? '',
    );
  });

  @override
  Future<void> start(ScanMode mode) => _method.invokeMethod('start', {
    'mode': mode.name,
    'minTransM': mode == ScanMode.object ? 0.02 : 0.05,
    'minRotDeg': mode == ScanMode.object ? 3.0 : 5.0,
    'maxHz': 5.0,
  });
  @override
  Future<void> pause() => _method.invokeMethod('pause');
  @override
  Future<void> resume() => _method.invokeMethod('resume');
  @override
  Future<void> stop() => _method.invokeMethod('stop');

  @override
  Widget? buildPreview() {
    const viewType = 'scanforge/ar_view';
    if (defaultTargetPlatform == TargetPlatform.iOS) {
      return const UiKitView(
        viewType: viewType,
        creationParamsCodec: StandardMessageCodec(),
      );
    }
    if (defaultTargetPlatform == TargetPlatform.android) {
      // The camera is drawn on a native GL thread into a Flutter texture, so
      // the preview adds no work to Flutter's UI thread (an embedded Android
      // view made every frame of the scan screen slow).
      return const _ArTexturePreview(method: _method);
    }
    return null;
  }
}

/// Demo mode: streams a ray-cast synthetic room through exactly the same
/// binary protocol as the native capture code.
class SyntheticCaptureSource implements CaptureSource {
  SyntheticCaptureSource({this.interval = const Duration(milliseconds: 220)});
  final Duration interval;
  final _kf = StreamController<Uint8List>.broadcast();
  final _st = StreamController<TrackingStatus>.broadcast();
  final _renderer = SyntheticRenderer();
  Timer? _timer;
  late List<Float64List> _poses;
  int _i = 0;
  bool _paused = false;

  @override
  Future<CaptureCapabilities> capabilities() async =>
      const CaptureCapabilities(available: true, sensor: SensorKind.synthetic);
  @override
  Stream<Uint8List> get keyframes => _kf.stream;
  @override
  Stream<TrackingStatus> get status => _st.stream;

  @override
  Future<void> start(ScanMode mode) async {
    _poses = _renderer.trajectory(yawSteps: 20);
    _i = 0;
    _timer = Timer.periodic(interval, (_) {
      if (_paused) return;
      if (_i >= _poses.length) {
        _st.add(
          const TrackingStatus(
            state: 2,
            hint: 'Demo pass complete — tap Finish',
          ),
        );
        return;
      }
      _kf.add(KeyframeCodec.encode(_renderer.render(_i, _poses[_i])));
      _i++;
      _st.add(
        TrackingStatus(
          state: 2,
          fps: 1000 / interval.inMilliseconds,
          hint: _hint(),
        ),
      );
    });
  }

  String _hint() {
    final pass = _i * 3 ~/ _poses.length;
    return [
      'Sweep the lower walls and floor',
      'Sweep at eye level',
      'Sweep the upper walls and ceiling',
    ][pass.clamp(0, 2)];
  }

  @override
  Future<void> pause() async => _paused = true;
  @override
  Future<void> resume() async => _paused = false;
  @override
  Future<void> stop() async {
    _timer?.cancel();
    _timer = null;
  }

  @override
  Widget? buildPreview() => null;
}

class _ArTexturePreview extends StatefulWidget {
  const _ArTexturePreview({required this.method});
  final MethodChannel method;

  @override
  State<_ArTexturePreview> createState() => _ArTexturePreviewState();
}

class _ArTexturePreviewState extends State<_ArTexturePreview> {
  int? _textureId;
  Size _requested = Size.zero;
  bool _creating = false;

  /// Preview buffer size in pixels: the widget's size, capped at 1280 px on
  /// the long side (the camera image itself is ~1080p; more costs GPU time).
  Size _pixels(Size logical, double dpr) {
    final w = logical.width * dpr, h = logical.height * dpr;
    final s = math.min(1.0, 1280 / math.max(w, h));
    return Size((w * s).roundToDouble(), (h * s).roundToDouble());
  }

  Future<void> _ensure(Size px) async {
    if (px.isEmpty || px == _requested || _creating) return;
    _requested = px;
    final args = {'width': px.width.toInt(), 'height': px.height.toInt()};
    if (_textureId == null) {
      _creating = true;
      try {
        final id = await widget.method.invokeMethod<int>('createPreview', args);
        if (!mounted) {
          await widget.method.invokeMethod('disposePreview');
          return;
        }
        setState(() => _textureId = id);
      } finally {
        _creating = false;
      }
    } else {
      await widget.method.invokeMethod('resizePreview', args);
    }
  }

  @override
  void dispose() {
    if (_textureId != null) widget.method.invokeMethod('disposePreview');
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final dpr = MediaQuery.devicePixelRatioOf(context);
    return LayoutBuilder(
      builder: (context, c) {
        final px = _pixels(c.biggest, dpr);
        WidgetsBinding.instance.addPostFrameCallback((_) => _ensure(px));
        final id = _textureId;
        return ColoredBox(
          color: const Color(0xFF000000),
          child: id == null
              ? const SizedBox.expand()
              : Texture(textureId: id, filterQuality: FilterQuality.low),
        );
      },
    );
  }
}
