import 'dart:async';
import 'dart:isolate';
import 'dart:typed_data';

import 'package:flutter/foundation.dart' show debugPrint;

import '../core/geometry.dart';
import '../core/keyframe.dart';
import 'scan_engine.dart';

class ScanProgress {
  ScanProgress(this.stats, this.preview);
  final ScanStats stats;
  final PointCloud? preview;
}

/// Runs [ScanEngine] on a long-lived background isolate so the UI stays at
/// 60 fps while keyframes are fused.
class ScanWorker {
  ScanWorker._(this._isolate, this._toWorker, this._fromWorker);

  final Isolate _isolate;
  final SendPort _toWorker;
  final ReceivePort _fromWorker;
  final _progress = StreamController<ScanProgress>.broadcast();
  Completer<ScanResult>? _finish;

  Stream<ScanProgress> get progress => _progress.stream;

  final _steps = StreamController<String>.broadcast();

  /// Current Finish step ("Building the 3D mesh", ...).
  Stream<String> get steps => _steps.stream;

  static Future<ScanWorker> spawn(ScanSettings settings) async {
    final rp = ReceivePort();
    final iso = await Isolate.spawn(_main, (
      rp.sendPort,
      settings,
    ), debugName: 'scan-worker');
    final completer = Completer<SendPort>();
    late ScanWorker w;
    rp.listen((msg) {
      if (msg is SendPort) {
        completer.complete(msg);
      } else if (msg is ScanProgress) {
        w._progress.add(msg);
      } else if (msg is ScanResult) {
        w._finish?.complete(msg);
      } else if (msg is List && msg.first == 'step') {
        w._steps.add(msg[1] as String);
      } else if (msg is List && msg.first == 'error') {
        final err = StateError(msg[1] as String);
        if (w._finish != null && !w._finish!.isCompleted) {
          w._finish!.completeError(err);
        } else {
          w._progress.addError(err);
        }
      }
    });
    final port = await completer.future;
    return w = ScanWorker._(iso, port, rp);
  }

  void addKeyframe(Uint8List encoded) =>
      _toWorker.send(TransferableTypedData.fromList([encoded]));

  Future<ScanResult> finish() {
    _finish = Completer<ScanResult>();
    _toWorker.send('finish');
    return _finish!.future;
  }

  void dispose() {
    _isolate.kill(priority: Isolate.immediate);
    _fromWorker.close();
    _progress.close();
    _steps.close();
  }

  static void _main((SendPort, ScanSettings) args) {
    final (out, settings) = args;
    final inbox = ReceivePort();
    out.send(inbox.sendPort);
    final engine = ScanEngine(settings);
    var n = 0;
    inbox.listen((msg) {
      try {
        if (msg is TransferableTypedData) {
          final sw = Stopwatch()..start();
          final kf = KeyframeCodec.decode(msg.materialize().asUint8List());
          final ok = engine.addKeyframe(kf);
          n++;
          final stats = engine.stats;
          // Visible with `adb logcat -s flutter` for field diagnostics.
          debugPrint(
            'ScanForge kf#${kf.id} ${kf.width}x${kf.height} ${kf.sensor.name} '
            'tracking=${kf.tracking} ok=$ok ${stats.lastFilter} '
            'points=${stats.points} ${sw.elapsedMilliseconds}ms',
          );
          // Preview extraction is costlier than a stats update; throttle it.
          out.send(
            ScanProgress(
              stats,
              n % 4 == 1 ? engine.preview(maxPoints: 12000) : null,
            ),
          );
        } else if (msg == 'finish') {
          final sw = Stopwatch()..start();
          final r = engine.finalize(onStep: (st) => out.send(['step', st]));
          debugPrint(
            'ScanForge finalize ${sw.elapsedMilliseconds}ms points=${r.cloud.length} '
            'tris=${r.mesh.triangleCount} planes=${r.planes.length}',
          );
          out.send(r);
        }
      } on ScanFailure catch (e) {
        debugPrint('ScanForge failure: ${e.message}');
        out.send(['error', e.message]);
      } catch (e, st) {
        debugPrint('ScanForge error: $e\n$st');
        out.send(['error', '$e\n$st']);
      }
    });
  }
}
