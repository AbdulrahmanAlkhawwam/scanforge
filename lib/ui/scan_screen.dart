import 'dart:async';

import 'package:flutter/material.dart';

import '../capture/capture_source.dart';
import '../core/geometry.dart';
import '../pipeline/scan_engine.dart';
import '../pipeline/scan_worker.dart';
import '../storage/project_store.dart';
import 'viewer3d.dart';

class ScanOutcome {
  ScanOutcome(this.result, this.projectId, this.name);
  final ScanResult result;
  final String projectId, name;
}

class ScanScreen extends StatefulWidget {
  const ScanScreen({
    super.key,
    required this.store,
    required this.mode,
    required this.source,
  });
  final ProjectStore store;
  final ScanMode mode;
  final CaptureSource source;

  @override
  State<ScanScreen> createState() => _ScanScreenState();
}

class _ScanScreenState extends State<ScanScreen> {
  ScanWorker? _worker;
  final _subs = <StreamSubscription<Object?>>[];
  ScanStats? _stats;
  PointCloud _preview = PointCloud();
  TrackingStatus _status = const TrackingStatus(state: 0, hint: 'Starting…');
  String? _error;
  bool _paused = false, _finishing = false;
  String _finishStep = 'Preparing…';

  @override
  void initState() {
    super.initState();
    _start();
  }

  Future<void> _start() async {
    try {
      final caps = await widget.source.capabilities();
      if (!caps.available) {
        setState(
          () => _error =
              '${caps.reason}\n\nUse Demo mode to try the full pipeline.',
        );
        return;
      }
      _worker = await ScanWorker.spawn(
        ScanSettings.forMode(widget.mode, sensor: caps.sensor),
      );
      _subs.add(
        _worker!.progress.listen(
          (p) => setState(() {
            _stats = p.stats;
            if (p.preview != null) _preview = p.preview!;
          }),
          onError: (Object e) => setState(() => _error = '$e'),
        ),
      );
      _subs.add(
        widget.source.keyframes.listen((kf) {
          if (!_paused) _worker?.addKeyframe(kf);
        }),
      );
      _subs.add(
        widget.source.status.listen((s) => setState(() => _status = s)),
      );
      await widget.source.start(widget.mode);
    } catch (e) {
      setState(() => _error = 'Could not start capture: $e');
    }
  }

  Future<void> _finish() async {
    final st = _stats;
    if (_worker == null || st == null || st.keyframes < 3 || st.points < 500) {
      // Don't stop the session: let the user keep scanning instead of
      // producing an empty model.
      await showDialog<void>(
        context: context,
        builder: (c) => AlertDialog(
          title: const Text('Not enough depth yet'),
          content: Text(
            '${st?.points ?? 0} points from ${st?.keyframes ?? 0} keyframes so far.\n\n'
            '${(st?.hint.isNotEmpty ?? false) ? st!.hint : 'Keep moving slowly around the area, overlapping each pass.'}',
          ),
          actions: [
            FilledButton(
              onPressed: () => Navigator.pop(c),
              child: const Text('Keep scanning'),
            ),
          ],
        ),
      );
      return;
    }
    setState(() => _finishing = true);
    await widget.source.stop();
    try {
      _subs.add(
        _worker!.steps.listen((st) => setState(() => _finishStep = st)),
      );
      final result = await _worker!.finish();
      final name =
          '${widget.mode == ScanMode.room ? 'Room' : 'Object'} '
          '${DateTime.now().toLocal().toString().substring(0, 16)}';
      final id = await widget.store.save(result, name: name);
      if (!mounted) return;
      Navigator.pop(context, ScanOutcome(result, id, name));
    } catch (e) {
      setState(() {
        _finishing = false;
        _error = 'Processing failed:\n$e';
      });
    }
  }

  @override
  void dispose() {
    for (final s in _subs) {
      s.cancel();
    }
    widget.source.stop();
    _worker?.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final preview = widget.source.buildPreview();
    final s = _stats;
    // Engine advice (why depth is being rejected) beats generic tracking tips.
    final hint = (s?.hint.isNotEmpty ?? false) ? s!.hint : _status.hint;
    final tracking = switch (_status.state) {
      2 => ('Tracking', Colors.greenAccent),
      1 => ('Limited', Colors.orangeAccent),
      _ => ('Not tracking', Colors.redAccent),
    };
    return Scaffold(
      appBar: AppBar(
        title: Text(widget.mode == ScanMode.room ? 'Room scan' : 'Object scan'),
      ),
      body: _error != null
          ? Center(
              child: Padding(
                padding: const EdgeInsets.all(24),
                child: Text(_error!, textAlign: TextAlign.center),
              ),
            )
          : Stack(
              children: [
                Positioned.fill(
                  child: preview ?? Viewer3D(cloud: _preview, autoFit: true),
                ),
                if (preview != null)
                  Positioned(
                    right: 12,
                    top: 12,
                    width: 140,
                    height: 180,
                    child: ClipRRect(
                      borderRadius: BorderRadius.circular(8),
                      child: Viewer3D(cloud: _preview),
                    ),
                  ),
                Positioned(
                  left: 12,
                  top: 12,
                  child: Card(
                    color: Colors.black54,
                    child: Padding(
                      padding: const EdgeInsets.all(10),
                      child: DefaultTextStyle(
                        style: const TextStyle(
                          fontSize: 12,
                          color: Colors.white,
                        ),
                        child: Column(
                          crossAxisAlignment: CrossAxisAlignment.start,
                          children: [
                            Row(
                              children: [
                                Icon(
                                  Icons.circle,
                                  size: 10,
                                  color: tracking.$2,
                                ),
                                const SizedBox(width: 6),
                                Text(
                                  tracking.$1 +
                                      (_status.reason.isNotEmpty
                                          ? ' (${_status.reason})'
                                          : ''),
                                ),
                              ],
                            ),
                            Text('Keyframes: ${s?.keyframes ?? 0}'),
                            Text('Points: ${s?.points ?? 0}'),
                            if (s?.lastFilter != null)
                              Text(
                                'Depth used (last frame): '
                                '${(s!.lastFilter!.frac(s.lastFilter!.accepted) * 100).toStringAsFixed(0)}%',
                              ),
                            Text(
                              'Coverage (≥3 views): ${((s?.coverage ?? 0) * 100).toStringAsFixed(0)}%',
                            ),
                            if ((s?.rejectedTracking ?? 0) > 0)
                              Text(
                                'Rejected (bad tracking): ${s!.rejectedTracking}',
                              ),
                          ],
                        ),
                      ),
                    ),
                  ),
                ),
                if (hint.isNotEmpty)
                  Positioned(
                    left: 0,
                    right: 0,
                    bottom: 110,
                    child: Center(
                      child: Chip(
                        avatar: const Icon(
                          Icons.tips_and_updates_outlined,
                          size: 18,
                        ),
                        label: Text(hint),
                      ),
                    ),
                  ),
                if (_finishing)
                  Positioned.fill(
                    child: ColoredBox(
                      color: Colors.black54,
                      child: Center(
                        child: Column(
                          mainAxisSize: MainAxisSize.min,
                          children: [
                            const CircularProgressIndicator(),
                            const SizedBox(height: 16),
                            Text('$_finishStep…', textAlign: TextAlign.center),
                          ],
                        ),
                      ),
                    ),
                  ),
              ],
            ),
      bottomNavigationBar: _error != null
          ? null
          : SafeArea(
              child: Padding(
                padding: const EdgeInsets.all(12),
                child: Row(
                  children: [
                    Expanded(
                      child: OutlinedButton.icon(
                        onPressed: _finishing
                            ? null
                            : () async {
                                setState(() => _paused = !_paused);
                                _paused
                                    ? await widget.source.pause()
                                    : await widget.source.resume();
                              },
                        icon: Icon(_paused ? Icons.play_arrow : Icons.pause),
                        label: Text(_paused ? 'Resume' : 'Pause'),
                      ),
                    ),
                    const SizedBox(width: 12),
                    Expanded(
                      child: FilledButton.icon(
                        onPressed: _finishing ? null : _finish,
                        icon: const Icon(Icons.check),
                        label: const Text('Finish'),
                      ),
                    ),
                  ],
                ),
              ),
            ),
    );
  }
}
