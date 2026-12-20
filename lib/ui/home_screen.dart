import 'package:flutter/material.dart';

import '../capture/capture_source.dart';
import '../pipeline/scan_engine.dart';
import '../storage/project_store.dart';
import 'scan_screen.dart';
import 'viewer_screen.dart';

class HomeScreen extends StatefulWidget {
  const HomeScreen({super.key, required this.store});
  final ProjectStore store;

  @override
  State<HomeScreen> createState() => _HomeScreenState();
}

class _HomeScreenState extends State<HomeScreen> {
  late Future<List<ProjectInfo>> _projects = widget.store.list();

  void _refresh() => setState(() => _projects = widget.store.list());

  Future<void> _newScan() async {
    var mode = ScanMode.room;
    var demo = false;
    final go = await showModalBottomSheet<bool>(
      context: context,
      showDragHandle: true,
      isScrollControlled: true,
      builder: (ctx) => StatefulBuilder(
        builder: (ctx, set) => SingleChildScrollView(
          child: Padding(
            padding: const EdgeInsets.fromLTRB(20, 0, 20, 24),
            child: Column(
              mainAxisSize: MainAxisSize.min,
              crossAxisAlignment: CrossAxisAlignment.stretch,
              children: [
                Text('New scan', style: Theme.of(ctx).textTheme.titleLarge),
                const SizedBox(height: 16),
                SegmentedButton<ScanMode>(
                  segments: const [
                    ButtonSegment(
                      value: ScanMode.room,
                      icon: Icon(Icons.meeting_room_outlined),
                      label: Text('Room / building'),
                    ),
                    ButtonSegment(
                      value: ScanMode.object,
                      icon: Icon(Icons.chair_outlined),
                      label: Text('Object'),
                    ),
                  ],
                  selected: {mode},
                  onSelectionChanged: (s) => set(() => mode = s.first),
                ),
                const SizedBox(height: 8),
                Text(
                  mode == ScanMode.room
                      ? 'Range 0.25–4.5 m, 1 cm points, 2 cm mesh. Walk slowly along walls; cover floor and ceiling.'
                      : 'Range 0.15–1.5 m, 3 mm points, 6 mm mesh. Circle the object slowly at 30–60 cm.',
                  style: Theme.of(ctx).textTheme.bodySmall,
                ),
                SwitchListTile(
                  contentPadding: EdgeInsets.zero,
                  title: const Text('Demo mode (synthetic room)'),
                  subtitle: const Text(
                    'Runs the full pipeline without a depth sensor',
                  ),
                  value: demo,
                  onChanged: (v) => set(() => demo = v),
                ),
                const SizedBox(height: 8),
                FilledButton.icon(
                  onPressed: () => Navigator.pop(ctx, true),
                  icon: const Icon(Icons.view_in_ar),
                  label: const Text('Start scanning'),
                ),
              ],
            ),
          ),
        ),
      ),
    );
    if (go != true || !mounted) return;
    final outcome = await Navigator.push<ScanOutcome>(
      context,
      MaterialPageRoute(
        builder: (_) => ScanScreen(
          store: widget.store,
          mode: mode,
          source: demo ? SyntheticCaptureSource() : NativeCaptureSource(),
        ),
      ),
    );
    _refresh();
    if (outcome != null && mounted) {
      await Navigator.push(
        context,
        MaterialPageRoute(
          builder: (_) => ViewerScreen(
            store: widget.store,
            result: outcome.result,
            projectId: outcome.projectId,
            name: outcome.name,
          ),
        ),
      );
      _refresh();
    }
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(title: const Text('ScanForge')),
      floatingActionButton: FloatingActionButton.extended(
        onPressed: _newScan,
        icon: const Icon(Icons.add_a_photo_outlined),
        label: const Text('New scan'),
      ),
      body: FutureBuilder<List<ProjectInfo>>(
        future: _projects,
        builder: (context, snap) {
          if (!snap.hasData) {
            return const Center(child: CircularProgressIndicator());
          }
          final items = snap.data!;
          if (items.isEmpty) {
            return const Center(
              child: Padding(
                padding: EdgeInsets.all(32),
                child: Text(
                  'Scan rooms and objects with your phone\'s depth sensor and export\n'
                  'point clouds (PLY/XYZ/PTS), 3ds Max meshes (OBJ) and AutoCAD drawings (DXF).',
                  textAlign: TextAlign.center,
                ),
              ),
            );
          }
          return ListView.separated(
            itemCount: items.length,
            separatorBuilder: (_, _) => const Divider(height: 1),
            itemBuilder: (context, i) {
              final p = items[i];
              return ListTile(
                leading: Icon(
                  p.mode == 'room'
                      ? Icons.meeting_room_outlined
                      : Icons.chair_outlined,
                ),
                title: Text(p.name),
                subtitle: Text(
                  '${p.points} points · ${p.created.toLocal().toString().substring(0, 16)}',
                ),
                trailing: IconButton(
                  icon: const Icon(Icons.delete_outline),
                  onPressed: () async {
                    final ok = await showDialog<bool>(
                      context: context,
                      builder: (c) => AlertDialog(
                        title: const Text('Delete scan?'),
                        content: Text(
                          '"${p.name}" and its files will be permanently deleted.',
                        ),
                        actions: [
                          TextButton(
                            onPressed: () => Navigator.pop(c, false),
                            child: const Text('Cancel'),
                          ),
                          FilledButton(
                            onPressed: () => Navigator.pop(c, true),
                            child: const Text('Delete'),
                          ),
                        ],
                      ),
                    );
                    if (ok == true) {
                      await widget.store.delete(p);
                      _refresh();
                    }
                  },
                ),
                onTap: () async {
                  final nav = Navigator.of(context);
                  final messenger = ScaffoldMessenger.of(context);
                  showDialog<void>(
                    context: context,
                    barrierDismissible: false,
                    builder: (_) => const PopScope(
                      canPop: false,
                      child: Center(child: CircularProgressIndicator()),
                    ),
                  );
                  final ScanResult r;
                  try {
                    r = await widget.store.load(p);
                  } catch (e) {
                    nav.pop();
                    messenger.showSnackBar(
                      SnackBar(content: Text('Could not open this scan: $e')),
                    );
                    return;
                  }
                  nav.pop();
                  await nav.push(
                    MaterialPageRoute(
                      builder: (_) => ViewerScreen(
                        store: widget.store,
                        result: r,
                        projectId: p.id,
                        name: p.name,
                      ),
                    ),
                  );
                  _refresh();
                },
              );
            },
          );
        },
      ),
    );
  }
}
