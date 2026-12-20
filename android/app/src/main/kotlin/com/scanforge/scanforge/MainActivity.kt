package com.scanforge.scanforge

import io.flutter.embedding.android.FlutterActivity
import io.flutter.embedding.engine.FlutterEngine

class MainActivity : FlutterActivity() {
    private var plugin: ScanForgePlugin? = null

    override fun configureFlutterEngine(flutterEngine: FlutterEngine) {
        super.configureFlutterEngine(flutterEngine)
        plugin = ScanForgePlugin(this, flutterEngine)
    }

    override fun onResume() {
        super.onResume()
        plugin?.controller?.onHostResume()
    }

    override fun onPause() {
        plugin?.controller?.onHostPause()
        super.onPause()
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        plugin?.controller?.onPermissionResult(requestCode, grantResults)
    }
}
