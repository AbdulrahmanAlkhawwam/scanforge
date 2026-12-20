package com.scanforge.scanforge

import android.app.Activity
import io.flutter.embedding.engine.FlutterEngine
import io.flutter.plugin.common.EventChannel
import io.flutter.plugin.common.MethodCall
import io.flutter.plugin.common.MethodChannel

/** Wires the Dart channels (see lib/capture/capture_source.dart) to ARCore. */
class ScanForgePlugin(activity: Activity, private val engine: FlutterEngine) : MethodChannel.MethodCallHandler {
    val controller = ArCoreController(activity)
    private val method = MethodChannel(engine.dartExecutor.binaryMessenger, "scanforge/capture")

    init {
        method.setMethodCallHandler(this)
        EventChannel(engine.dartExecutor.binaryMessenger, "scanforge/keyframes").setStreamHandler(object : EventChannel.StreamHandler {
            override fun onListen(arguments: Any?, events: EventChannel.EventSink?) { controller.keyframeSink = events }
            override fun onCancel(arguments: Any?) { controller.keyframeSink = null }
        })
        EventChannel(engine.dartExecutor.binaryMessenger, "scanforge/status").setStreamHandler(object : EventChannel.StreamHandler {
            override fun onListen(arguments: Any?, events: EventChannel.EventSink?) { controller.statusSink = events }
            override fun onCancel(arguments: Any?) { controller.statusSink = null }
        })
    }

    override fun onMethodCall(call: MethodCall, result: MethodChannel.Result) {
        try {
            when (call.method) {
                "getCapabilities" -> result.success(controller.capabilities())
                "start" -> {
                    controller.start(
                        minTransM = (call.argument<Double>("minTransM") ?: 0.05).toFloat(),
                        minRotDeg = (call.argument<Double>("minRotDeg") ?: 5.0).toFloat(),
                        maxHz = (call.argument<Double>("maxHz") ?: 5.0).toFloat(),
                    )
                    result.success(null)
                }
                "pause" -> { controller.capturing = false; result.success(null) }
                "resume" -> { controller.capturing = true; result.success(null) }
                "stop" -> { controller.stop(); result.success(null) }
                "createPreview" -> result.success(
                    controller.createPreview(engine.renderer, call.argument<Int>("width") ?: 720, call.argument<Int>("height") ?: 1280),
                )
                "resizePreview" -> {
                    controller.resizePreview(call.argument<Int>("width") ?: 0, call.argument<Int>("height") ?: 0)
                    result.success(null)
                }
                "disposePreview" -> { controller.disposePreview(); result.success(null) }
                else -> result.notImplemented()
            }
        } catch (e: Exception) {
            result.error("AR_ERROR", e.message ?: e.toString(), null)
        }
    }
}
