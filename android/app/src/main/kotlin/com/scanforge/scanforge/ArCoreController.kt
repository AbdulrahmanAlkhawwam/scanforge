package com.scanforge.scanforge

import android.Manifest
import android.app.Activity
import android.content.Context
import android.content.pm.PackageManager
import android.opengl.GLES11Ext
import android.opengl.GLES20
import android.os.Handler
import android.os.Looper
import android.util.Log
import android.view.Surface
import android.view.WindowManager
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import com.google.ar.core.ArCoreApk
import com.google.ar.core.Config
import com.google.ar.core.Coordinates2d
import com.google.ar.core.Frame
import com.google.ar.core.Session
import com.google.ar.core.TrackingFailureReason
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.NotYetAvailableException
import io.flutter.plugin.common.EventChannel
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import java.util.concurrent.Executors
import io.flutter.view.TextureRegistry
import kotlin.math.acos
import kotlin.math.sqrt

/**
 * Owns the ARCore session, renders the camera background into a Flutter
 * texture (see [PreviewRenderer]), and emits depth keyframes in the SFKF
 * binary format.
 */
class ArCoreController(private val activity: Activity) : PreviewRenderer.Callbacks {
    var keyframeSink: EventChannel.EventSink? = null
    var statusSink: EventChannel.EventSink? = null
    @Volatile var capturing = false

    private val main = Handler(Looper.getMainLooper())
    private val encoder = Executors.newSingleThreadExecutor()
    private var session: Session? = null
    private var preview: PreviewRenderer? = null
    private var depthMode = Config.DepthMode.DISABLED
    private var pendingStart = false
    private var installRequested = false

    private var minTrans = 0.05f
    private var minRot = 5f
    private var minInterval = 0.2

    private var lastPose: FloatArray? = null
    private var lastKfTime = 0.0
    private var prevPose: FloatArray? = null
    private var prevTime = 0.0
    private var frameId = 0
    private var fpsEma = 0.0
    private var pendingEncodes = 0

    private val background = BackgroundRenderer()
    private var viewW = 1
    private var viewH = 1
    private var geometryChanged = true

    fun capabilities(): Map<String, Any> {
        val availability = ArCoreApk.getInstance().checkAvailability(activity)
        if (availability.isTransient) Thread.sleep(200)
        val supported = ArCoreApk.getInstance().checkAvailability(activity).isSupported
        var depth = false
        if (supported && hasCameraPermission()) {
            try {
                val s = session ?: Session(activity)
                depth = s.isDepthModeSupported(Config.DepthMode.RAW_DEPTH_ONLY) || s.isDepthModeSupported(Config.DepthMode.AUTOMATIC)
                if (session == null) s.close()
            } catch (_: Exception) {}
        } else if (supported) {
            depth = true // cannot probe without permission; start() will verify
        }
        return mapOf(
            "lidar" to false,
            "depth" to (supported && depth),
            "reason" to if (!supported) "ARCore is not supported on this device." else if (!depth) "This device does not support the ARCore Depth API." else "",
        )
    }

    private fun hasCameraPermission() =
        ContextCompat.checkSelfPermission(activity, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED

    fun start(minTransM: Float, minRotDeg: Float, maxHz: Float) {
        minTrans = minTransM
        minRot = minRotDeg
        minInterval = 1.0 / maxHz.coerceIn(0.5f, 15f)
        if (!hasCameraPermission()) {
            pendingStart = true
            ActivityCompat.requestPermissions(activity, arrayOf(Manifest.permission.CAMERA), PERMISSION_CODE)
            return
        }
        when (ArCoreApk.getInstance().requestInstall(activity, !installRequested)) {
            ArCoreApk.InstallStatus.INSTALL_REQUESTED -> { installRequested = true; pendingStart = true; return }
            else -> {}
        }
        val s = session ?: Session(activity).also { session = it }
        val config = Config(s).apply {
            // AUTOMATIC gives dense depth (raw depth from motion is very sparse on
            // phones without a ToF sensor); raw confidence is still read per pixel.
            depthMode = when {
                s.isDepthModeSupported(Config.DepthMode.AUTOMATIC) -> Config.DepthMode.AUTOMATIC
                s.isDepthModeSupported(Config.DepthMode.RAW_DEPTH_ONLY) -> Config.DepthMode.RAW_DEPTH_ONLY
                else -> throw IllegalStateException("ARCore Depth API not supported on this device")
            }
            focusMode = Config.FocusMode.AUTO
            updateMode = Config.UpdateMode.LATEST_CAMERA_IMAGE
            lightEstimationMode = Config.LightEstimationMode.DISABLED
            planeFindingMode = Config.PlaneFindingMode.DISABLED
        }
        depthMode = config.depthMode
        s.configure(config)
        s.resume()
        preview?.resume()
        lastPose = null
        capturing = true
        pendingStart = false
    }

    fun stop() {
        capturing = false
        preview?.pause()
        session?.pause()
    }

    fun onPermissionResult(code: Int, results: IntArray) {
        if (code != PERMISSION_CODE) return
        if (results.isNotEmpty() && results[0] == PackageManager.PERMISSION_GRANTED && pendingStart) {
            try { start(minTrans, minRot, (1.0 / minInterval).toFloat()) } catch (e: Exception) { sendStatus(0, e.message ?: "error", "") }
        } else {
            sendStatus(0, "Camera permission denied", "Allow camera access in Settings to scan")
        }
    }

    fun onHostResume() {
        if (pendingStart && installRequested) {
            try { start(minTrans, minRot, (1.0 / minInterval).toFloat()) } catch (e: Exception) { sendStatus(0, e.message ?: "error", "") }
        } else if (capturing) {
            try { session?.resume() } catch (_: Exception) {}
            preview?.resume()
        }
    }

    fun onHostPause() {
        preview?.pause()
        session?.pause()
    }

    /** Creates the preview texture; returns its Flutter texture id. */
    fun createPreview(textures: TextureRegistry, width: Int, height: Int): Long {
        preview?.release()
        val p = PreviewRenderer(textures.createSurfaceProducer(), this)
        p.setSize(width, height)
        preview = p
        if (capturing) p.resume()
        return p.textureId
    }

    fun resizePreview(width: Int, height: Int) { preview?.setSize(width, height) }

    fun disposePreview() {
        preview?.release()
        preview = null
    }

    // ---------------------------------------------------------------- GL (render thread)

    override fun onCreated() {
        GLES20.glClearColor(0f, 0f, 0f, 1f)
        background.create()
    }

    override fun onSize(width: Int, height: Int) {
        GLES20.glViewport(0, 0, width, height)
        viewW = width
        viewH = height
        geometryChanged = true
    }

    @Suppress("DEPRECATION")
    override fun onDraw() {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT)
        val s = session ?: return
        try {
            s.setCameraTextureName(background.textureId)
            if (geometryChanged) {
                val rotation = (activity.getSystemService(Context.WINDOW_SERVICE) as WindowManager).defaultDisplay.rotation
                s.setDisplayGeometry(rotation, viewW, viewH)
                geometryChanged = false
            }
            val frame = s.update()
            background.draw(frame)
            processFrame(frame)
        } catch (e: Exception) {
            // Session paused or camera unavailable: skip this frame.
        }
    }

    private fun processFrame(frame: Frame) {
        val camera = frame.camera
        val t = frame.timestamp / 1e9
        val pose = FloatArray(16).also { camera.pose.toMatrix(it, 0) }
        // Angular velocity between consecutive frames (motion-blur proxy).
        var angVel = 0.0
        prevPose?.let { p -> if (t > prevTime) angVel = rotationAngleDeg(p, pose) / (t - prevTime) }
        if (t > prevTime && prevTime > 0) fpsEma = fpsEma * 0.9 + 0.1 / (t - prevTime)
        prevPose = pose
        prevTime = t

        val tracking = camera.trackingState
        val trackingCode = when (tracking) { TrackingState.TRACKING -> 2; TrackingState.PAUSED -> 1; else -> 0 }
        val reason = when (camera.trackingFailureReason) {
            TrackingFailureReason.NONE -> ""
            TrackingFailureReason.BAD_STATE -> "bad state"
            TrackingFailureReason.INSUFFICIENT_LIGHT -> "too dark"
            TrackingFailureReason.EXCESSIVE_MOTION -> "moving too fast"
            TrackingFailureReason.INSUFFICIENT_FEATURES -> "point at textured surfaces"
            TrackingFailureReason.CAMERA_UNAVAILABLE -> "camera unavailable"
            else -> ""
        }
        val hint = when {
            trackingCode != 2 -> if (reason.isNotEmpty()) "Tracking lost: $reason" else "Move slowly to start tracking"
            angVel > 90 -> "Slow down — moving too fast blurs depth"
            else -> "Scanning — sweep slowly, overlap each pass"
        }
        if (frameId % 6 == 0) sendStatus(trackingCode, reason, hint)
        frameId++
        if (!capturing || tracking != TrackingState.TRACKING || angVel > 90) return
        if (t - lastKfTime < minInterval) return
        lastPose?.let { lp ->
            val dx = pose[12] - lp[12]; val dy = pose[13] - lp[13]; val dz = pose[14] - lp[14]
            val moved = sqrt(dx * dx + dy * dy + dz * dz)
            if (moved < minTrans && rotationAngleDeg(lp, pose) < minRot) return
        }
        if (pendingEncodes > 2) return // back-pressure: Dart is behind

        // Acquire images, bulk-copy their planes (fast), close them, and do the
        // per-pixel work on a background thread so the camera preview stays smooth.
        val dense = try {
            if (depthMode == Config.DepthMode.AUTOMATIC) frame.acquireDepthImage16Bits() else frame.acquireRawDepthImage16Bits()
        } catch (_: NotYetAvailableException) { return } catch (_: Exception) { return }
        val raw = if (depthMode == Config.DepthMode.AUTOMATIC) {
            try { frame.acquireRawDepthImage16Bits() } catch (_: Exception) { null }
        } else null
        val rawConf = try { frame.acquireRawDepthConfidenceImage() } catch (_: Exception) { null }
        val camImg = try { frame.acquireCameraImage() } catch (_: Exception) { null }
        if (camImg == null) { dense.close(); raw?.close(); rawConf?.close(); return }

        val denseP: PlaneCopy
        val rawP: PlaneCopy?
        val confP: PlaneCopy?
        val yP: PlaneCopy; val uP: PlaneCopy; val vP: PlaneCopy
        val dw0: Int; val dh0: Int; val iw: Int; val ih: Int
        try {
            dw0 = dense.width; dh0 = dense.height; iw = camImg.width; ih = camImg.height
            denseP = PlaneCopy.of(dense.planes[0])
            rawP = raw?.takeIf { it.width == dw0 && it.height == dh0 }?.let { PlaneCopy.of(it.planes[0]) }
            confP = rawConf?.takeIf { it.width == dw0 && it.height == dh0 }?.let { PlaneCopy.of(it.planes[0]) }
            yP = PlaneCopy.of(camImg.planes[0]); uP = PlaneCopy.of(camImg.planes[1]); vP = PlaneCopy.of(camImg.planes[2])
        } finally {
            dense.close(); raw?.close(); rawConf?.close(); camImg.close()
        }
        // Image intrinsics match the CPU image; depth shares its field of view.
        val k = camera.imageIntrinsics
        val f = k.focalLength; val c = k.principalPoint; val dims = k.imageDimensions
        val id = frameId
        lastPose = pose
        lastKfTime = t
        pendingEncodes++
        encoder.execute {
            try {
                val bytes = buildKeyframe(id, t, pose, f, c, dims, dw0, dh0, denseP, rawP, confP, iw, ih, yP, uP, vP)
                main.post {
                    pendingEncodes--
                    keyframeSink?.success(bytes)
                }
            } catch (e: Exception) {
                Log.e(TAG, "keyframe $id failed", e)
                main.post { pendingEncodes-- }
            }
        }
    }

    private fun buildKeyframe(
        id: Int, t: Double, pose: FloatArray, f: FloatArray, c: FloatArray, dims: IntArray,
        dw0: Int, dh0: Int, denseP: PlaneCopy, rawP: PlaneCopy?, confP: PlaneCopy?,
        iw: Int, ih: Int, yP: PlaneCopy, uP: PlaneCopy, vP: PlaneCopy,
    ): ByteArray {
        // Keep at most ~256 px wide: plenty for fusion, bounded cost per frame.
        val step = maxOf(1, (dw0 + 255) / 256)
        val dw = dw0 / step; val dh = dh0 / step
        val n = dw * dh
        val depth = FloatArray(n)
        val conf = ByteArray(n)
        var valid = 0; var confSum = 0L; var rawAgree = 0
        for (y in 0 until dh) for (x in 0 until dw) {
            val sx = x * step; val sy = y * step
            // 16-bit depth images from ARCore: all 16 bits are millimetres.
            val mm = denseP.u16(sx, sy)
            val i = y * dw + x
            if (mm == 0) { depth[i] = 0f; conf[i] = 0; continue }
            depth[i] = mm / 1000f
            valid++
            // Confidence: raw confidence where raw depth agrees with the dense
            // value, otherwise a moderate default for interpolated pixels.
            var cv = if (rawP == null && confP != null) confP.u8(sx, sy) else 90
            if (rawP != null && confP != null) {
                val rmm = rawP.u16(sx, sy)
                if (rmm != 0 && kotlin.math.abs(rmm - mm) <= maxOf(20, mm / 50)) { cv = maxOf(90, confP.u8(sx, sy)); rawAgree++ }
            }
            conf[i] = cv.toByte()
            confSum += cv
        }
        val rgb = ByteArray(n * 3)
        for (y in 0 until dh) for (x in 0 until dw) {
            val ix = ((x + 0.5f) * iw / dw).toInt().coerceIn(0, iw - 1)
            val iy = ((y + 0.5f) * ih / dh).toInt().coerceIn(0, ih - 1)
            val yy = yP.u8(ix, iy).toFloat()
            val cb = uP.u8(ix / 2, iy / 2) - 128f
            val cr = vP.u8(ix / 2, iy / 2) - 128f
            val o = (y * dw + x) * 3
            rgb[o] = (yy + 1.402f * cr).toInt().coerceIn(0, 255).toByte()
            rgb[o + 1] = (yy - 0.344136f * cb - 0.714136f * cr).toInt().coerceIn(0, 255).toByte()
            rgb[o + 2] = (yy + 1.772f * cb).toInt().coerceIn(0, 255).toByte()
        }
        val sx = dw.toFloat() / dims[0]; val sy = dh.toFloat() / dims[1]
        val intr = floatArrayOf(f[0] * sx, f[1] * sy, c[0] * sx, c[1] * sy)
        Log.i(TAG, "kf $id depth ${dw0}x${dh0}->${dw}x${dh} valid=${valid * 100 / maxOf(1, n)}% " +
            "rawAgree=${rawAgree * 100 / maxOf(1, valid)}% confMean=${if (valid > 0) confSum / valid else 0} " +
            "img ${iw}x${ih} intr=${intr.joinToString(",") { "%.1f".format(it) }}")
        return KeyframeEncoder.encode(id, t, dw, dh, intr, pose, depth, conf, rgb, confMax = 255, lidar = false, tracking = 2)
    }

    private fun sendStatus(tracking: Int, reason: String, hint: String) {
        val fps = fpsEma
        main.post { statusSink?.success(mapOf("tracking" to tracking, "reason" to reason, "fps" to fps, "hint" to hint)) }
    }

    private fun rotationAngleDeg(a: FloatArray, b: FloatArray): Double {
        // trace(Ra^T Rb) = 1 + 2 cos(theta); column-major 3x3 blocks.
        var tr = 0.0
        for (col in 0 until 3) for (row in 0 until 3) tr += a[col * 4 + row] * b[col * 4 + row]
        return Math.toDegrees(acos(((tr - 1) / 2).coerceIn(-1.0, 1.0)))
    }

    companion object {
        const val PERMISSION_CODE = 4711
        const val TAG = "ScanForge"
    }
}

/** Minimal external-OES camera background renderer. */
class BackgroundRenderer {
    var textureId = -1
        private set
    private var program = 0
    private val quad = floatArrayOf(-1f, -1f, 1f, -1f, -1f, 1f, 1f, 1f)
    private val quadBuf: FloatBuffer = buf(quad)
    private val texBuf: FloatBuffer = buf(FloatArray(8))

    private fun buf(a: FloatArray): FloatBuffer =
        ByteBuffer.allocateDirect(a.size * 4).order(ByteOrder.nativeOrder()).asFloatBuffer().apply { put(a); position(0) }

    fun create() {
        val tex = IntArray(1)
        GLES20.glGenTextures(1, tex, 0)
        textureId = tex[0]
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, textureId)
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE)
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE)
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR)
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR)
        val vs = """
            attribute vec4 a_Position; attribute vec2 a_TexCoord; varying vec2 v_TexCoord;
            void main() { gl_Position = a_Position; v_TexCoord = a_TexCoord; }
        """.trimIndent()
        val fs = """
            #extension GL_OES_EGL_image_external : require
            precision mediump float; varying vec2 v_TexCoord; uniform samplerExternalOES s_Texture;
            void main() { gl_FragColor = texture2D(s_Texture, v_TexCoord); }
        """.trimIndent()
        program = GLES20.glCreateProgram().also {
            GLES20.glAttachShader(it, compile(GLES20.GL_VERTEX_SHADER, vs))
            GLES20.glAttachShader(it, compile(GLES20.GL_FRAGMENT_SHADER, fs))
            GLES20.glLinkProgram(it)
        }
    }

    private fun compile(type: Int, src: String): Int = GLES20.glCreateShader(type).also {
        GLES20.glShaderSource(it, src)
        GLES20.glCompileShader(it)
    }

    fun draw(frame: Frame) {
        if (frame.hasDisplayGeometryChanged()) {
            quadBuf.position(0); texBuf.position(0)
            frame.transformCoordinates2d(Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES, quadBuf, Coordinates2d.TEXTURE_NORMALIZED, texBuf)
        }
        if (frame.timestamp == 0L) return
        quadBuf.position(0); texBuf.position(0)
        GLES20.glDisable(GLES20.GL_DEPTH_TEST)
        GLES20.glDepthMask(false)
        GLES20.glUseProgram(program)
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0)
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, textureId)
        val pos = GLES20.glGetAttribLocation(program, "a_Position")
        val tc = GLES20.glGetAttribLocation(program, "a_TexCoord")
        GLES20.glVertexAttribPointer(pos, 2, GLES20.GL_FLOAT, false, 0, quadBuf)
        GLES20.glVertexAttribPointer(tc, 2, GLES20.GL_FLOAT, false, 0, texBuf)
        GLES20.glEnableVertexAttribArray(pos)
        GLES20.glEnableVertexAttribArray(tc)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4)
        GLES20.glDisableVertexAttribArray(pos)
        GLES20.glDisableVertexAttribArray(tc)
        GLES20.glDepthMask(true)
        GLES20.glEnable(GLES20.GL_DEPTH_TEST)
    }
}

/** Owned copy of an image plane, so the Image can be closed immediately. */
class PlaneCopy(private val data: ByteArray, private val rowStride: Int, private val pixelStride: Int) {
    fun u8(x: Int, y: Int): Int = data[y * rowStride + x * pixelStride].toInt() and 0xFF
    fun u16(x: Int, y: Int): Int {
        val o = y * rowStride + x * pixelStride
        return (data[o].toInt() and 0xFF) or ((data[o + 1].toInt() and 0xFF) shl 8)
    }

    companion object {
        fun of(p: android.media.Image.Plane): PlaneCopy {
            val buf = p.buffer.duplicate()
            buf.rewind()
            val arr = ByteArray(buf.remaining())
            buf.get(arr)
            return PlaneCopy(arr, p.rowStride, p.pixelStride)
        }
    }
}
