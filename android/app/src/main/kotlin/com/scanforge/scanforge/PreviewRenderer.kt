package com.scanforge.scanforge

import android.opengl.EGL14
import android.opengl.EGLConfig
import android.opengl.EGLContext
import android.opengl.EGLDisplay
import android.opengl.EGLSurface
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import android.view.Choreographer
import io.flutter.view.TextureRegistry
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

/**
 * Renders the AR camera preview on its own GL thread into a Flutter texture
 * (SurfaceProducer). Unlike an embedded Android view this costs Flutter's UI
 * thread nothing: Flutter just composites the latest buffer.
 *
 * [gl] is called on the render thread with a current EGL context:
 * onCreated() once per context, onSize() on resize, onDraw() every vsync.
 */
class PreviewRenderer(
    private val producer: TextureRegistry.SurfaceProducer,
    private val gl: Callbacks,
) {
    interface Callbacks {
        fun onCreated()
        fun onSize(width: Int, height: Int)
        fun onDraw()
    }

    val textureId: Long get() = producer.id()

    private val thread = HandlerThread("ScanForgePreview").also { it.start() }
    private val handler = Handler(thread.looper)
    private val mainHandler = Handler(android.os.Looper.getMainLooper())
    @Volatile private var framePending = false
    private var display: EGLDisplay = EGL14.EGL_NO_DISPLAY
    private var context: EGLContext = EGL14.EGL_NO_CONTEXT
    private var config: EGLConfig? = null
    private var surface: EGLSurface = EGL14.EGL_NO_SURFACE
    private var width = 0
    private var height = 0
    @Volatile private var running = false
    @Volatile private var released = false

    private val frameCallback = object : Choreographer.FrameCallback {
        override fun doFrame(frameTimeNanos: Long) {
            if (!running) return
            drawOnce()
            Choreographer.getInstance().postFrameCallback(this)
        }
    }

    init {
        producer.setCallback(object : TextureRegistry.SurfaceProducer.Callback {
            override fun onSurfaceAvailable() = runSync { createSurface() }
            override fun onSurfaceCleanup() = runSync { destroySurface() }
        })
        runSync { initEgl() }
    }

    fun setSize(w: Int, h: Int) {
        if (w <= 0 || h <= 0) return
        producer.setSize(w, h)
        runSync {
            width = w
            height = h
            destroySurface()
            createSurface()
        }
    }

    fun resume() = handler.post {
        if (released || running) return@post
        running = true
        Choreographer.getInstance().postFrameCallback(frameCallback)
    }

    fun pause() {
        running = false
    }

    fun release() {
        running = false
        runSync {
            destroySurface()
            if (context != EGL14.EGL_NO_CONTEXT) EGL14.eglDestroyContext(display, context)
            if (display != EGL14.EGL_NO_DISPLAY) EGL14.eglTerminate(display)
            context = EGL14.EGL_NO_CONTEXT
            display = EGL14.EGL_NO_DISPLAY
            released = true
        }
        producer.release()
        thread.quitSafely()
    }

    // ------------------------------------------------------------ render thread

    private fun initEgl() {
        display = EGL14.eglGetDisplay(EGL14.EGL_DEFAULT_DISPLAY)
        val v = IntArray(2)
        check(EGL14.eglInitialize(display, v, 0, v, 1)) { "eglInitialize failed" }
        val attrs = intArrayOf(
            EGL14.EGL_RED_SIZE, 8, EGL14.EGL_GREEN_SIZE, 8, EGL14.EGL_BLUE_SIZE, 8, EGL14.EGL_ALPHA_SIZE, 8,
            EGL14.EGL_RENDERABLE_TYPE, EGL14.EGL_OPENGL_ES2_BIT,
            EGL14.EGL_SURFACE_TYPE, EGL14.EGL_WINDOW_BIT,
            EGL14.EGL_NONE,
        )
        val configs = arrayOfNulls<EGLConfig>(1)
        val n = IntArray(1)
        check(EGL14.eglChooseConfig(display, attrs, 0, configs, 0, 1, n, 0) && n[0] > 0) { "no EGL config" }
        config = configs[0]
        context = EGL14.eglCreateContext(
            display, config, EGL14.EGL_NO_CONTEXT,
            intArrayOf(EGL14.EGL_CONTEXT_CLIENT_VERSION, 2, EGL14.EGL_NONE), 0,
        )
        check(context != EGL14.EGL_NO_CONTEXT) { "eglCreateContext failed" }
        // A 1x1 pbuffer lets us create GL objects before a window surface exists.
        val pb = EGL14.eglCreatePbufferSurface(display, config, intArrayOf(EGL14.EGL_WIDTH, 1, EGL14.EGL_HEIGHT, 1, EGL14.EGL_NONE), 0)
        EGL14.eglMakeCurrent(display, pb, pb, context)
        gl.onCreated()
        EGL14.eglMakeCurrent(display, EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_CONTEXT)
        EGL14.eglDestroySurface(display, pb)
    }

    private fun createSurface() {
        if (released || surface != EGL14.EGL_NO_SURFACE || width == 0) return
        val s = producer.surface ?: return
        if (!s.isValid) return
        surface = EGL14.eglCreateWindowSurface(display, config, s, intArrayOf(EGL14.EGL_NONE), 0)
        if (surface == EGL14.EGL_NO_SURFACE) {
            Log.w(TAG, "eglCreateWindowSurface failed: 0x${Integer.toHexString(EGL14.eglGetError())}")
            return
        }
        EGL14.eglMakeCurrent(display, surface, surface, context)
        gl.onSize(width, height)
    }

    private fun destroySurface() {
        if (surface == EGL14.EGL_NO_SURFACE) return
        EGL14.eglMakeCurrent(display, EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_CONTEXT)
        EGL14.eglDestroySurface(display, surface)
        surface = EGL14.EGL_NO_SURFACE
    }

    private fun drawOnce() {
        if (surface == EGL14.EGL_NO_SURFACE) {
            createSurface()
            if (surface == EGL14.EGL_NO_SURFACE) return
        }
        if (!EGL14.eglMakeCurrent(display, surface, surface, context)) return
        try {
            gl.onDraw()
        } catch (e: Exception) {
            Log.w(TAG, "draw failed: $e")
        }
        if (!EGL14.eglSwapBuffers(display, surface)) {
            // Surface lost (e.g. app backgrounded): recreate on next frame.
            destroySurface()
        }
        // Flutter's frame scheduling must happen on the platform (main) thread.
        if (!framePending) {
            framePending = true
            mainHandler.post { framePending = false; if (!released) producer.scheduleFrame() }
        }
    }

    private fun runSync(block: () -> Unit) {
        if (Thread.currentThread() === thread) { block(); return }
        val latch = CountDownLatch(1)
        handler.post { try { block() } finally { latch.countDown() } }
        latch.await(2, TimeUnit.SECONDS)
    }

    companion object { private const val TAG = "ScanForge" }
}
