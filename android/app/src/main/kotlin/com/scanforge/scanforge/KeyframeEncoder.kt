package com.scanforge.scanforge

import java.nio.ByteBuffer
import java.nio.ByteOrder

/** SFKF v1 binary keyframe — must match lib/core/keyframe.dart KeyframeCodec. */
object KeyframeEncoder {
    private const val MAGIC = 0x464B4653 // 'SFKF' little-endian
    private const val HEADER = 128

    fun encode(
        id: Int, timestamp: Double, w: Int, h: Int, intr: FloatArray, pose: FloatArray,
        depth: FloatArray, conf: ByteArray, rgb: ByteArray, confMax: Int, lidar: Boolean, tracking: Int,
    ): ByteArray {
        val n = w * h
        val b = ByteBuffer.allocate(HEADER + n * 8).order(ByteOrder.LITTLE_ENDIAN)
        b.putInt(0, MAGIC)
        b.putShort(4, 1)
        b.putShort(6, if (lidar) 1 else 0)
        b.putInt(8, id)
        b.putDouble(12, timestamp)
        b.putShort(20, w.toShort())
        b.putShort(22, h.toShort())
        for (i in 0 until 4) b.putFloat(24 + i * 4, intr[i])
        for (i in 0 until 16) b.putFloat(40 + i * 4, pose[i])
        b.put(104, tracking.toByte())
        b.put(105, confMax.toByte())
        b.put(108, if (lidar) 0 else 1) // SensorKind index: 0 lidar, 1 tof
        b.position(HEADER)
        for (d in depth) b.putFloat(d)
        b.put(conf)
        b.put(rgb)
        return b.array()
    }
}
