package com.example.phonesensor

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import android.content.Context
import java.nio.FloatBuffer

/**
 * Depth Anything V2 (ONNX) running on the phone itself, so the Raspberry Pi doesn't have to.
 * Same preparation as depth_node.py on the Pi: RGB, ImageNet mean/std, size a multiple of 14.
 * Output: relative inverse depth (bigger = closer). The Pi turns it into metres with the 8x8 sensor.
 *
 * The model file goes in app/src/main/assets/depth.onnx
 * (copy depth/models/depth_anything_v2_small_int8.onnx there and rename it).
 */
class PhoneDepth(ctx: Context, asset: String, private val longSide: Int) : AutoCloseable {
    private val env: OrtEnvironment = OrtEnvironment.getEnvironment()
    private val session: OrtSession
    private val inputName: String
    val info: String

    init {
        val bytes = ctx.assets.open(asset).use { it.readBytes() }
        // XNNPACK first (faster when every layer is supported); this model's Resize layer is not,
        // so if the session fails to load, fall back to the normal CPU engine.
        var ep = "xnnpack"
        val s: OrtSession = try {
            val o = OrtSession.SessionOptions()
            o.setIntraOpNumThreads(1)                   // XNNPACK has its own thread pool
            o.setOptimizationLevel(OrtSession.SessionOptions.OptLevel.ALL_OPT)
            o.addXnnpack(mapOf("intra_op_num_threads" to "4"))
            env.createSession(bytes, o)
        } catch (_: Throwable) {
            ep = "cpu"
            val o = OrtSession.SessionOptions()
            o.setIntraOpNumThreads(4)
            o.setOptimizationLevel(OrtSession.SessionOptions.OptLevel.ALL_OPT)
            env.createSession(bytes, o)
        }
        session = s
        inputName = session.inputNames.first()
        info = "$asset $longSide px ($ep)"
    }

    /** Model input size (width, height) for a w x h camera image: multiples of 14, long side = longSide. */
    fun sizeFor(w: Int, h: Int): Pair<Int, Int> {
        val ww: Double
        val hh: Double
        if (w >= h) {
            ww = longSide.toDouble(); hh = h * longSide.toDouble() / w
        } else {
            hh = longSide.toDouble(); ww = w * longSide.toDouble() / h
        }
        return Pair(maxOf(14, Math.round(ww / 14).toInt() * 14), maxOf(14, Math.round(hh / 14).toInt() * 14))
    }

    /** NV21 camera image (w x h) -> depth map (dw x dh, row by row). */
    fun run(nv21: ByteArray, w: Int, h: Int): Triple<FloatArray, Int, Int> {
        val (dw, dh) = sizeFor(w, h)
        val n = dw * dh
        val input = FloatArray(3 * n)
        val m0 = 0.485f; val m1 = 0.456f; val m2 = 0.406f
        val s0 = 0.229f * 255f; val s1 = 0.224f * 255f; val s2 = 0.225f * 255f
        val uvBase = w * h
        // average a 2x2 block per output pixel (less shimmer than one sample)
        val stepX = w.toFloat() / dw
        val stepY = h.toFloat() / dh
        for (y in 0 until dh) {
            val sy = minOf(h - 2, (y * stepY + stepY * 0.5f).toInt())
            for (x in 0 until dw) {
                val sx = minOf(w - 2, (x * stepX + stepX * 0.5f).toInt())
                val yi = sy * w + sx
                val yy = ((nv21[yi].toInt() and 0xff) + (nv21[yi + 1].toInt() and 0xff) +
                        (nv21[yi + w].toInt() and 0xff) + (nv21[yi + w + 1].toInt() and 0xff)) * 0.25f
                val uvi = uvBase + (sy shr 1) * w + (sx and 1.inv())
                val v = (nv21[uvi].toInt() and 0xff) - 128f
                val u = (nv21[uvi + 1].toInt() and 0xff) - 128f
                val r = (yy + 1.402f * v).coerceIn(0f, 255f)
                val g = (yy - 0.344f * u - 0.714f * v).coerceIn(0f, 255f)
                val b = (yy + 1.772f * u).coerceIn(0f, 255f)
                val i = y * dw + x
                input[i] = (r - m0 * 255f) / s0
                input[n + i] = (g - m1 * 255f) / s1
                input[2 * n + i] = (b - m2 * 255f) / s2
            }
        }
        val shape = longArrayOf(1, 3, dh.toLong(), dw.toLong())
        OnnxTensor.createTensor(env, FloatBuffer.wrap(input), shape).use { t ->
            session.run(mapOf(inputName to t)).use { res ->
                val out = res[0] as OnnxTensor
                val fb = out.floatBuffer
                val arr = FloatArray(fb.remaining())
                fb.get(arr)
                return Triple(arr, dw, dh)
            }
        }
    }

    override fun close() {
        session.close()
    }
}
