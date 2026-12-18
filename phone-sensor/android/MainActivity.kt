package com.example.phonesensor

// PHONE SENSOR v4 : turns the phone into the rover's position + 3D-point sensor.
//
// What is new in v2 (accuracy):
//   1. START ANCHOR   : positions are sent relative to an ARCore anchor dropped at the start point.
//                       ARCore keeps correcting anchors as it re-recognises places, so its loop
//                       corrections now reach us (v1 sent raw world positions and missed them).
//   2. HOME MARKER    : a printed image (res/drawable/home_marker.png) taped on a wall at home.
//                       First sighting = reference. Every later sighting snaps x, z and heading
//                       back so the marker lands on its reference spot. Drift resets to ~0.
//   3. 30 FPS CAMERA  : locks the most stable camera mode.
//   4. SCREEN COLOUR  : green = tracking, red = lost, blue = marker in view, grey = not streaming.
//
// v3 (plug and play): the Pi controls the app, nobody touches the phone.
//   The app listens for text commands on UDP port 5006:
//     "START [port]" : stream to whoever sent this (default port 5005). No IP typing needed.
//     "STOP"         : stop streaming.
//     "PING"         : no action.
//   Every command gets a reply: "PONG <streaming 0/1> <TRACKING|PAUSED|STOPPED> <poses sent> <marker fixes>"
//
// v4 (depth): ~4 times a second the app also sends a camera frame to UDP port 5008 (data port + 3):
//   'I' image : ts, camera pose in start frame (x,y,z,qx,qy,qz,qw), intrinsics (fx,fy,cx,cy), w, h,
//               n ARCore points in start frame (x,y,z,conf), JPEG bytes
//   The Pi (Mac for now) runs a depth model on it and scales it to metres with those points.
//   Also launchable by adb:  am start -n com.example.phonesensor/.MainActivity --es ip 192.168.42.10 --ez autostart true
//
// Packets (UDP, little-endian), port 5005:
//   'R' reset : ts                                           sent when a new start anchor is set
//   'P' pose  : ts, state, reason, x, y, z, qx, qy, qz, qw    ~30 Hz, in the corrected start frame
//   'C' cloud : ts, n, n x (x, y, z, conf)                   ~5 Hz, same frame
//   'M' marker: ts, drift_fixed_m, marker_x, marker_z        each time the marker corrects drift
// Frame: origin = start point, Y = up, at start the camera looked roughly along -Z.

import android.Manifest
import android.content.pm.PackageManager
import android.graphics.BitmapFactory
import android.graphics.ImageFormat
import android.graphics.Rect
import android.graphics.YuvImage
import android.opengl.GLES11Ext
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.content.Intent
import android.os.Bundle
import android.os.SystemClock
import android.view.WindowManager
import android.widget.Button
import android.widget.EditText
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import com.google.ar.core.Anchor
import com.google.ar.core.ArCoreApk
import com.google.ar.core.AugmentedImage
import com.google.ar.core.AugmentedImageDatabase
import com.google.ar.core.CameraConfig
import com.google.ar.core.CameraConfigFilter
import com.google.ar.core.Config
import com.google.ar.core.Pose
import com.google.ar.core.Session
import com.google.ar.core.TrackingFailureReason
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.CameraNotAvailableException
import com.google.ar.core.exceptions.NotYetAvailableException
import java.io.ByteArrayOutputStream
import java.util.concurrent.atomic.AtomicBoolean
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.InetSocketAddress
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.EnumSet
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicInteger
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

class MainActivity : AppCompatActivity(), GLSurfaceView.Renderer {

    companion object {
        const val MARKER_WIDTH_M = 0.19f      // measured width of YOUR print (it came out 19 cm). Change if you reprint.
        const val MARKER_MAX_DIST_M = 2.5f    // ignore far sightings (noisy)
    }

    private lateinit var glView: GLSurfaceView
    private lateinit var statusView: TextView
    private lateinit var ipField: EditText
    private lateinit var startButton: Button

    private var session: Session? = null
    private var installRequested = false
    private var cameraTex = 0
    private var viewW = 0
    private var viewH = 0
    @Volatile private var geometryChanged = false
    private var cameraInfo = "camera: default"
    private var markerInfo = "marker: not loaded"

    // networking (UDP, background thread)
    private val cmdPort = 5006                      // Pi -> phone commands
    @Volatile private var dataPort = 5005           // phone -> Pi data
    private val sender = Executors.newSingleThreadExecutor()
    private val pending = AtomicInteger(0)
    @Volatile private var socket: DatagramSocket? = null
    @Volatile private var target: InetAddress? = null
    @Volatile private var streaming = false
    @Volatile private var resetRequested = false

    // accuracy state (GL thread only)
    private var anchor: Anchor? = null
    private var lastAnchorPose: Pose? = null
    private var corr: Pose = Pose.IDENTITY          // marker correction, applied on top of the anchor frame
    private var markerRef: FloatArray? = null       // x, z, yaw of the marker at first sighting (anchor frame)
    private var markerFixes = 0
    private var lastDriftFixed = 0f
    private var markerVisibleUntilMs = 0L
    private val tmpIn = FloatArray(3)
    private val tmpOut = FloatArray(3)

    // camera frames for the depth model
    private val imgExecutor = Executors.newSingleThreadExecutor()
    private val imgBusy = AtomicBoolean(false)
    private var lastImgNs = 0L
    private var imagesSent = 0L
    private val imgPeriodNs = 250_000_000L          // 4 frames per second

    // depth model ON THE PHONE (v5): the Pi then only has to scale it with the 8x8 sensor
    private val depthExecutor = Executors.newSingleThreadExecutor()
    private val depthBusy = AtomicBoolean(false)
    @Volatile private var phoneDepth: PhoneDepth? = null
    @Volatile private var depthOn = true                // Pi can send "DEPTH 0" / "DEPTH 1"
    @Volatile private var depthMs = 0f
    @Volatile private var depthSent = 0L
    @Volatile private var depthInfo = "phone depth: loading model..."

    // stats
    private var lastCloudNs = 0L
    private var posesSent = 0L
    private var cloudsSent = 0L
    private var lastUiMs = 0L
    @Volatile private var lastState = TrackingState.STOPPED

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)

        glView = findViewById(R.id.glView)
        statusView = findViewById(R.id.status)
        ipField = findViewById(R.id.ipField)
        startButton = findViewById(R.id.startButton)

        prefs = getSharedPreferences("sensor", MODE_PRIVATE)
        ipField.setText(prefs.getString("ip", "192.168.1.102"))
        startCommandListener()
        depthExecutor.execute {                        // load the depth model in the background
            depthInfo = try {
                val pd = PhoneDepth(this, "depth.onnx", 168)
                phoneDepth = pd
                "phone depth: ${pd.info}"
            } catch (e: Throwable) {
                "phone depth: OFF (no assets/depth.onnx? ${e.javaClass.simpleName}) -> Pi runs the model"
            }
        }

        glView.preserveEGLContextOnPause = true
        glView.setEGLContextClientVersion(2)
        glView.setEGLConfigChooser(8, 8, 8, 8, 16, 0)
        glView.setRenderer(this)
        glView.renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY

        startButton.setOnClickListener {
            if (streaming) stopStreaming() else startFromIp(ipField.text.toString().trim())
        }
        handleIntent(intent)
    }

    private lateinit var prefs: android.content.SharedPreferences

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        handleIntent(intent)
    }

    /** adb launch with --es ip X --ez autostart true starts streaming without touching the screen. */
    private fun handleIntent(i: Intent?) {
        val ip = i?.getStringExtra("ip") ?: return
        ipField.setText(ip)
        if (i.getBooleanExtra("autostart", false)) startFromIp(ip)
    }

    private fun startFromIp(ip: String) {
        prefs.edit().putString("ip", ip).apply()
        sender.execute {
            try {
                startStreaming(InetAddress.getByName(ip), 5005)
            } catch (e: Exception) {
                runOnUiThread { Toast.makeText(this, "Bad IP: $ip", Toast.LENGTH_LONG).show() }
            }
        }
    }

    private fun startStreaming(addr: InetAddress, port: Int) {
        if (socket == null) socket = DatagramSocket()   // only if the command socket failed
        target = addr
        dataPort = port
        resetRequested = true                           // new run = new start point
        streaming = true
        runOnUiThread {
            startButton.text = "STOP"
            ipField.setText(addr.hostAddress)
        }
    }

    private fun stopStreaming() {
        streaming = false
        runOnUiThread { startButton.text = "START" }
    }

    /** UDP port 5006: START / STOP / PING from the Pi. The same socket sends all data. */
    private fun startCommandListener() {
        Thread {
            try {
                val sock = DatagramSocket(null)
                sock.reuseAddress = true
                sock.bind(InetSocketAddress(cmdPort))
                socket = sock
                val buf = ByteArray(256)
                while (!sock.isClosed) {
                    val pk = DatagramPacket(buf, buf.size)
                    sock.receive(pk)
                    val parts = String(pk.data, 0, pk.length).trim().split(" ")
                    when (parts[0].uppercase()) {
                        "START" -> startStreaming(pk.address, parts.getOrNull(1)?.toIntOrNull() ?: 5005)
                        "STOP" -> stopStreaming()
                        "DEPTH" -> depthOn = parts.getOrNull(1) != "0"
                    }
                    val reply = "PONG ${if (streaming) 1 else 0} ${lastState.name} $posesSent $markerFixes"
                    val out = reply.toByteArray()
                    sock.send(DatagramPacket(out, out.size, pk.address, pk.port))
                }
            } catch (_: Exception) {
            }
        }.apply { isDaemon = true; start() }
    }

    override fun onResume() {
        super.onResume()
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA)
            != PackageManager.PERMISSION_GRANTED
        ) {
            ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.CAMERA), 1)
            return
        }
        if (session == null) {
            try {
                if (ArCoreApk.getInstance().requestInstall(this, !installRequested) ==
                    ArCoreApk.InstallStatus.INSTALL_REQUESTED
                ) {
                    installRequested = true
                    return
                }
                val s = Session(this)
                pickCamera(s)
                val cfg = Config(s)
                cfg.updateMode = Config.UpdateMode.LATEST_CAMERA_IMAGE
                cfg.focusMode = Config.FocusMode.AUTO             // AUTO: needed to detect the marker up close
                cfg.planeFindingMode = Config.PlaneFindingMode.DISABLED
                cfg.lightEstimationMode = Config.LightEstimationMode.DISABLED
                loadMarker(s, cfg)
                s.configure(cfg)
                session = s
            } catch (e: Exception) {
                statusView.text = "ARCore error: ${e.javaClass.simpleName}\n${e.message}"
                return
            }
        }
        try {
            session?.resume()
        } catch (e: CameraNotAvailableException) {
            statusView.text = "Camera not available. Close other camera apps."
            session = null
            return
        }
        glView.onResume()
    }

    /** Lock a 30 fps mode that does not use the depth sensor: most stable tracking. */
    private fun pickCamera(s: Session) {
        try {
            val f = CameraConfigFilter(s)
            f.targetFps = EnumSet.of(CameraConfig.TargetFps.TARGET_FPS_30)
            f.depthSensorUsage = EnumSet.of(CameraConfig.DepthSensorUsage.DO_NOT_USE)
            val list = s.getSupportedCameraConfigs(f)
            if (list.isNotEmpty()) {
                s.cameraConfig = list[0]
                val sz = list[0].imageSize
                cameraInfo = "camera: 30fps ${sz.width}x${sz.height}"
            } else {
                cameraInfo = "camera: default (no 30fps mode)"
            }
        } catch (e: Exception) {
            cameraInfo = "camera: default (${e.javaClass.simpleName})"
        }
    }

    /** Load res/drawable/home_marker.png as an ARCore Augmented Image. */
    private fun loadMarker(s: Session, cfg: Config) {
        try {
            val opts = BitmapFactory.Options().apply { inScaled = false }   // keep original pixels
            val bmp = BitmapFactory.decodeResource(resources, R.drawable.home_marker, opts)
            val db = AugmentedImageDatabase(s)
            db.addImage("home", bmp, MARKER_WIDTH_M)
            cfg.augmentedImageDatabase = db
            markerInfo = "marker: loaded, not seen yet"
        } catch (e: Exception) {
            markerInfo = "marker: FAILED ${e.javaClass.simpleName}"
        }
    }

    override fun onPause() {
        super.onPause()
        glView.onPause()
        session?.pause()
    }

    override fun onDestroy() {
        super.onDestroy()
        session?.close()
        session = null
        sender.shutdownNow()
        imgExecutor.shutdownNow()
        socket?.close()
    }

    override fun onRequestPermissionsResult(code: Int, perms: Array<out String>, results: IntArray) {
        super.onRequestPermissionsResult(code, perms, results)
        if (results.isEmpty() || results[0] != PackageManager.PERMISSION_GRANTED) {
            Toast.makeText(this, "Camera permission is required", Toast.LENGTH_LONG).show()
            finish()
        }
    }

    // ------------------------------------------------------------------ GL thread
    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0.15f, 0.15f, 0.15f, 1f)
        val tex = IntArray(1)
        GLES20.glGenTextures(1, tex, 0)
        cameraTex = tex[0]
        val t = GLES11Ext.GL_TEXTURE_EXTERNAL_OES
        GLES20.glBindTexture(t, cameraTex)
        GLES20.glTexParameteri(t, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE)
        GLES20.glTexParameteri(t, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE)
        GLES20.glTexParameteri(t, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR)
        GLES20.glTexParameteri(t, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR)
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        viewW = width
        viewH = height
        geometryChanged = true
        GLES20.glViewport(0, 0, width, height)
    }

    /** Full-screen colour so you can see tracking state while walking. */
    private fun setScreenColour() {
        val now = System.currentTimeMillis()
        when {
            !streaming -> GLES20.glClearColor(0.15f, 0.15f, 0.15f, 1f)
            now < markerVisibleUntilMs -> GLES20.glClearColor(0.1f, 0.3f, 0.9f, 1f)
            lastState == TrackingState.TRACKING -> GLES20.glClearColor(0.05f, 0.6f, 0.15f, 1f)
            else -> GLES20.glClearColor(0.8f, 0.05f, 0.05f, 1f)
        }
    }

    @Suppress("DEPRECATION")
    override fun onDrawFrame(gl: GL10?) {
        setScreenColour()
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
        val s = session ?: return
        if (geometryChanged) {
            s.setDisplayGeometry(windowManager.defaultDisplay.rotation, viewW, viewH)
            geometryChanged = false
        }
        s.setCameraTextureName(cameraTex)

        val frame = try { s.update() } catch (e: Exception) { return }
        val cam = frame.camera
        val ts = frame.timestamp
        val state = cam.trackingState
        val reason = cam.trackingFailureReason
        val rawPose = cam.pose
        lastState = state

        if (resetRequested) {
            resetRequested = false
            anchor?.detach()
            anchor = null
            lastAnchorPose = null
            corr = Pose.IDENTITY
            markerRef = null
            markerFixes = 0
            lastDriftFixed = 0f
        }

        // 1. start anchor: dropped at the first tracked frame after START (position only, keeps world axes)
        if (streaming && anchor == null && state == TrackingState.TRACKING) {
            anchor = s.createAnchor(Pose.makeTranslation(rawPose.tx(), rawPose.ty(), rawPose.tz()))
            sendReset(ts)
        }
        val a = anchor
        if (a != null && a.trackingState == TrackingState.TRACKING) lastAnchorPose = a.pose
        val anchorPose = lastAnchorPose

        // world -> start frame (anchor), then marker correction on top
        val toStart: Pose? = anchorPose?.let { corr.compose(it.inverse()) }

        // 2. home marker
        if (anchorPose != null && state == TrackingState.TRACKING) {
            for (img in frame.getUpdatedTrackables(AugmentedImage::class.java)) {
                if (img.trackingState != TrackingState.TRACKING ||
                    img.trackingMethod != AugmentedImage.TrackingMethod.FULL_TRACKING
                ) continue
                val c = img.centerPose
                val dist = hypot(hypot(c.tx() - rawPose.tx(), c.ty() - rawPose.ty()), c.tz() - rawPose.tz())
                if (dist > MARKER_MAX_DIST_M) continue
                markerVisibleUntilMs = System.currentTimeMillis() + 300
                handleMarker(ts, anchorPose.inverse().compose(c))
            }
        }

        if (streaming) {
            val outPose = if (toStart != null) toStart.compose(rawPose) else rawPose
            sendPose(ts, if (toStart == null) TrackingState.PAUSED else state, reason, outPose)
            if (toStart != null && state == TrackingState.TRACKING && ts - lastCloudNs > 200_000_000L) {
                lastCloudNs = ts
                sendCloud(frame, ts, toStart)
            }
            if (toStart != null && state == TrackingState.TRACKING && ts - lastImgNs > imgPeriodNs &&
                !imgBusy.get()
            ) {
                lastImgNs = ts
                sendImage(frame, ts, toStart)
            } else if (toStart != null && state == TrackingState.TRACKING && depthOn &&
                phoneDepth != null && !depthBusy.get()
            ) {
                sendDepth(frame, ts, toStart)              // as fast as the phone can run the model
            }
        }

        val now = System.currentTimeMillis()
        if (now - lastUiMs > 250) {
            lastUiMs = now
            val p = if (toStart != null) toStart.compose(rawPose) else rawPose
            val mk = if (markerFixes > 0)
                String.format("marker: %d fixes, last drift fixed %.2f m", markerFixes, lastDriftFixed)
            else if (markerRef != null) "marker: home set" else markerInfo
            val txt = String.format(
                "%s %s\nx=%.2f  z=%.2f m   from start %.2f m\n%s\n%s\nposes %d · clouds %d · images %d · %s\nremote control: UDP %d\n%s",
                state.name, if (state == TrackingState.TRACKING) "" else "(${reason.name})",
                p.tx(), p.tz(), hypot(p.tx(), p.tz()), mk, cameraInfo, posesSent, cloudsSent, imagesSent,
                if (streaming) "STREAMING to ${target?.hostAddress}" else "not streaming", cmdPort,
                if (phoneDepth != null && depthMs > 0f)
                    String.format("%s · %.1f fps · sent %d", depthInfo, 1000f / depthMs, depthSent)
                else depthInfo
            )
            runOnUiThread { statusView.text = txt }
        }
    }

    /**
     * m = marker pose in the anchor frame (no correction yet).
     * First sighting: remember it as the home reference.
     * Later sightings: build a flat (x, z, heading) correction that puts the marker back on the reference.
     */
    private fun handleMarker(ts: Long, m: Pose) {
        val n = m.yAxis                                 // image normal (points out of the wall)
        val yaw = atan2(n[0], n[2])
        val ref = markerRef
        if (ref == null) {
            markerRef = floatArrayOf(m.tx(), m.tz(), yaw)
            corr = Pose.IDENTITY
            sendMarker(ts, 0f, m.tx(), m.tz())
            return
        }
        // how far the marker had drifted under the old correction
        val old = corr.compose(m)
        val drift = hypot(old.tx() - ref[0], old.tz() - ref[1])

        var d = ref[2] - yaw
        while (d > Math.PI) d -= (2 * Math.PI).toFloat()
        while (d < -Math.PI) d += (2 * Math.PI).toFloat()
        val cs = cos(d)
        val sn = sin(d)
        val rx = m.tx() * cs + m.tz() * sn              // rotate the marker position by d about Y
        val rz = -m.tx() * sn + m.tz() * cs
        corr = Pose(
            floatArrayOf(ref[0] - rx, 0f, ref[1] - rz),
            floatArrayOf(0f, sin(d / 2), 0f, cos(d / 2))
        )
        if (drift > 0.02f) {                            // count real fixes, not frame-to-frame jitter
            markerFixes++
            lastDriftFixed = drift
            sendMarker(ts, drift, ref[0], ref[1])
        }
    }

    /**
     * Copies the camera image (YUV) on the GL thread, then JPEG-encodes and sends it on a background
     * thread. Packs the camera pose, intrinsics and this frame's ARCore points so the receiver can
     * scale the depth model's output to metres.
     */
    private fun sendImage(frame: com.google.ar.core.Frame, ts: Long, toStart: Pose) {
        val cam = frame.camera
        val camPose = toStart.compose(cam.pose)         // physical camera, image-aligned axes
        val intr = cam.imageIntrinsics
        val f = intr.focalLength
        val c = intr.principalPoint
        val grabbed: Triple<ByteArray, Int, Int> = try {
            frame.acquireCameraImage().use { img -> Triple(yuvToNv21(img), img.width, img.height) }
        } catch (e: NotYetAvailableException) {
            return
        } catch (e: Exception) {
            return
        }
        val (nv21, w, h) = grabbed
        // this frame's points, in the start frame
        val pts = ArrayList<Float>()
        try {
            frame.acquirePointCloud().use { pc ->
                val buf = pc.points
                val base = buf.position()
                val n = minOf(buf.remaining() / 4, 400)
                for (i in 0 until n) {
                    val o = base + i * 4
                    tmpIn[0] = buf.get(o); tmpIn[1] = buf.get(o + 1); tmpIn[2] = buf.get(o + 2)
                    toStart.transformPoint(tmpIn, 0, tmpOut, 0)
                    pts.add(tmpOut[0]); pts.add(tmpOut[1]); pts.add(tmpOut[2]); pts.add(buf.get(o + 3))
                }
            }
        } catch (_: Exception) {
        }
        imgBusy.set(true)
        imgExecutor.execute {
            try {
                var q = 60
                var jpeg: ByteArray
                do {
                    val bos = ByteArrayOutputStream()
                    YuvImage(nv21, ImageFormat.NV21, w, h, null).compressToJpeg(Rect(0, 0, w, h), q, bos)
                    jpeg = bos.toByteArray()
                    q -= 15
                } while (jpeg.size + pts.size * 4 > 60000 && q > 10)
                val n = pts.size / 4
                val bb = ByteBuffer.allocate(1 + 8 + 7 * 4 + 4 * 4 + 2 + 2 + 2 + n * 16 + 4 + jpeg.size)
                    .order(ByteOrder.LITTLE_ENDIAN)
                bb.put('I'.code.toByte()).putLong(ts)
                bb.putFloat(camPose.tx()).putFloat(camPose.ty()).putFloat(camPose.tz())
                bb.putFloat(camPose.qx()).putFloat(camPose.qy()).putFloat(camPose.qz()).putFloat(camPose.qw())
                bb.putFloat(f[0]).putFloat(f[1]).putFloat(c[0]).putFloat(c[1])
                bb.putShort(w.toShort()).putShort(h.toShort()).putShort(n.toShort())
                for (v in pts) bb.putFloat(v)
                bb.putInt(jpeg.size).put(jpeg)
                val dst = target
                if (dst != null && bb.position() < 65000) {
                    val data = bb.array()
                    socket?.send(DatagramPacket(data, data.size, dst, dataPort + 3))
                    imagesSent++
                }
            } catch (_: Exception) {
            } finally {
                imgBusy.set(false)
            }
        }
    }

    /**
     * Runs the depth model on this frame (background thread) and sends a 'J' packet to UDP 5008:
     * the same header as 'I' (ts, camera pose, intrinsics, w, h, points) then
     * dw, dh (uint16), lo, hi (float32), dw*dh uint16 depth values (value = lo + q * (hi - lo) / 65535).
     */
    private fun sendDepth(frame: com.google.ar.core.Frame, ts: Long, toStart: Pose) {
        val pd = phoneDepth ?: return
        val cam = frame.camera
        val camPose = toStart.compose(cam.pose)
        val intr = cam.imageIntrinsics
        val f = intr.focalLength
        val c = intr.principalPoint
        val grabbed: Triple<ByteArray, Int, Int> = try {
            frame.acquireCameraImage().use { img -> Triple(yuvToNv21(img), img.width, img.height) }
        } catch (e: Exception) {
            return
        }
        val (nv21, w, h) = grabbed
        val pts = ArrayList<Float>()
        try {
            frame.acquirePointCloud().use { pc ->
                val buf = pc.points
                val base = buf.position()
                val n = minOf(buf.remaining() / 4, 200)
                for (i in 0 until n) {
                    val o = base + i * 4
                    tmpIn[0] = buf.get(o); tmpIn[1] = buf.get(o + 1); tmpIn[2] = buf.get(o + 2)
                    toStart.transformPoint(tmpIn, 0, tmpOut, 0)
                    pts.add(tmpOut[0]); pts.add(tmpOut[1]); pts.add(tmpOut[2]); pts.add(buf.get(o + 3))
                }
            }
        } catch (_: Exception) {
        }
        depthBusy.set(true)
        depthExecutor.execute {
            try {
                val t0 = SystemClock.elapsedRealtime()
                val (d, dw, dh) = pd.run(nv21, w, h)
                val ms = (SystemClock.elapsedRealtime() - t0).toFloat()
                depthMs = if (depthMs == 0f) ms else 0.8f * depthMs + 0.2f * ms
                var lo = Float.MAX_VALUE
                var hi = -Float.MAX_VALUE
                for (v in d) { if (v < lo) lo = v; if (v > hi) hi = v }
                if (hi <= lo) hi = lo + 1e-6f
                val n = pts.size / 4
                val bb = ByteBuffer.allocate(1 + 8 + 7 * 4 + 4 * 4 + 2 + 2 + 2 + n * 16 + 4 + 8 + dw * dh * 2)
                    .order(ByteOrder.LITTLE_ENDIAN)
                bb.put('J'.code.toByte()).putLong(ts)
                bb.putFloat(camPose.tx()).putFloat(camPose.ty()).putFloat(camPose.tz())
                bb.putFloat(camPose.qx()).putFloat(camPose.qy()).putFloat(camPose.qz()).putFloat(camPose.qw())
                bb.putFloat(f[0]).putFloat(f[1]).putFloat(c[0]).putFloat(c[1])
                bb.putShort(w.toShort()).putShort(h.toShort()).putShort(n.toShort())
                for (v in pts) bb.putFloat(v)
                bb.putShort(dw.toShort()).putShort(dh.toShort()).putFloat(lo).putFloat(hi)
                val sc = 65535f / (hi - lo)
                for (v in d) bb.putShort(((v - lo) * sc).toInt().coerceIn(0, 65535).toShort())
                val dst = target
                if (dst != null && bb.position() <= 65000) {
                    val data = bb.array()
                    socket?.send(DatagramPacket(data, data.size, dst, dataPort + 3))
                    depthSent++
                }
            } catch (e: Throwable) {
                depthInfo = "phone depth error: ${e.javaClass.simpleName} ${e.message ?: ""}"
            } finally {
                depthBusy.set(false)
            }
        }
    }

    /** YUV_420_888 (any strides) -> NV21 byte array. */
    private fun yuvToNv21(img: android.media.Image): ByteArray {
        val w = img.width
        val h = img.height
        val out = ByteArray(w * h * 3 / 2)
        val yP = img.planes[0]
        val yBuf = yP.buffer
        var pos = 0
        for (row in 0 until h) {
            val start = row * yP.rowStride
            if (yP.pixelStride == 1) {
                yBuf.position(start)
                yBuf.get(out, pos, w)
                pos += w
            } else {
                for (col in 0 until w) out[pos++] = yBuf.get(start + col * yP.pixelStride)
            }
        }
        val uP = img.planes[1]
        val vP = img.planes[2]
        val uBuf = uP.buffer
        val vBuf = vP.buffer
        for (row in 0 until h / 2) {
            for (col in 0 until w / 2) {
                out[pos++] = vBuf.get(row * vP.rowStride + col * vP.pixelStride)
                out[pos++] = uBuf.get(row * uP.rowStride + col * uP.pixelStride)
            }
        }
        return out
    }

    private fun sendReset(ts: Long) {
        val bb = ByteBuffer.allocate(9).order(ByteOrder.LITTLE_ENDIAN)
        bb.put('R'.code.toByte()).putLong(ts)
        send(bb.array())
    }

    private fun sendMarker(ts: Long, drift: Float, x: Float, z: Float) {
        val bb = ByteBuffer.allocate(21).order(ByteOrder.LITTLE_ENDIAN)
        bb.put('M'.code.toByte()).putLong(ts).putFloat(drift).putFloat(x).putFloat(z)
        send(bb.array())
    }

    private fun sendCloud(frame: com.google.ar.core.Frame, ts: Long, toStart: Pose) {
        frame.acquirePointCloud().use { pc ->
            val buf = pc.points
            val base = buf.position()
            val n = minOf(buf.remaining() / 4, 1500)
            val bb = ByteBuffer.allocate(1 + 8 + 4 + n * 16).order(ByteOrder.LITTLE_ENDIAN)
            bb.put('C'.code.toByte()).putLong(ts).putInt(n)
            for (i in 0 until n) {
                val o = base + i * 4
                tmpIn[0] = buf.get(o); tmpIn[1] = buf.get(o + 1); tmpIn[2] = buf.get(o + 2)
                toStart.transformPoint(tmpIn, 0, tmpOut, 0)
                bb.putFloat(tmpOut[0]).putFloat(tmpOut[1]).putFloat(tmpOut[2]).putFloat(buf.get(o + 3))
            }
            send(bb.array())
            cloudsSent++
        }
    }

    private fun sendPose(ts: Long, state: TrackingState, reason: TrackingFailureReason, p: Pose) {
        val stateCode: Byte = when (state) {
            TrackingState.TRACKING -> 0
            TrackingState.PAUSED -> 1
            else -> 2
        }
        val reasonCode: Byte = when (reason) {
            TrackingFailureReason.NONE -> 0
            TrackingFailureReason.BAD_STATE -> 1
            TrackingFailureReason.INSUFFICIENT_LIGHT -> 2
            TrackingFailureReason.EXCESSIVE_MOTION -> 3
            TrackingFailureReason.INSUFFICIENT_FEATURES -> 4
            TrackingFailureReason.CAMERA_UNAVAILABLE -> 5
            else -> 9
        }
        val bb = ByteBuffer.allocate(39).order(ByteOrder.LITTLE_ENDIAN)
        bb.put('P'.code.toByte()).putLong(ts).put(stateCode).put(reasonCode)
        bb.putFloat(p.tx()).putFloat(p.ty()).putFloat(p.tz())
        bb.putFloat(p.qx()).putFloat(p.qy()).putFloat(p.qz()).putFloat(p.qw())
        send(bb.array())
        posesSent++
    }

    private fun send(data: ByteArray) {
        val dst = target ?: return
        if (pending.get() > 40) return          // network slow: drop instead of building lag
        pending.incrementAndGet()
        sender.execute {
            try {
                socket?.send(DatagramPacket(data, data.size, dst, dataPort))
            } catch (_: Exception) {
            } finally {
                pending.decrementAndGet()
            }
        }
    }
}
