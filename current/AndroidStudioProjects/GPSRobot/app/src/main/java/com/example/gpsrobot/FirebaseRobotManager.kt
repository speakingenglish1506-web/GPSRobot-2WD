package com.example.gpsrobot

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import com.google.firebase.auth.FirebaseAuth
import com.google.firebase.database.DataSnapshot
import com.google.firebase.database.DatabaseError
import com.google.firebase.database.DatabaseReference
import com.google.firebase.database.FirebaseDatabase
import com.google.firebase.database.ValueEventListener
import org.maplibre.android.geometry.LatLng

data class SensorPreview(val position: LatLng?, val bearing: Double?, val raw: LatLng?,
                         val gpsStatus: String, val imuStatus: String, val gyro: Double?,
                         val enu: Double?, val warning: Boolean, val hold: Boolean,
                         val safetyMode: String? = null, val fallbackEvent: String? = null,
                         val fallbackCause: String? = null) // GPS_FALLBACK_V1

object FirebaseRobotManager {
    var preview by mutableStateOf<SensorPreview?>(null)
        private set
    private var previewRef: DatabaseReference? = null
    private var previewListener: ValueEventListener? = null
    private var previewSnapshot: DataSnapshot? = null

    fun refreshPreview() {
        val s = previewSnapshot
        val age = s?.child("updated_at")?.getValue(Long::class.java)?.let { System.currentTimeMillis() - it }
        if (s == null || age == null || age !in -2000L..5000L || s.child("active").getValue(Boolean::class.java) != true) {
            preview = null
            return
        }
        fun number(node: DataSnapshot, key: String): Double? = node.child(key).getValue(Double::class.java)?.takeIf { it.isFinite() }
        fun point(node: DataSnapshot): LatLng? {
            val lat = number(node, "lat") ?: return null
            val lon = number(node, "lon") ?: return null
            return if (lat in -90.0..90.0 && lon in -180.0..180.0) LatLng(lat, lon) else null
        }
        val gps = s.child("gps")
        val imu = s.child("imu")
        val valid = gps.child("valid").getValue(Boolean::class.java) == true
        val ready = imu.child("ready").getValue(Boolean::class.java) == true
        val warning = imu.child("warning").getValue(Boolean::class.java) == true
        val h = if (ready) number(imu, "bearing_deg")?.takeIf { it >= 0 && it < 360 } else null
        val raw = if (valid) point(gps.child("raw")) else null
        val relative = if (valid) point(gps.child("relative")) else null
        val mode = s.child("mode_safety")
        val safePreview = mode.child("preview_only").getValue(Boolean::class.java) == true && mode.child("motor_enabled").getValue(Boolean::class.java) == false
        val effectiveMode = if (safePreview) mode.child("mode").getValue(String::class.java) else null
        val lostEvent = if (effectiveMode == "MANUAL" && mode.child("fallback_latched").getValue(Boolean::class.java) == true) mode.child("fallback_event").getValue(String::class.java)?.takeIf { it.isNotBlank() } else null
        preview = SensorPreview(relative ?: raw, h, raw,
            if (relative != null) "V4 tương đối (không phải RTK)" else if (raw != null) "GPS thô · chờ V4" else "GPS mất / chưa có fix",
            if (h == null) "Chưa có hướng IMU" else if (warning) "Cảnh báo nhiễu / chênh Yaw–Gyro" else "Hướng ước lượng · chưa xác minh Bắc địa lý",
            if (ready) number(imu, "gz_deg_s") else null, if (ready) number(imu, "enu_rad") else null, warning,
            imu.child("hold").getValue(Boolean::class.java) == true, effectiveMode, lostEvent, if (lostEvent != null) mode.child("fallback_cause").getValue(String::class.java) else null)
    }

    private fun listenPreview() {
        val ref = database.getReference("robot/sensor_preview_v3")
        val listener = object : ValueEventListener {
            override fun onDataChange(snapshot: DataSnapshot) { previewSnapshot = snapshot; refreshPreview() }
            override fun onCancelled(error: DatabaseError) { previewSnapshot = null; preview = null }
        }
        previewRef = ref
        previewListener = listener
        ref.addValueEventListener(listener)
    }


    private val auth = FirebaseAuth.getInstance()

    private val database = FirebaseDatabase.getInstance(
        "https://gpsrobot-bccf2-default-rtdb.asia-southeast1.firebasedatabase.app"
    )

    var connectionStatus by mutableStateOf("CHƯA ĐĂNG NHẬP")
        private set

    var navigationStatus by mutableStateOf("UNKNOWN")
        private set

    var robotPosition by mutableStateOf<LatLng?>(null)
        private set

    var gpsValid by mutableStateOf(false)
        private set

    private var telemetryRef: DatabaseReference? = null
    private var telemetryListener: ValueEventListener? = null

    fun signIn(
        email: String,
        password: String,
        onResult: (Boolean, String) -> Unit
    ) {
        if (email.isBlank() || password.isBlank()) {
            onResult(false, "Chưa nhập email hoặc mật khẩu")
            return
        }

        connectionStatus = "ĐANG ĐĂNG NHẬP"

        auth.signInWithEmailAndPassword(email.trim(), password)
            .addOnSuccessListener {
                connectionStatus = "ĐÃ ĐĂNG NHẬP"
                listenTelemetry()
                onResult(true, "Đăng nhập Firebase thành công")
            }
            .addOnFailureListener { error ->
                connectionStatus = "LỖI ĐĂNG NHẬP"
                onResult(
                    false,
                    error.localizedMessage ?: "Không thể đăng nhập Firebase"
                )
            }
    }

    fun restoreSession() {
        if (auth.currentUser != null) {
            connectionStatus = "ĐÃ ĐĂNG NHẬP"
            listenTelemetry()
        }
    }

    private fun listenTelemetry() {
        stopListening()

        val ref = database.getReference("robot/telemetry")

        val listener = object : ValueEventListener {
            override fun onDataChange(snapshot: DataSnapshot) {
                navigationStatus =
                    snapshot.child("navigation_status")
                        .getValue(String::class.java) ?: "UNKNOWN"

                gpsValid =
                    snapshot.child("gps_valid")
                        .getValue(Boolean::class.java) ?: false

                val position = snapshot.child("position")

                val latitude =
                    position.child("latitude").getValue(Double::class.java)

                val longitude =
                    position.child("longitude").getValue(Double::class.java)

                robotPosition =
                    if (
                        gpsValid &&
                        latitude != null &&
                        longitude != null &&
                        latitude.isFinite() &&
                        longitude.isFinite() &&
                        latitude in -90.0..90.0 &&
                        longitude in -180.0..180.0
                    ) {
                        LatLng(latitude, longitude)
                    } else {
                        null
                    }
            }

            override fun onCancelled(error: DatabaseError) {
                connectionStatus = "LỖI ĐỌC FIREBASE: ${error.message}"
            }
        }

        telemetryRef = ref
        telemetryListener = listener
        ref.addValueEventListener(listener)
        listenPreview()
    }

    private fun stopListening() {
        previewListener?.let { previewRef?.removeEventListener(it) }
        previewListener = null
        previewRef = null
        previewSnapshot = null
        preview = null
        val ref = telemetryRef
        val listener = telemetryListener
        if (ref != null && listener != null) {
            ref.removeEventListener(listener)
        }
        telemetryRef = null
        telemetryListener = null
    }

    fun signOut() {
        stopListening()
        auth.signOut()
        robotPosition = null
        navigationStatus = "UNKNOWN"
        gpsValid = false
        connectionStatus = "CHƯA ĐĂNG NHẬP"
    }
}
