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

object FirebaseRobotManager {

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
    }

    private fun stopListening() {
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
