package com.example.gpsrobot

import android.os.Handler
import android.os.Looper
import com.google.firebase.auth.FirebaseAuth
import com.google.firebase.database.*
import org.maplibre.android.geometry.LatLng
import java.util.UUID

object FirebaseCommandSender {

    private val database = FirebaseDatabase.getInstance(
        "https://gpsrobot-bccf2-default-rtdb.asia-southeast1.firebasedatabase.app"
    )

    private val commandRef = database.getReference("robot/command")
    private val resultRef = database.getReference("robot/ros_command_result")
    private val handler = Handler(Looper.getMainLooper())

    private fun sendCommand(
        action: String,
        waypoints: List<Double>? = null,
        onResult: (Boolean, String) -> Unit
    ) {
        if (FirebaseAuth.getInstance().currentUser == null) {
            onResult(false, "Chưa đăng nhập Firebase")
            return
        }

        val id = UUID.randomUUID().toString()

        val command = hashMapOf<String, Any>(
            "id" to id,
            "action" to action,
            "created_at" to ServerValue.TIMESTAMP
        )

        if (waypoints != null) {
            command["waypoints"] = waypoints
        }

        var finished = false

        lateinit var listener: ValueEventListener

        val timeout = Runnable {
            if (!finished) {
                finished = true
                resultRef.removeEventListener(listener)
                onResult(false, "Hết thời gian chờ ROS 2 xác nhận")
            }
        }

        fun complete(success: Boolean, message: String) {
            if (finished) return
            finished = true
            handler.removeCallbacks(timeout)
            resultRef.removeEventListener(listener)
            onResult(success, message)
        }

        listener = object : ValueEventListener {
            override fun onDataChange(snapshot: DataSnapshot) {
                val resultId = snapshot.child("id")
                    .getValue(String::class.java)

                if (resultId != id) return

                val outcome = snapshot.child("outcome")
                    .getValue(String::class.java) ?: "UNKNOWN"

                val valid = snapshot.child("validation")
                    .getValue(String::class.java) == "VALID"

                val executed = snapshot.child("executed")
                    .getValue(Boolean::class.java) == true

                val expectedOutcome = when (action) {
                    "WAYPOINTS" -> "ROUTE_PROCESSED_SIM"
                    "START" -> "RUNNING_CONFIRMED_SIM"
                    "STOP" -> "STOPPED_CONFIRMED"
                    else -> ""
                }

                complete(
                    valid && ((executed && outcome == expectedOutcome) ||
                         (action == "WAYPOINTS" && outcome == "BENCH_ROUTE_RECEIVED") ||
                         (action == "START" && outcome == "BENCH_DRY_START_ACCEPTED") ||
                         (action == "STOP" && outcome == "BENCH_DRY_STOPPED")),
                    outcome
                )
            }

            override fun onCancelled(error: DatabaseError) {
                complete(false, "Lỗi đọc phản hồi: ${error.message}")
            }
        }

        resultRef.addValueEventListener(listener)
        handler.postDelayed(timeout, 12000L)

        commandRef.setValue(command)
            .addOnFailureListener { error ->
                complete(
                    false,
                    "Không gửi được Firebase: ${error.localizedMessage}"
                )
            }
    }

    fun sendWaypoints(
        points: List<LatLng>,
        onResult: (Boolean, String) -> Unit
    ) {
        if (points.size !in 2..1000) {
            onResult(false, "Tuyến phải có từ 2 đến 1000 điểm")
            return
        }

        val data = ArrayList<Double>()

        for (point in points) {
            val lat = point.latitude
            val lon = point.longitude

            if (!lat.isFinite() || !lon.isFinite() ||
                lat !in -90.0..90.0 ||
                lon !in -180.0..180.0
            ) {
                onResult(false, "Tuyến chứa tọa độ không hợp lệ")
                return
            }

            data.add(lat)
            data.add(lon)
        }

        sendCommand("WAYPOINTS", data, onResult)
    }

    fun sendStart(onResult: (Boolean, String) -> Unit) {
        sendCommand("START", onResult = onResult)
    }

    fun sendStop(onResult: (Boolean, String) -> Unit) {
        sendCommand("STOP", onResult = onResult)
    }
}
