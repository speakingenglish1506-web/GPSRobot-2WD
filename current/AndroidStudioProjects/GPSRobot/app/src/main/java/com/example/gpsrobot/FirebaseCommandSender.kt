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

    // LIVE_PREVIEW_ACK_V5: distinct actions, never sends the old START command.
    fun sendAutoPreview(action: String, routeId: String, onResult: (Boolean, String) -> Unit) {
        if (FirebaseAuth.getInstance().currentUser == null ||
            action !in setOf("PREVIEW_ROUTE_V5", "PREVIEW_START_V5", "PREVIEW_STOP_V5") ||
            !Regex("[0-9a-f]{32}").matches(routeId)) {
            onResult(false, "Chưa đăng nhập hoặc yêu cầu LIVE không hợp lệ")
            return
        }
        val ref = database.getReference("robot/real_preview_result_v4")
        val id = UUID.randomUUID().toString()
        var finished = false
        lateinit var listener: ValueEventListener
        lateinit var timeout: Runnable
        fun complete(ok: Boolean, message: String) {
            if (finished) return
            finished = true
            handler.removeCallbacks(timeout)
            ref.removeEventListener(listener)
            onResult(ok, message)
        }
        timeout = Runnable { complete(false, "ROS chưa phản hồi; AUTO vẫn khóa") }
        listener = object : ValueEventListener {
            override fun onDataChange(snapshot: DataSnapshot) {
                if (snapshot.child("id").getValue(String::class.java) != id ||
                    snapshot.child("action").getValue(String::class.java) != action ||
                    snapshot.child("route_id").getValue(String::class.java) != routeId) return
                val safe = snapshot.child("motor_enabled").getValue(Boolean::class.java) == false &&
                    snapshot.child("executed").getValue(Boolean::class.java) == false
                val valid = snapshot.child("validation").getValue(String::class.java) == "VALID"
                val outcome = snapshot.child("outcome").getValue(String::class.java) ?: "UNKNOWN"
                val message = snapshot.child("message").getValue(String::class.java) ?: outcome
                val expected = when (action) {
                    "PREVIEW_ROUTE_V5" -> outcome == "PREVIEW_ROUTE_CONFIRMED"
                    "PREVIEW_START_V5" -> outcome == "PREVIEW_START_BLOCKED" || outcome == "PREVIEW_START_READY_MOTOR_DISABLED"
                    "PREVIEW_STOP_V5" -> outcome == "PREVIEW_STOPPED"
                    else -> false
                }
                complete(safe && valid && expected, if (safe) message else "Phản hồi không hợp lệ; AUTO vẫn khóa")
            }
            override fun onCancelled(error: DatabaseError) {
                complete(false, "Không đọc được phản hồi ROS: ${error.message}")
            }
        }
        ref.addValueEventListener(listener)
        handler.postDelayed(timeout, 15000L)
        commandRef.setValue(mapOf(
            "id" to id, "action" to action, "mode" to "REAL_PREVIEW_V5",
            "route_id" to routeId, "created_at" to ServerValue.TIMESTAMP
        )).addOnFailureListener { error -> complete(false, "Không gửi được yêu cầu: ${error.localizedMessage}") }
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
