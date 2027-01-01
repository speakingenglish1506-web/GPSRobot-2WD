
package com.example.gpsrobot

import android.os.Handler
import android.os.Looper

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue

import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener

import org.json.JSONArray
import org.json.JSONObject

import org.maplibre.android.geometry.LatLng

import java.util.concurrent.TimeUnit

object RosBridgeManager {

    private val handler = Handler(Looper.getMainLooper())

    private val client = OkHttpClient.Builder()
        .connectTimeout(5, TimeUnit.SECONDS)
        .build()

    private var socket: WebSocket? = null

    private const val SERVER_URL = "ws://192.168.1.10:9090"

    private const val GPS_TOPIC = "/gpsrobot/sim/fix"
    private const val MESSAGE_TOPIC = "/gpsrobot/from_ros"
    private const val TEST_TOPIC = "/gpsrobot/test"

    private const val WAYPOINT_TOPIC = "/gpsrobot/nav/waypoints"
    private const val START_TOPIC = "/gpsrobot/nav/start"
    private const val NAV_STATUS_TOPIC = "/gpsrobot/nav/status"

    var status by mutableStateOf("DISCONNECTED")
        private set

    var receivedMessage by mutableStateOf("Chưa nhận dữ liệu")
        private set

    var robotPosition by mutableStateOf<LatLng?>(null)
        private set

    var commandStatus by mutableStateOf("Chưa gửi lệnh")
        private set
    var navigationStatus by mutableStateOf("UNKNOWN")
        private set
    // ========================================================
    // CONNECT
    // ========================================================

    fun connect(serverUrl: String = SERVER_URL) {

        if (status == "CONNECTED" || status == "CONNECTING") {
            return
        }

        status = "CONNECTING"

        val request = Request.Builder()
            .url(serverUrl)
            .build()

        val newSocket = client.newWebSocket(
            request,
            object : WebSocketListener() {

                override fun onOpen(
                    ws: WebSocket,
                    response: Response
                ) {

                    if (socket !== ws) {
                        ws.close(1000, "Stale connection")
                        return
                    }

                    val subscribedMessage = ws.send(
                        JSONObject()
                            .put("op", "subscribe")
                            .put("topic", MESSAGE_TOPIC)
                            .put("type", "std_msgs/msg/String")
                            .toString()
                    )

                    val subscribedGps = ws.send(
                        JSONObject()
                            .put("op", "subscribe")
                            .put("topic", GPS_TOPIC)
                            .put("type", "sensor_msgs/msg/NavSatFix")
                            .toString()
                    )
                    val subscribedNavStatus = ws.send(
                        JSONObject()
                            .put("op", "subscribe")
                            .put("topic", NAV_STATUS_TOPIC)
                            .put("type", "std_msgs/msg/String")
                            .toString()
                    )
                    val advertisedTest = advertise(
                        ws,
                        TEST_TOPIC,
                        "std_msgs/msg/String"
                    )

                    val advertisedWaypoints = advertise(
                        ws,
                        WAYPOINT_TOPIC,
                        "std_msgs/msg/Float64MultiArray"
                    )

                    val advertisedStart = advertise(
                        ws,
                        START_TOPIC,
                        "std_msgs/msg/Bool"
                    )

                    val success =
                        subscribedMessage &&
                                subscribedGps &&
                                subscribedNavStatus &&
                                advertisedTest &&
                                advertisedWaypoints &&
                                advertisedStart

                    handler.post {

                        if (socket !== ws) {
                            return@post
                        }

                        status = if (success) {
                            "CONNECTED"
                        } else {
                            "ERROR: WebSocket setup failed"
                        }
                    }
                }

                override fun onMessage(
                    ws: WebSocket,
                    text: String
                ) {

                    if (socket !== ws) {
                        return
                    }

                    try {

                        val json = JSONObject(text)

                        if (json.optString("op") != "publish") {
                            return
                        }

                        val topic = json.optString("topic")
                        val msg = json.optJSONObject("msg") ?: return

                        when (topic) {

                            MESSAGE_TOPIC -> {

                                val data = msg.optString("data")

                                handler.post {
                                    if (socket === ws) {
                                        receivedMessage = data
                                    }
                                }
                            }
                            NAV_STATUS_TOPIC -> {
                                val newStatus = msg.optString("data")

                                if (newStatus == "RUNNING" ||
                                    newStatus == "STOPPED" ||
                                    newStatus == "ARRIVED" ||
                                    newStatus.startsWith("ERROR:")
                                ) {
                                    handler.post {
                                        if (socket == ws) {
                                            navigationStatus = newStatus
                                        }
                                    }
                                }
                            }
                            GPS_TOPIC -> {

                                val latitude = msg.optDouble(
                                    "latitude",
                                    Double.NaN
                                )

                                val longitude = msg.optDouble(
                                    "longitude",
                                    Double.NaN
                                )

                                val gpsStatus = msg
                                    .optJSONObject("status")
                                    ?.optInt("status", -1)
                                    ?: -1

                                val validGps =
                                    latitude.isFinite() &&
                                            longitude.isFinite() &&
                                            latitude in -90.0..90.0 &&
                                            longitude in -180.0..180.0 &&
                                            gpsStatus >= 0

                                if (validGps) {

                                    handler.post {

                                        if (socket === ws) {

                                            robotPosition = LatLng(
                                                latitude,
                                                longitude
                                            )
                                        }
                                    }
                                }
                            }
                        }

                    } catch (e: Exception) {

                        handler.post {

                            if (socket === ws) {

                                receivedMessage =
                                    "ERROR: ${e.message}"
                            }
                        }
                    }
                }

                override fun onFailure(
                    ws: WebSocket,
                    t: Throwable,
                    response: Response?
                ) {

                    handler.post {

                        if (socket === ws) {

                            socket = null

                            status = "ERROR: ${t.message}"

                            commandStatus =
                                "Mất kết nối ROSBridge"
                        }
                    }
                }

                override fun onClosed(
                    ws: WebSocket,
                    code: Int,
                    reason: String
                ) {

                    handler.post {

                        if (socket === ws) {

                            socket = null

                            status = "DISCONNECTED"
                        }
                    }
                }
            }
        )

        socket = newSocket
    }

    // ========================================================
    // ADVERTISE TOPIC
    // ========================================================

    private fun advertise(
        ws: WebSocket,
        topic: String,
        type: String
    ): Boolean {

        val request = JSONObject()
            .put("op", "advertise")
            .put("topic", topic)
            .put("type", type)

        return ws.send(request.toString())
    }

    // ========================================================
    // DISCONNECT
    // ========================================================

    fun disconnect() {

        status = "DISCONNECTING"

        val oldSocket = socket

        socket = null

        oldSocket?.close(1000, "Disconnect")

        status = "DISCONNECTED"
    }

    // ========================================================
    // PUBLISH ROS MESSAGE
    // ========================================================

    private fun publish(
        topic: String,
        message: JSONObject
    ): Boolean {

        if (status != "CONNECTED") {
            commandStatus = "Chưa kết nối ROS 2"
            return false
        }

        val ws = socket ?: run {

            commandStatus = "WebSocket không tồn tại"
            return false
        }

        val request = JSONObject()
            .put("op", "publish")
            .put("topic", topic)
            .put("msg", message)

        return ws.send(request.toString())
    }

    // ========================================================
    // SEND TEST MESSAGE
    // ========================================================

    fun sendTest(): Boolean {

        val message = JSONObject()
            .put("data", "Hello from Android GPS Robot")

        val sent = publish(
            TEST_TOPIC,
            message
        )

        commandStatus = if (sent) {
            "Đã gửi tin nhắn thử nghiệm"
        } else {
            "Không gửi được tin nhắn thử nghiệm"
        }

        return sent
    }

    // ========================================================
    // SEND WAYPOINTS
    //
    // Data format:
    // [lat1, lon1, lat2, lon2, ...]
    //
    // This only publishes route data.
    // It does not start robot motion.
    // ========================================================

    fun sendWaypoints(
        points: List<LatLng>
    ): Boolean {

        if (points.size < 2) {

            commandStatus = "Tuyến phải có ít nhất 2 điểm"
            return false
        }

        val data = JSONArray()

        for (point in points) {

            val latitude = point.latitude
            val longitude = point.longitude

            if (
                !latitude.isFinite() ||
                !longitude.isFinite() ||
                latitude !in -90.0..90.0 ||
                longitude !in -180.0..180.0
            ) {

                commandStatus = "Tuyến chứa tọa độ không hợp lệ"
                return false
            }

            data.put(latitude)
            data.put(longitude)
        }

        val layout = JSONObject()
            .put("dim", JSONArray())
            .put("data_offset", 0)

        val message = JSONObject()
            .put("layout", layout)
            .put("data", data)

        val sent = publish(
            WAYPOINT_TOPIC,
            message
        )

        commandStatus = if (sent) {

            "Đã gửi ${points.size} waypoint qua WebSocket"

        } else {

            "Không gửi được waypoint"
        }

        return sent
    }

    // ========================================================
    // SEND START
    //
    // Warning:
    // The current Pure Pursuit node uses a fixed route file.
    // Do not call START until the node accepts the
    // Android route and localization is verified.
    // ========================================================

    fun sendStart(): Boolean {

        val message = JSONObject()
            .put("data", true)

        val sent = publish(
            START_TOPIC,
            message
        )

        commandStatus = if (sent) {

            "Đã gửi START qua WebSocket"

        } else {

            "Không gửi được START"
        }

        return sent
    }

    // ========================================================
    // SEND STOP
    // ========================================================

    fun sendStop(): Boolean {

        val message = JSONObject()
            .put("data", false)

        val sent = publish(
            START_TOPIC,
            message
        )

        commandStatus = if (sent) {

            "Đã gửi STOP qua WebSocket"

        } else {

            "Không gửi được STOP"
        }

        return sent
    }
}
