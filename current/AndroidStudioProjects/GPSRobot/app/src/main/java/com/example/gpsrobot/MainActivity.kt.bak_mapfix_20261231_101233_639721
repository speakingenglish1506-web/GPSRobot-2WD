
package com.example.gpsrobot

import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.Color as AndroidColor
import android.Manifest
import android.content.pm.PackageManager
import android.location.Location
import android.location.LocationManager
import android.os.Bundle
import android.os.Handler
import android.os.Looper

import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.core.app.ActivityCompat
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView

import com.example.gpsrobot.ui.theme.GPSRobotTheme

import org.maplibre.android.MapLibre
import org.maplibre.android.annotations.Marker
import org.maplibre.android.annotations.MarkerOptions
import org.maplibre.android.camera.CameraPosition
import org.maplibre.android.geometry.LatLng
import org.maplibre.android.maps.MapLibreMap
import org.maplibre.android.maps.MapView
import org.maplibre.android.maps.Style
import org.maplibre.android.style.sources.GeoJsonSource
import org.maplibre.android.style.layers.LineLayer
import org.maplibre.android.style.layers.SymbolLayer
import android.graphics.Path
import kotlinx.coroutines.delay
import org.maplibre.android.style.layers.PropertyFactory

import org.json.JSONArray
import org.json.JSONObject

import java.net.HttpURLConnection
import java.net.URL
import java.util.Locale

val mintColor = Color(0xFF35D2AE)
val mintBackground = Color(0xFFE0FAF2)
val pageBackground = Color(0xFFF8F9FA)

val simulationStartPoint = LatLng(
    18.758828,
    105.693563
)

val vinhUniversityCampus2 = simulationStartPoint

class MainActivity : ComponentActivity() {

    private lateinit var mapView: MapView
    private var currentMap: MapLibreMap? = null

    private var selectedPoint by mutableStateOf<LatLng?>(null)
    private var confirmedPoint by mutableStateOf<LatLng?>(null)

    private var robotStatus by mutableStateOf(
        "Sẵn sàng (Simulation)"
    )

    private var destinationMarker: Marker? = null
    private var previewMode by mutableStateOf(true) // MAP_START_V5
    private var liveRouteId by mutableStateOf<String?>(null)
    private var startRouteId by mutableStateOf<String?>(null) // MAP_START_REFRESH_V5
    private var pendingStartUntil = 0L
    private var previewRequestGeneration = 0 // LIVE_PREVIEW_ACK_V5
    private fun cancelPendingStart() {
        previewRequestGeneration++
        if (pendingStartUntil != 0L || startRouteId != null) {
            pendingStartUntil = 0L
            startRouteId = null
            routeRequestId++
            robotStatus = "Đã hủy yêu cầu START; xác nhận lại trước khi chạy"
        }
    }
    private fun stopLivePreview() {
        val id = liveRouteId
        cancelPendingStart()
        liveRouteId = null
        confirmedPoint = null
        startRouteId = null
        robotStatus = "Đã hủy yêu cầu AUTO; đang xóa tuyến LIVE..."
        if (com.google.firebase.auth.FirebaseAuth.getInstance().currentUser != null) {
            liveRouteRef().removeValue()
        }
        val generation = ++previewRequestGeneration
        if (id != null) {
            FirebaseCommandSender.sendAutoPreview("PREVIEW_STOP_V5", id) { _, message ->
                if (!isFinishing && !isDestroyed && generation == previewRequestGeneration) robotStatus = message
            }
        } else {
            robotStatus = "Không có tuyến LIVE; AUTO vẫn khóa"
        }
    }
    private fun liveRouteRef() = com.google.firebase.database.FirebaseDatabase.getInstance(
        "https://gpsrobot-bccf2-default-rtdb.asia-southeast1.firebasedatabase.app"
    ).getReference("robot/route_preview_v1")
    private var robotMode by mutableStateOf("SIMULATION")
    private val robotSourceId = "gpsrobot-position-v3"
    private val robotLayerId = "gpsrobot-arrow-v3"
    private var selectedAddress by mutableStateOf("")
    private var phonePosition by mutableStateOf<LatLng?>(null)
    private var usePhoneLocationFallback by mutableStateOf(true)
    private val locationRequestCode = 2027

    private fun displayPosition(): LatLng? = if (previewMode) FirebaseRobotManager.preview?.position ?: if (usePhoneLocationFallback) phonePosition else null else FirebaseRobotManager.robotPosition

    private fun hasLocationPermission(): Boolean {
        val fine = ActivityCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED
        val coarse = ActivityCompat.checkSelfPermission(this, Manifest.permission.ACCESS_COARSE_LOCATION) == PackageManager.PERMISSION_GRANTED
        return fine || coarse
    }

    private fun requestLocationPermissionIfNeeded() {
        if (!hasLocationPermission()) {
            ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.ACCESS_FINE_LOCATION, Manifest.permission.ACCESS_COARSE_LOCATION), locationRequestCode)
        }
    }

    private fun refreshPhoneLocation() {
        if (!hasLocationPermission()) return
        val manager = getSystemService(LOCATION_SERVICE) as? LocationManager ?: return
        val providers = listOf(LocationManager.GPS_PROVIDER, LocationManager.NETWORK_PROVIDER, LocationManager.PASSIVE_PROVIDER)
        var best: Location? = null
        for (provider in providers) {
            val loc = try { manager.getLastKnownLocation(provider) } catch (_: Exception) { null }
            if (loc != null && (best == null || loc.time > best!!.time || loc.accuracy < best!!.accuracy)) {
                best = loc
            }
        }
        phonePosition = best?.let { LatLng(it.latitude, it.longitude) }
    }

    private fun centerMapOn(point: LatLng?, zoom: Double = 17.0) {
        if (point == null) return
        currentMap?.cameraPosition = CameraPosition.Builder().target(point).zoom(zoom).build()
    }

    private fun previewSource(): String? = when {
        !previewMode -> null
        FirebaseRobotManager.preview?.position != null -> "GPS robot"
        usePhoneLocationFallback && phonePosition != null -> "Điện thoại (xem thử)"
        else -> null
    }

    private fun chooseDestination(point: LatLng, address: String = "") {
        selectedPoint = point
        selectedAddress = address
        confirmedPoint = null
        clearPlannedRoute()
        robotStatus = "Đã chọn điểm đích - chờ xác nhận"
        updateDestinationMarker(point)
        if (address.isNotBlank()) currentMap?.cameraPosition = CameraPosition.Builder().target(point).zoom(17.0).build()
    }

    private fun setPreview(enabled: Boolean) {
        if (previewMode == enabled) return
        previewMode = enabled
        initialRobotCameraSet = false
        actualTrail.clear()
        drawActualTrail()
        confirmedPoint = null
        clearPlannedRoute()
        robotStatus = if (enabled) "GPS–IMU LIVE: chọn và xác nhận tuyến trước START" else "Đã thoát xem thử; chọn lại tuyến"
    }

    private var initialRobotCameraSet = false
    private val actualTrail = mutableListOf<LatLng>()
    private val trailSourceId = "gpsrobot-trail-source"
    private val trailLayerId = "gpsrobot-trail-layer"

    // OSRM route data.
    private var plannedRoute by mutableStateOf<List<LatLng>>(emptyList())
    private var previewRouteSource by mutableStateOf<String?>(null)
    private var routeRequestId = 0

    private val mainHandler = Handler(Looper.getMainLooper())

    private val routeSourceId = "gpsrobot-route-source"
    private val routeLayerId = "gpsrobot-route-layer"

    // --------------------------------------------------------
    // ROBOT ICON
    // --------------------------------------------------------

    private fun createRobotBitmap(arrow: Boolean): Bitmap {
        val bitmap = Bitmap.createBitmap(72, 72, Bitmap.Config.ARGB_8888)
        val canvas = Canvas(bitmap)
        val paint = Paint(Paint.ANTI_ALIAS_FLAG)
        paint.color = AndroidColor.WHITE
        canvas.drawCircle(36f, 36f, 29f, paint)
        paint.color = AndroidColor.rgb(21, 117, 225)
        if (arrow) {
            val path = Path().apply { moveTo(36f, 7f); lineTo(14f, 59f); lineTo(36f, 47f); lineTo(58f, 59f); close() }
            canvas.drawPath(path, paint)
        } else {
            canvas.drawCircle(36f, 36f, 20f, paint)
            paint.color = AndroidColor.WHITE
            canvas.drawCircle(36f, 36f, 5f, paint)
        }
        return bitmap
    }

    // The symbol is centered at the GPS fix. Map alignment keeps its bearing
    // correct even when the user rotates the map. No heading -> a circle.
    private fun updateRobotMarker(position: LatLng?, bearing: Double?) {
        val map = currentMap ?: return
        val style = map.style ?: return
        val features = JSONArray()
        if (position != null) {
            features.put(JSONObject().put("type", "Feature")
                .put("properties", JSONObject())
                .put("geometry", JSONObject().put("type", "Point")
                    .put("coordinates", JSONArray().put(position.longitude).put(position.latitude))))
        }
        val geo = JSONObject().put("type", "FeatureCollection").put("features", features).toString()
        var source = style.getSourceAs<GeoJsonSource>(robotSourceId)
        if (source == null) {
            style.addImage("gpsrobot-arrow-image-v3", createRobotBitmap(true))
            style.addImage("gpsrobot-dot-image-v3", createRobotBitmap(false))
            source = GeoJsonSource(robotSourceId, geo)
            style.addSource(source)
        } else source.setGeoJson(geo)
        var layer = style.getLayerAs<SymbolLayer>(robotLayerId)
        if (layer == null) {
            layer = SymbolLayer(robotLayerId, robotSourceId)
            style.addLayer(layer)
        }
        layer.setProperties(
            PropertyFactory.iconImage(if (bearing == null) "gpsrobot-dot-image-v3" else "gpsrobot-arrow-image-v3"),
            PropertyFactory.iconRotate((bearing ?: 0.0).toFloat()),
            PropertyFactory.iconRotationAlignment("map"),
            PropertyFactory.iconPitchAlignment("map"),
            PropertyFactory.iconAnchor("center"),
            PropertyFactory.iconAllowOverlap(true),
            PropertyFactory.iconIgnorePlacement(true)
        )
        if (position != null) {
            if (!initialRobotCameraSet) {
                map.cameraPosition = CameraPosition.Builder().target(position).zoom(17.0).build()
                initialRobotCameraSet = true
            }
            updateActualTrail(position)
        }
    }

    // ACTUAL ROBOT TRAIL

    private fun updateActualTrail(position: LatLng) {

        val lastPoint = actualTrail.lastOrNull()

        if (lastPoint != null) {
            val r = 6378137.0

            val dLat = Math.toRadians(
                position.latitude - lastPoint.latitude
            )

            val dLon = Math.toRadians(
                position.longitude - lastPoint.longitude
            )

            val latitude = Math.toRadians(
                (position.latitude + lastPoint.latitude) / 2.0
            )

            val distance = Math.hypot(
                r * dLon * Math.cos(latitude),
                r * dLat
            )

            if (distance < 0.10) return
        }

        actualTrail.add(
            LatLng(position.latitude, position.longitude)
        )

        if (actualTrail.size > 10000) {
            actualTrail.removeAt(0)
        }

        drawActualTrail()
    }

    private fun drawActualTrail() {

        val map = currentMap ?: return
        val style = map.style ?: return

        if (style.getLayer(trailLayerId) != null) {
            style.removeLayer(trailLayerId)
        }

        if (style.getSource(trailSourceId) != null) {
            style.removeSource(trailSourceId)
        }

        if (actualTrail.size < 2) return

        val geoJson = createRouteGeoJson(actualTrail)

        val source = GeoJsonSource(
            trailSourceId,
            geoJson
        )

        style.addSource(source)

        val layer = LineLayer(
            trailLayerId,
            trailSourceId
        ).withProperties(
            PropertyFactory.lineColor(
                AndroidColor.rgb(22, 163, 74)
            ),
            PropertyFactory.lineWidth(4f),
            PropertyFactory.lineOpacity(1f)
        )

        style.addLayer(layer)
    }

    // --------------------------------------------------------
    // DESTINATION MARKER
    // --------------------------------------------------------

    private fun updateDestinationMarker(point: LatLng) {

        val map = currentMap ?: return

        destinationMarker?.let {
            map.removeMarker(it)
        }

        destinationMarker = map.addMarker(
            MarkerOptions()
                .position(point)
                .title("Destination")
        )
    }

    private fun clearDestinationMarker() {

        val map = currentMap

        if (map != null) {

            destinationMarker?.let {
                map.removeMarker(it)
            }
        }

        destinationMarker = null
    }

    // --------------------------------------------------------
    // GEOJSON ROUTE
    // --------------------------------------------------------

    private fun createRouteGeoJson(
        points: List<LatLng>
    ): String {

        val coordinates = JSONArray()

        for (point in points) {

            val pair = JSONArray()
            pair.put(point.longitude)
            pair.put(point.latitude)

            coordinates.put(pair)
        }

        val geometry = JSONObject()
        geometry.put("type", "LineString")
        geometry.put("coordinates", coordinates)

        val feature = JSONObject()
        feature.put("type", "Feature")
        feature.put("properties", JSONObject())
        feature.put("geometry", geometry)

        val features = JSONArray()
        features.put(feature)

        val collection = JSONObject()
        collection.put("type", "FeatureCollection")
        collection.put("features", features)

        return collection.toString()
    }

    // --------------------------------------------------------
    // DRAW DASHED ROUTE
    // --------------------------------------------------------

    private fun drawPlannedRoute() {

        val map = currentMap ?: return
        val style = map.style ?: return

        // Remove existing route before rendering again.
        if (style.getLayer(routeLayerId) != null) {
            style.removeLayer(routeLayerId)
        }

        if (style.getSource(routeSourceId) != null) {
            style.removeSource(routeSourceId)
        }

        if (plannedRoute.size < 2) {
            return
        }

        val geoJson = createRouteGeoJson(plannedRoute)

        val source = GeoJsonSource(
            routeSourceId,
            geoJson
        )

        style.addSource(source)

        val routeLayer = LineLayer(
            routeLayerId,
            routeSourceId
        ).withProperties(

            PropertyFactory.lineColor(
                AndroidColor.rgb(21, 101, 192)
            ),

            PropertyFactory.lineWidth(4f),

            PropertyFactory.lineOpacity(0.95f),

            PropertyFactory.lineDasharray(
                arrayOf(2f, 2f)
            )
        )

        style.addLayer(routeLayer)
    }

    private fun clearPlannedRoute() {
        previewRequestGeneration++
        pendingStartUntil = 0L
        startRouteId = null
        liveRouteId = null
        if (com.google.firebase.auth.FirebaseAuth.getInstance().currentUser != null) liveRouteRef().removeValue()

        routeRequestId++

        plannedRoute = emptyList()
        previewRouteSource = null

        drawPlannedRoute()
    }

    // --------------------------------------------------------
    // OSRM ROUTING
    // --------------------------------------------------------

    private fun requestOsrmRoute(destination: LatLng, startAfterConfirmation: Boolean = false) {

        val previewRoute = previewMode
        if (!previewRoute) { robotStatus = "Bật GPS–IMU LIVE để chọn tuyến thật"; return }
        val sourceAtRequest = previewSource()
        val start = if (previewRoute) FirebaseRobotManager.preview?.raw
            else FirebaseRobotManager.robotPosition ?: if (robotMode == "SIMULATION") simulationStartPoint else null

        if (start == null) {

            robotStatus = "Chưa nhận GPS robot"

            confirmedPoint = null

            clearPlannedRoute()

            return
        }

        clearPlannedRoute()

        confirmedPoint = null

        val requestId = routeRequestId
        if (startAfterConfirmation) pendingStartUntil = android.os.SystemClock.elapsedRealtime() + 20000L

        robotStatus = if (startAfterConfirmation) "START: đang tạo tuyến mới từ GPS robot..." else "Đang tìm tuyến đường OSRM..."

        // OSRM uses longitude,latitude.
        val urlText =
            "https://router.project-osrm.org/route/v1/driving/" +
                    "${start.longitude},${start.latitude};" +
                    "${destination.longitude},${destination.latitude}" +
                    "?overview=full&geometries=geojson"

        Thread {

            var connection: HttpURLConnection? = null

            try {

                connection = (
                        URL(urlText).openConnection()
                                as HttpURLConnection
                        )

                connection.requestMethod = "GET"
                connection.connectTimeout = 15000
                connection.readTimeout = 15000

                connection.setRequestProperty(
                    "User-Agent",
                    "GPSRobot-Simulation/1.0"
                )

                if (
                    connection.responseCode !=
                    HttpURLConnection.HTTP_OK
                ) {
                    error(
                        "HTTP ${connection.responseCode}"
                    )
                }

                val response = connection.inputStream
                    .bufferedReader()
                    .use { it.readText() }

                val result = JSONObject(response)

                val status = result.optString("code")

                if (status != "Ok") {
                    error("OSRM: $status")
                }

                val routes = result.getJSONArray("routes")

                if (routes.length() == 0) {
                    error("Không có tuyến đường")
                }

                val route = routes.getJSONObject(0)

                val distance = route.getDouble("distance")

                val coordinates = route
                    .getJSONObject("geometry")
                    .getJSONArray("coordinates")

                val newRoute = ArrayList<LatLng>()

                for (i in 0 until coordinates.length()) {

                    val pair = coordinates.getJSONArray(i)

                    val longitude = pair.getDouble(0)
                    val latitude = pair.getDouble(1)

                    if (
                        !latitude.isFinite() ||
                        !longitude.isFinite() ||
                        latitude !in -90.0..90.0 ||
                        longitude !in -180.0..180.0
                    ) {
                        error("Tọa độ OSRM không hợp lệ")
                    }

                    newRoute.add(
                        LatLng(latitude, longitude)
                    )
                }

                if (newRoute.size < 2) {
                    error("Tuyến có quá ít điểm")
                }

                mainHandler.post {

                    if (
                        isFinishing ||
                        isDestroyed ||
                        requestId != routeRequestId ||
                        selectedPoint != destination
                    ) {
                        return@post
                    }

                    previewRouteSource = sourceAtRequest
                    plannedRoute = newRoute
                    drawPlannedRoute()
                    if (previewRoute) {
                        if (FirebaseRobotManager.preview?.raw == null || newRoute.size !in 2..1000 ||
                            newRoute.any { !it.latitude.isFinite() || !it.longitude.isFinite() } ||
                            com.google.firebase.auth.FirebaseAuth.getInstance().currentUser == null) {
                            robotStatus = "Chưa có GPS robot/Firebase hoặc tuyến không hợp lệ"
                            return@post
                        }
                        val id = java.util.UUID.randomUUID().toString().replace("-", "")
                        robotStatus = "Đang gửi tuyến LIVE..."
                        liveRouteRef().setValue(mapOf(
                            "mode" to "PREVIEW_ONLY", "active" to true, "route_id" to id,
                            "updated_at" to com.google.firebase.database.ServerValue.TIMESTAMP,
                            "waypoints" to newRoute.flatMap { listOf(it.latitude, it.longitude) }
                        )).addOnSuccessListener {
                            if (!isFinishing && !isDestroyed && requestId == routeRequestId && selectedPoint == destination) {
                                liveRouteId = id
                                confirmedPoint = null
                                pendingStartUntil = 0L
                                startRouteId = null
                                robotStatus = "Đã gửi tuyến; đang chờ RPP xác nhận..."
                                val requestGeneration = ++previewRequestGeneration
                                FirebaseCommandSender.sendAutoPreview("PREVIEW_ROUTE_V5", id) { success, message ->
                                    if (!isFinishing && !isDestroyed && requestId == routeRequestId &&
                                        requestGeneration == previewRequestGeneration &&
                                        liveRouteId == id && selectedPoint == destination) {
                                        confirmedPoint = if (success) destination else null
                                        robotStatus = message
                                    }
                                }
                            }
                        }.addOnFailureListener {
                            if (requestId == routeRequestId) {
                                pendingStartUntil = 0L
                                robotStatus = "Không gửi được tuyến LIVE"
                            }
                        }
                        return@post
                    }
                    robotStatus = String.format(Locale.US, "Tuyến %.0f m · đang gửi Firebase...", distance)

                    FirebaseCommandSender.sendWaypoints(newRoute) { success, result ->
                        if (isFinishing || isDestroyed ||
                            requestId != routeRequestId ||
                            selectedPoint != destination) {
                            return@sendWaypoints
                        }

                        confirmedPoint = if (success) destination else null

                        robotStatus = if (success) {
                            "BENCH: đã nhận ${newRoute.size} waypoint. START kiểm thử BENCH; kiểm tra chế độ trên laptop."
                        } else {
                            if (result == "ROUTE_RECEIVED_REAL")
                                "ROS 2 đã nhận ${newRoute.size} waypoint. Chưa sẵn sàng START."
                            else
                                "Chưa xác nhận tuyến: $result"
                        }
                    }
                }

            } catch (e: Exception) {

                mainHandler.post {

                    if (
                        isFinishing ||
                        isDestroyed ||
                        requestId != routeRequestId
                    ) {
                        return@post
                    }

                    confirmedPoint = null
                    plannedRoute = emptyList()

                    drawPlannedRoute()

                    robotStatus =
                        "Lỗi tìm tuyến: ${e.message ?: "Không xác định"}"
                }

            } finally {

                connection?.disconnect()
            }

        }.start()
    }

    // --------------------------------------------------------
    // ACTIVITY ON CREATE
    // --------------------------------------------------------

    override fun onCreate(savedInstanceState: Bundle?) {

        super.onCreate(savedInstanceState)
        FirebaseRobotManager.restoreSession()
        requestLocationPermissionIfNeeded()

        MapLibre.getInstance(this)

        mapView = MapView(this)
        mapView.onCreate(savedInstanceState)

        mapView.getMapAsync { map ->

            currentMap = map

            map.setStyle(
                Style.Builder().fromUri(
                    "https://tiles.openfreemap.org/styles/positron"
                )
            ) {

                map.cameraPosition = CameraPosition.Builder()
                    .target(simulationStartPoint)
                    .zoom(17.0)
                    .build()

                destinationMarker = null

                drawPlannedRoute()
                drawActualTrail()

                updateRobotMarker(displayPosition(), if (previewMode) FirebaseRobotManager.preview?.bearing else null)

                selectedPoint?.let {
                    updateDestinationMarker(it)
                    if (selectedAddress.isNotBlank()) map.cameraPosition = CameraPosition.Builder().target(it).zoom(17.0).build()
                }
            }

            // Xu ly chung cho thao tac chon diem dich.
            // Su kien MapLibre goc.
            map.addOnMapClickListener { point ->
                chooseDestination(point)
                true
            }

            // Du phong: nhan thao tac cham truc tiep tu MapView.
            // Khong tieu thu su kien de van keo/zoom ban do duoc.
            var touchDownX = 0f
            var touchDownY = 0f
            var touchStarted = false

            mapView.setOnTouchListener { _, event ->
                when (event.actionMasked) {
                    android.view.MotionEvent.ACTION_DOWN -> {
                        touchDownX = event.x
                        touchDownY = event.y
                        touchStarted = true
                    }

                    android.view.MotionEvent.ACTION_MOVE -> {
                        val threshold = 16f * resources.displayMetrics.density
                        if (
                            kotlin.math.abs(event.x - touchDownX) > threshold ||
                            kotlin.math.abs(event.y - touchDownY) > threshold
                        ) {
                            touchStarted = false
                        }
                    }

                    android.view.MotionEvent.ACTION_UP -> {
                        if (touchStarted) {
                            val screenPoint = android.graphics.PointF(
                                event.x,
                                event.y
                            )

                            val destination =
                                map.projection.fromScreenLocation(screenPoint)

                            chooseDestination(destination)
                        }
                        touchStarted = false
                    }

                    android.view.MotionEvent.ACTION_CANCEL -> {
                        touchStarted = false
                    }
                }

                false
            }
        }

        setContent {

            GPSRobotTheme {

                LaunchedEffect(Unit) {
                    while (true) {
                        FirebaseRobotManager.refreshPreview()
                        if (previewMode && usePhoneLocationFallback) refreshPhoneLocation()
                        delay(1000)
                    }
                }
                val robotPosition = displayPosition()
                val bearing = if (previewMode) FirebaseRobotManager.preview?.bearing else null
                LaunchedEffect(robotPosition, bearing, previewMode) {
                    updateRobotMarker(robotPosition, bearing)
                }

                val alignSource = previewSource()
                val routePoints = remember(plannedRoute) {
                    plannedRoute.map { NavigationAlign.Point(it.latitude,it.longitude) }
                }
                val alignment = remember(routePoints, robotPosition, bearing, previewMode, alignSource, previewRouteSource) {
                    if (!previewMode) null
                    else if (routePoints.size >= 2 && alignSource != null && alignSource != previewRouteSource)
                        NavigationAlign.Result("SOURCE_CHANGED")
                    else NavigationAlign.compute(routePoints,
                        robotPosition?.let { NavigationAlign.Point(it.latitude,it.longitude) }, bearing)
                }
                RobotApp(
                    alignment = alignment,
                    alignSource = alignSource,
                    alignHeading = bearing,
                    alignWarning = FirebaseRobotManager.preview?.warning == true,
                    mapView = mapView,
                    selectedPoint = selectedPoint,
                    confirmedPoint = confirmedPoint,
                    robotStatus = robotStatus,
                    robotPosition = robotPosition,
                    phonePosition = phonePosition,
                    previewMode = previewMode,
                    usePhoneLocationFallback = usePhoneLocationFallback,
                    robotMode = robotMode,
                    onMode = { robotMode = it; confirmedPoint = null; clearPlannedRoute() },
                    onPreview = { setPreview(it) },
                    onPhoneFallback = { enabled -> usePhoneLocationFallback = enabled; if (enabled) { requestLocationPermissionIfNeeded(); refreshPhoneLocation() } },
                    onCenterPhone = { requestLocationPermissionIfNeeded(); refreshPhoneLocation(); centerMapOn(phonePosition ?: displayPosition()) },
                    selectedAddress = selectedAddress,
                    onSearchDestination = { point, address -> chooseDestination(point, address) },

                    onOpenCampus2 = {

                        robotStatus =
                            "Đang xem khu vực xuất phát"

                        mapView.getMapAsync { current ->

                            current.cameraPosition =
                                CameraPosition.Builder()
                                    .target(simulationStartPoint)
                                    .zoom(17.0)
                                    .build()
                        }
                    },

                    onConfirm = {

                        selectedPoint?.let { destination ->
                            requestOsrmRoute(destination)
                        }
                    },


                    liveStartRouteId = startRouteId,
                    onStartConsumed = { startRouteId = null },
                    onCancelPendingStart = { cancelPendingStart() },
                    onStart = {
                        val id = liveRouteId
                        val destination = confirmedPoint
                        if (!previewMode || id == null || destination == null ||
                            destination != selectedPoint || plannedRoute.size < 2) {
                            robotStatus = "Cần tuyến LIVE đã được RPP xác nhận"
                        } else {
                            val generation = ++previewRequestGeneration
                            robotStatus = "Đang kiểm tra điều kiện AUTO trên robot..."
                            FirebaseCommandSender.sendAutoPreview("PREVIEW_START_V5", id) { _, message ->
                                if (!isFinishing && !isDestroyed && generation == previewRequestGeneration && liveRouteId == id) {
                                    robotStatus = message
                                }
                            }
                        }
                        false // diagnostic acknowledgement only; never arm or open camera automatically
                    },
                    onPause = { stopLivePreview() },
                    onStop = { stopLivePreview() },

                    onClear = {

                        selectedPoint = null
                        selectedAddress = ""
                        confirmedPoint = null

                        clearPlannedRoute()
                        clearDestinationMarker()

                        robotStatus =
                            "Sẵn sàng (Simulation)"
                    }
                )
            }
        }
    }

    // --------------------------------------------------------
    // MAP LIFECYCLE
    // --------------------------------------------------------

    override fun onStart() {
        super.onStart()
        mapView.onStart()
    }

    override fun onResume() {
        super.onResume()
        mapView.onResume()
    }

    override fun onPause() {
        cancelPendingStart()
        mapView.onPause()
        super.onPause()
    }

    override fun onStop() {
        mapView.onStop()
        super.onStop()
    }

    override fun onLowMemory() {
        super.onLowMemory()
        mapView.onLowMemory()
    }

    override fun onSaveInstanceState(outState: Bundle) {
        mapView.onSaveInstanceState(outState)
        super.onSaveInstanceState(outState)
    }

    override fun onDestroy() {
        routeRequestId++
        mapView.onDestroy()
        super.onDestroy()
    }
}

// ============================================================
// MAIN APPLICATION
// ============================================================

@Composable
fun RobotApp(
    alignment: NavigationAlign.Result?,
    alignSource: String?,
    alignHeading: Double?,
    alignWarning: Boolean,
    mapView: MapView,
    selectedPoint: LatLng?,
    confirmedPoint: LatLng?,
    robotStatus: String,
    robotPosition: LatLng?,
    phonePosition: LatLng?,
    previewMode: Boolean,
    usePhoneLocationFallback: Boolean,
    robotMode: String,
    onMode: (String) -> Unit,
    onPreview: (Boolean) -> Unit,
    onPhoneFallback: (Boolean) -> Unit,
    onCenterPhone: () -> Unit,
    selectedAddress: String,
    onSearchDestination: (LatLng, String) -> Unit,
    onOpenCampus2: () -> Unit,
    onConfirm: () -> Unit,
    liveStartRouteId: String?,
    onStartConsumed: () -> Unit,
    onCancelPendingStart: () -> Unit,
    onStart: () -> Boolean,
    onPause: () -> Unit,
    onStop: () -> Unit,
    onClear: () -> Unit
) {

    var selectedTab by rememberSaveable {
        mutableIntStateOf(0)
    }
    LaunchedEffect(liveStartRouteId) {
        if (liveStartRouteId != null) {
            if (selectedTab == 1) selectedTab = 5 else onCancelPendingStart()
        }
    }
    // GPS_FALLBACK_V1: display authoritative diagnostic mode, never arm motors.
    val safety = FirebaseRobotManager.preview
    val fallbackEvent = safety?.fallbackEvent
    var lastFallback by rememberSaveable { mutableStateOf("") }
    LaunchedEffect(fallbackEvent) {
        if (!fallbackEvent.isNullOrBlank() && fallbackEvent != lastFallback) {
            lastFallback = fallbackEvent
            onPreview(true)
            selectedTab = 5
        }
    }



    val tabs = listOf(
        "Trang chủ",
        "Bản đồ",
        "Robot",
        "Lịch sử",
        "Cài đặt",
        "Camera"
    )

    val symbols = listOf(
        "⌂", "◎", "▣", "◷", "⚙", "▶"
    )

    Scaffold(
        containerColor = Color.White,
        topBar = {
            if (safety?.safetyMode != null) {
                Surface(color = if (fallbackEvent != null) Color(0xFFFFE0B2) else Color(0xFFE0FAF2)) {
                    Text(if (fallbackEvent != null) "MẤT GPS / GPS KHÔNG ĐẠT — MANUAL DRY. Nhả nút rồi nhấn lại; không tự chạy AUTO." else "${safety?.safetyMode} · PREVIEW, động cơ khóa", modifier = Modifier.fillMaxWidth().padding(12.dp), fontWeight = FontWeight.Bold)
                }
            } else {
                Text("Chưa nhận trạng thái điều khiển mới", modifier = Modifier.fillMaxWidth().padding(8.dp), fontSize = 12.sp)
            }
        },
        bottomBar = {

            NavigationBar(
                containerColor = Color.White
            ) {

                tabs.forEachIndexed { index, title ->

                    NavigationBarItem(
                        selected = selectedTab == index,

                        onClick = {
                            if (index != selectedTab) onCancelPendingStart()
                            selectedTab = index
                        },

                        icon = {
                            Text(
                                symbols[index],
                                fontSize = 22.sp
                            )
                        },

                        label = {
                            Text(
                                title,
                                fontSize = 10.sp
                            )
                        },

                        colors =
                            NavigationBarItemDefaults.colors(
                                indicatorColor = mintBackground,
                                selectedIconColor =
                                    Color(0xFF069978)
                            )
                    )
                }
            }
        }

    ) { innerPadding ->

        Box(
            modifier = Modifier
                .fillMaxSize()
                .padding(innerPadding)
        ) {

            when (selectedTab) {

                0 -> HomeScreen(
                    robotStatus = robotStatus,
                    selectedPoint = selectedPoint,
                    robotPosition = robotPosition,

                    robotMode = if (previewMode) "GPS–IMU LIVE" else robotMode,
                    onSearchDestination = { point, address -> onSearchDestination(point, address); selectedTab = 1 },
                    onOpenMap = {
                        selectedTab = 1
                    },

                    onOpenPreset = {
                        onOpenCampus2()
                        selectedTab = 1
                    }
                )

                1 -> MapScreen(
                    alignment = alignment,
                    alignSource = alignSource,
                    alignHeading = alignHeading,
                    alignWarning = alignWarning,
                    mapView = mapView,
                    selectedPoint = selectedPoint,
                    confirmedPoint = confirmedPoint,
                    robotStatus = if (previewMode) robotStatus else when (
                        val navStatus =
                            FirebaseRobotManager.navigationStatus
                    ) {
                        "RUNNING" -> "RUNNING - Robot đang chạy"
                        "STOPPED" -> "STOPPED - Robot đã dừng"
                        "ARRIVED" -> "ARRIVED - Robot đã đến đích"
                        "ERROR: OFF_ROUTE" -> "ERROR - Robot lệch khỏi tuyến đường"
                        "ERROR: SENSOR_OR_ROUTE_LOST" -> "ERROR - Mất dữ liệu cảm biến hoặc tuyến đường"
                        else -> if (navStatus.startsWith("ERROR:")) {
                            navStatus
                        } else {
                            robotStatus
                        }
                    },
                    robotPosition = robotPosition,
                    phonePosition = phonePosition,
                    selectedAddress = selectedAddress,
                    previewMode = previewMode,
                    usePhoneLocationFallback = usePhoneLocationFallback,
                    onPhoneFallback = onPhoneFallback,
                    onCenterPhone = onCenterPhone,
                    onConfirm = onConfirm,
                    onStart = { if (onStart()) selectedTab = 5 },
                    onPause = onPause,
                    onStop = onStop,
                    onClear = onClear
                )

                2 -> {

                    PageScreen("ROBOT") {

                        FirebaseConnectionCard()

                        Row(verticalAlignment = Alignment.CenterVertically) {
                            Column(Modifier.weight(1f)) {
                                Text("Xem thử GPS V4 + IMU V2", fontWeight = FontWeight.Bold)
                                Text("LIVE: START kiểm tra AUTO; động cơ AUTO đang khóa", fontSize = 12.sp)
                            }
                            Switch(checked = previewMode, onCheckedChange = onPreview)
                        }
                        HeadingStatusCard(previewMode, usePhoneLocationFallback, phonePosition != null)

                        if (previewMode) InfoCard(
                            "Nguồn vị trí xem thử",
                            when {
                                FirebaseRobotManager.preview?.position != null -> "Dùng GPS robot (V4 hoặc GPS thô)"
                                usePhoneLocationFallback && phonePosition != null -> "Đang dùng vị trí hiện tại của điện thoại + hướng IMU"
                                usePhoneLocationFallback -> "Đã bật vị trí điện thoại nhưng chưa có tọa độ"
                                else -> "Chưa có vị trí để đặt mũi tên"
                            }
                        )

                        InfoCard(
                            "Chế độ",
                            if (previewMode) "GPS–IMU LIVE" else robotMode
                        )

                        InfoCard(
                            "Trạng thái",
                            robotStatus
                        )

                        InfoCard(
                            if (previewMode && alignSource != null) "Vị trí xem thử · $alignSource" else "GPS - vị trí robot",
                            robotPosition?.let {
                                formatPoint(it)
                            } ?: if (previewMode && usePhoneLocationFallback && phonePosition != null) {
                                "Vị trí điện thoại\n" + formatPoint(phonePosition)
                            } else "Chưa nhận GPS"
                        )

                        InfoCard(
                            "GPS - điểm đích",
                            confirmedPoint?.let {
                                formatPoint(it)
                            } ?: "Chưa chọn điểm đích"
                        )
                    }
                }

                3 -> {

                    PageScreen("LỊCH SỬ") {

                        InfoCard(
                            "Hành trình",
                            "Chưa có hành trình được ghi lại."
                        )
                    }
                }

                5 -> CameraPreviewScreen(liveStartRouteId, onStartConsumed)

                4 -> {

                    PageScreen("CÀI ĐẶT") {

                        Button(
                            onClick = {
                                onMode("SIMULATION")
                            },
                            modifier = Modifier.fillMaxWidth()
                        ) {
                            Text("SIMULATION - Gazebo")
                        }

                        OutlinedButton(
                            onClick = {
                                onMode("REAL GPS")
                            },
                            modifier = Modifier.fillMaxWidth()
                        ) {
                            Text("REAL GPS")
                        }

                        InfoCard(
                            "Chế độ hiện tại",
                            if (previewMode) "GPS–IMU LIVE" else robotMode
                        )

                        InfoCard(
                            "Bản đồ",
                            "MapLibre + OpenFreeMap"
                        )

                        InfoCard(
                            "Kết nối",
                            "Firebase · dữ liệu cảm biến tại tab Robot"
                        )
                    }
                }
            }
        }
    }
}

// ============================================================
// HOME SCREEN
// ============================================================

@Composable
fun HomeScreen(
    robotStatus: String,
    selectedPoint: LatLng?,
    robotPosition: LatLng?,
    robotMode: String,
    onSearchDestination: (LatLng, String) -> Unit,
    onOpenMap: () -> Unit,
    onOpenPreset: () -> Unit
) {

    Column(
        modifier = Modifier
            .fillMaxSize()
            .background(pageBackground)
            .verticalScroll(rememberScrollState())
            .padding(20.dp),

        verticalArrangement =
            Arrangement.spacedBy(18.dp)
    ) {

        Spacer(
            modifier = Modifier.height(16.dp)
        )

        Column(
            modifier = Modifier.fillMaxWidth(),
            horizontalAlignment =
                Alignment.CenterHorizontally
        ) {

            Text(
                "Autonomous System",
                fontSize = 26.sp,
                fontWeight = FontWeight.Bold
            )

            Text(
                "GPS Robot",
                fontSize = 24.sp,
                fontWeight = FontWeight.Bold,
                color = mintColor
            )

            Text(
                robotMode,
                fontSize = 12.sp,
                color = Color.Gray
            )
        }

        AddressSearch(onSearchDestination)

        ElevatedCard(
            onClick = onOpenPreset,
            modifier = Modifier.fillMaxWidth(),
            shape = RoundedCornerShape(20.dp)
        ) {

            Column(
                modifier = Modifier.padding(18.dp),
                verticalArrangement =
                    Arrangement.spacedBy(9.dp)
            ) {

                Text(
                    "ĐỊA ĐIỂM LƯU SẴN",
                    fontWeight = FontWeight.Bold,
                    fontSize = 15.sp
                )

                HorizontalDivider()

                Text(
                    "Đại học Vinh - Cơ sở 2",
                    fontSize = 17.sp,
                    fontWeight = FontWeight.SemiBold
                )

                Text(
                    "Nhấn để mở khu vực xuất phát",
                    fontSize = 12.sp,
                    color = Color.Gray
                )
            }
        }

        ElevatedCard(
            onClick = onOpenMap,
            modifier = Modifier.fillMaxWidth(),
            shape = RoundedCornerShape(22.dp)
        ) {

            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .padding(24.dp),

                horizontalAlignment =
                    Alignment.CenterHorizontally,

                verticalArrangement =
                    Arrangement.spacedBy(12.dp)
            ) {

                Text(
                    "◎",
                    fontSize = 56.sp,
                    color = mintColor
                )

                Text(
                    "Mở bản đồ",
                    fontSize = 18.sp,
                    fontWeight = FontWeight.Bold
                )

                Text(
                    "Chạm để mở OpenStreetMap và chọn tọa độ",
                    fontSize = 13.sp,
                    color = Color.Gray
                )
            }
        }

        InfoCard(
            "Trạng thái robot",
            robotStatus
        )

        InfoCard(
            "Vị trí robot hiện tại",
            robotPosition?.let {
                formatPoint(it)
            } ?: "Chưa nhận GPS"
        )

        InfoCard(
            "Điểm đích hiện tại",
            selectedPoint?.let {
                formatPoint(it)
            } ?: "Chưa chọn điểm đích"
        )
    }
}

// ============================================================
// MAP SCREEN
// ============================================================

@Composable
fun MapScreen(
    alignment: NavigationAlign.Result?,
    alignSource: String?,
    alignHeading: Double?,
    alignWarning: Boolean,
    mapView: MapView,
    selectedPoint: LatLng?,
    confirmedPoint: LatLng?,
    robotStatus: String,
    robotPosition: LatLng?,
    phonePosition: LatLng?,
    selectedAddress: String,
    previewMode: Boolean,
    usePhoneLocationFallback: Boolean,
    onPhoneFallback: (Boolean) -> Unit,
    onCenterPhone: () -> Unit,
    onConfirm: () -> Unit,
    onStart: () -> Unit,
    onPause: () -> Unit,
    onStop: () -> Unit,
    onClear: () -> Unit
) {

    var panelExpanded by rememberSaveable { mutableStateOf(true) }

    Box(
        modifier = Modifier.fillMaxSize()
    ) {

        AndroidView(
            factory = {
                mapView
            },
            modifier = Modifier.fillMaxSize()
        )

        Surface(
            modifier = Modifier
                .align(Alignment.TopCenter)
                .fillMaxWidth()
                .padding(12.dp),

            shape = RoundedCornerShape(30.dp),
            color = Color.White,
            shadowElevation = 5.dp
        ) {

            Row(
                modifier = Modifier.padding(18.dp),
                verticalAlignment =
                    Alignment.CenterVertically
            ) {

                Text(
                    "⌕",
                    fontSize = 25.sp
                )

                Spacer(
                    modifier = Modifier.width(12.dp)
                )

                Text(
                    "Chạm lên bản đồ để chọn đích",
                    fontSize = 14.sp,
                    modifier = Modifier.weight(1f)
                )

                TextButton(onClick = onCenterPhone) {
                    Text("Vị trí tôi")
                }
            }
        }

        Text(
            "© OpenMapTiles · © OpenStreetMap contributors",

            modifier = Modifier
                .align(Alignment.TopStart)
                .padding(
                    start = 14.dp,
                    top = 82.dp
                ),

            fontSize = 10.sp,
            color = Color.DarkGray
        )

        Card(
            modifier = Modifier
                .align(Alignment.BottomCenter)
                .fillMaxWidth()
                .padding(12.dp),

            shape = RoundedCornerShape(20.dp),

            colors = CardDefaults.cardColors(
                containerColor = Color.White
            ),

            elevation =
                CardDefaults.cardElevation(5.dp)
        ) {

            Column(
                modifier = Modifier.padding(15.dp),
                verticalArrangement =
                    Arrangement.spacedBy(10.dp)
            ) {

                Row(verticalAlignment = Alignment.CenterVertically) {
                    Text(
                        "CHỌN ĐIỂM ĐÍCH GPS",
                        fontWeight = FontWeight.Bold,
                        fontSize = 16.sp,
                        modifier = Modifier.weight(1f)
                    )
                    TextButton(onClick = { panelExpanded = !panelExpanded }) {
                        Text(if (panelExpanded) "THU GỌN" else "MỞ")
                    }
                }

                val sourceText = when {
                    previewMode && robotPosition != null -> "${alignSource ?: "Vị trí"}: ${formatPointShort(robotPosition)}"
                    robotPosition != null -> "Robot: ${formatPointShort(robotPosition)}"
                    previewMode && usePhoneLocationFallback && phonePosition != null -> "Điện thoại: ${formatPointShort(phonePosition)}"
                    previewMode && usePhoneLocationFallback -> "Điện thoại: chưa lấy được vị trí"
                    else -> "Robot: Chưa nhận GPS"
                }
                Text(
                    sourceText,
                    fontSize = 12.sp,
                    color = if (robotPosition != null || (previewMode && usePhoneLocationFallback && phonePosition != null)) Color(0xFF1575E1) else Color.Gray
                )

                if (previewMode && alignment != null) {
                    NavigationAlignPanel(alignment, alignHeading, alignWarning, panelExpanded)
                }
                if (previewMode && panelExpanded) {
                    Row(verticalAlignment = Alignment.CenterVertically) {
                        Text("Dùng vị trí hiện tại của tôi khi chưa có GPS", modifier = Modifier.weight(1f), fontSize = 12.sp)
                        Switch(checked = usePhoneLocationFallback, onCheckedChange = onPhoneFallback)
                    }
                }

                if (!panelExpanded) {
                    Text(
                        if (selectedPoint == null) "Chưa chọn điểm đích" else if (selectedAddress.isNotBlank()) selectedAddress else formatPointShort(selectedPoint),
                        fontSize = 13.sp,
                        color = Color.Gray
                    )
                } else {
                    HorizontalDivider()

                    if (selectedPoint == null) {

                    Text(
                        "Chưa chọn điểm đích.",
                        fontSize = 13.sp
                    )

                    Text(
                        "Chạm một vị trí trên bản đồ để đặt ghim đỏ.",
                        fontSize = 12.sp,
                        color = Color.Gray
                    )

                } else {

                    if (selectedAddress.isNotBlank()) Text(selectedAddress, fontWeight = FontWeight.SemiBold, fontSize = 13.sp)
                    Text(
                        formatPoint(selectedPoint),
                        fontSize = 14.sp
                    )

                    if (confirmedPoint == null) {

                        Button(
                            onClick = onConfirm,
                            modifier = Modifier.fillMaxWidth()
                        ) {
                            Text("XÁC NHẬN ĐƯỜNG ĐI")
                        }

                    } else {

                        Row(
                            horizontalArrangement =
                                Arrangement.spacedBy(6.dp)
                        ) {

                            Button(
                                onClick = onStart
                            ) {
                                Text("START")
                            }

                            OutlinedButton(
                                onClick = onPause
                            ) {
                                Text("PAUSE")
                            }

                            OutlinedButton(
                                onClick = onStop
                            ) {
                                Text("STOP")
                            }
                        }
                    }

                    TextButton(
                        onClick = onClear
                    ) {
                        Text("XÓA ĐIỂM ĐÍCH")
                    }
                }

                }

                Text(
                    robotStatus,
                    fontSize = 12.sp,
                    color = Color(0xFF008F75)
                )

                Text(
                    if (previewMode) "Mũi tên trên bản đồ ưu tiên GPS robot; nếu chưa có GPS có thể dùng vị trí điện thoại. Hướng mũi tên luôn lấy từ IMU." else "Tuyến OSRM tham khảo; START cần xác nhận riêng.",
                    fontSize = 11.sp,
                    color = Color.Gray
                )
            }
        }
    }
}

// ============================================================
// GENERIC PAGE
// ============================================================

@Composable
fun PageScreen(
    title: String,
    content: @Composable ColumnScope.() -> Unit
) {

    Column(
        modifier = Modifier
            .fillMaxSize()
            .background(pageBackground)
            .verticalScroll(rememberScrollState())
            .padding(20.dp),

        verticalArrangement =
            Arrangement.spacedBy(14.dp)
    ) {

        Text(
            title,
            fontSize = 24.sp,
            fontWeight = FontWeight.Bold
        )

        content()
    }
}

// ============================================================
// INFO CARD
// ============================================================

@Composable
fun InfoCard(
    title: String,
    description: String
) {

    Card(
        modifier = Modifier.fillMaxWidth()
    ) {

        Column(
            modifier = Modifier.padding(17.dp),
            verticalArrangement =
                Arrangement.spacedBy(8.dp)
        ) {

            Text(
                title,
                fontWeight = FontWeight.Bold,
                fontSize = 16.sp
            )

            Text(
                description,
                fontSize = 14.sp
            )
        }
    }
}

// ============================================================
// GPS COORDINATE FORMATTING
// ============================================================

fun formatPoint(point: LatLng): String {

    return String.format(
        Locale.US,
        "Vĩ độ: %.6f\nKinh độ: %.6f",
        point.latitude,
        point.longitude
    )
}

fun formatPointShort(point: LatLng): String {

    return String.format(
        Locale.US,
        "%.6f, %.6f",
        point.latitude,
        point.longitude
    )
}


@Composable
private fun NavigationAlignPanel(result: NavigationAlign.Result, heading: Double?, warning: Boolean, expanded: Boolean) {
    fun fmt(x: Double?) = x?.let { String.format(Locale.US, "%.1f°", it) } ?: "—"
    val turn = result.turn
    val message = when (result.state) {
        "NO_ROUTE" -> "Chọn đích và xác nhận đường đi"
        "NO_POSITION" -> "Chưa có vị trí"
        "NO_HEADING" -> "Chưa có hướng IMU mới"
        "SOURCE_CHANGED" -> "Nguồn vị trí đã đổi — xác nhận lại đường đi"
        "OFF_ROUTE" -> "Xa tuyến > 15 m — kiểm tra vị trí"
        "AMBIGUOUS" -> "Nhiều đoạn tuyến gần nhau — chưa chọn được hướng"
        "NEAR_END" -> "Gần cuối tuyến (chỉ xem thử)"
        "OK" -> when {
            turn == null -> "Chưa có góc quay"
            kotlin.math.abs(turn) <= 5.0 -> "Gần đúng hướng · ${fmt(kotlin.math.abs(turn))}"
            turn > 0 -> "Quay phải ${fmt(turn)}"
            else -> "Quay trái ${fmt(-turn)}"
        }
        else -> "Chưa xác định được hướng tuyến"
    }
    Surface(color = mintBackground, shape = RoundedCornerShape(12.dp), modifier = Modifier.fillMaxWidth()) {
        Column(Modifier.padding(10.dp), verticalArrangement = Arrangement.spacedBy(3.dp)) {
            Text("NAVIGATION ALIGN · XEM THỬ", fontSize = 11.sp, fontWeight = FontWeight.Bold)
            Text(message, fontSize = 15.sp, fontWeight = FontWeight.Bold)
            Text("IMU: ${fmt(heading)}  ·  Hướng cần đi: ${fmt(result.bearing)}", fontSize = 12.sp)
            if (warning) Text("Cảnh báo IMU: không dùng để điều khiển", fontSize = 11.sp, color = Color(0xFFB45309))
            if (expanded) {
                result.crossTrack?.let { Text(String.format(Locale.US, "Cách tuyến: %.1f m", it), fontSize = 11.sp) }
                Text("Điểm nhìn trước 5 m trên tuyến. Ngưỡng hướng 5°. Chỉ tham khảo, không gửi lệnh.", fontSize = 11.sp, color = Color.DarkGray)
            }
        }
    }
}
