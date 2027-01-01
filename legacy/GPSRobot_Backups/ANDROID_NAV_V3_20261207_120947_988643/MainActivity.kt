
package com.example.gpsrobot

import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.Color as AndroidColor
import android.os.Bundle
import android.os.Handler
import android.os.Looper

import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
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
import org.maplibre.android.annotations.Icon
import org.maplibre.android.annotations.IconFactory
import org.maplibre.android.annotations.Marker
import org.maplibre.android.annotations.MarkerOptions
import org.maplibre.android.camera.CameraPosition
import org.maplibre.android.geometry.LatLng
import org.maplibre.android.maps.MapLibreMap
import org.maplibre.android.maps.MapView
import org.maplibre.android.maps.Style
import org.maplibre.android.style.sources.GeoJsonSource
import org.maplibre.android.style.layers.LineLayer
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
    private var robotMarker: Marker? = null
    private var robotIcon: Icon? = null

    private var initialRobotCameraSet = false
    private val actualTrail = mutableListOf<LatLng>()
    private val trailSourceId = "gpsrobot-trail-source"
    private val trailLayerId = "gpsrobot-trail-layer"

    // OSRM route data.
    private var plannedRoute = emptyList<LatLng>()
    private var routeRequestId = 0

    private val mainHandler = Handler(Looper.getMainLooper())

    private val routeSourceId = "gpsrobot-route-source"
    private val routeLayerId = "gpsrobot-route-layer"

    // --------------------------------------------------------
    // ROBOT ICON
    // --------------------------------------------------------

    private fun createRobotIcon(): Icon {

        val bitmap = Bitmap.createBitmap(
            72,
            72,
            Bitmap.Config.ARGB_8888
        )

        val canvas = Canvas(bitmap)
        val paint = Paint(Paint.ANTI_ALIAS_FLAG)

        paint.style = Paint.Style.FILL
        paint.color = AndroidColor.WHITE

        canvas.drawCircle(36f, 36f, 29f, paint)

        paint.color = AndroidColor.rgb(21, 117, 225)
        canvas.drawCircle(36f, 36f, 23f, paint)

        paint.color = AndroidColor.WHITE
        canvas.drawCircle(36f, 36f, 7f, paint)

        return IconFactory.getInstance(this).fromBitmap(bitmap)
    }

    // --------------------------------------------------------
    // ROBOT MARKER
    // --------------------------------------------------------

    private fun updateRobotMarker(position: LatLng) {

        val map = currentMap ?: return

        if (robotIcon == null) {
            robotIcon = createRobotIcon()
        }

        val existingMarker = robotMarker

        if (existingMarker == null) {

            robotMarker = map.addMarker(
                MarkerOptions()
                    .position(position)
                    .title("Robot - GPS Position")
                    .icon(robotIcon)
            )

        } else {

            existingMarker.position = position
            map.updateMarker(existingMarker)
        }

        if (!initialRobotCameraSet) {

            map.cameraPosition = CameraPosition.Builder()
                .target(position)
                .zoom(17.0)
                .build()

            initialRobotCameraSet = true
        }
        updateActualTrail(position)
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

        routeRequestId++

        plannedRoute = emptyList()

        drawPlannedRoute()
    }

    // --------------------------------------------------------
    // OSRM ROUTING
    // --------------------------------------------------------

    private fun requestOsrmRoute(destination: LatLng) {

        val start = FirebaseRobotManager.robotPosition ?: simulationStartPoint

        if (start == null) {

            robotStatus = "Chưa nhận GPS robot"

            confirmedPoint = null

            clearPlannedRoute()

            return
        }

        clearPlannedRoute()

        confirmedPoint = null

        val requestId = routeRequestId

        robotStatus = "Đang tìm tuyến đường OSRM..."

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

                    plannedRoute = newRoute
                    drawPlannedRoute()
                    robotStatus = "Đang gửi tuyến qua Firebase..."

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

                robotMarker = null
                destinationMarker = null

                drawPlannedRoute()
                drawActualTrail()

                FirebaseRobotManager.robotPosition?.let {
                    updateRobotMarker(it)
                }

                selectedPoint?.let {
                    updateDestinationMarker(it)
                }
            }

            // Xu ly chung cho thao tac chon diem dich.
            val chooseDestination: (LatLng) -> Unit = { point ->
                selectedPoint = point
                confirmedPoint = null
                clearPlannedRoute()

                robotStatus = "Đã chọn điểm đích - chờ xác nhận"
                updateDestinationMarker(point)
            }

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

                val robotPosition =
                    FirebaseRobotManager.robotPosition

                LaunchedEffect(robotPosition) {

                    robotPosition?.let {
                        updateRobotMarker(it)
                    }
                }

                RobotApp(
                    mapView = mapView,
                    selectedPoint = selectedPoint,
                    confirmedPoint = confirmedPoint,
                    robotStatus = robotStatus,
                    robotPosition = robotPosition,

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


                    onStart = {
                        when {
                            FirebaseRobotManager.connectionStatus != "ĐÃ ĐĂNG NHẬP" -> {
                                robotStatus = "Hãy đăng nhập Firebase tại tab Robot"
                            }
                            confirmedPoint == null || plannedRoute.size < 2 -> {
                                robotStatus = "Chưa có tuyến được ROS 2 xác nhận"
                            }
                            else -> {
                                robotStatus = "Đang gửi START qua Firebase..."
                                FirebaseCommandSender.sendStart { success, result ->
                                    robotStatus = if (success) {
                                        "BENCH: đã nhận START (tối đa 3 giây). Kiểm tra chế độ động cơ trên laptop."
                                    } else {
                                        "START chưa thành công: $result"
                                    }
                                }
                            }
                        }
                    },

                    onPause = {
                        robotStatus = "Đang gửi STOP qua Firebase..."
                        FirebaseCommandSender.sendStop { success, result ->
                            robotStatus = if (success) {
                                "BENCH DRY: đã nhận STOP"
                            } else {
                                "STOP chưa được xác nhận: $result"
                            }
                        }
                    },

                    onStop = {
                        robotStatus = "Đang gửi STOP qua Firebase..."
                        FirebaseCommandSender.sendStop { success, result ->
                            robotStatus = if (success) {
                                "BENCH DRY: đã nhận STOP"
                            } else {
                                "STOP chưa được xác nhận: $result"
                            }
                        }
                    },

                    onClear = {

                        selectedPoint = null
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
    mapView: MapView,
    selectedPoint: LatLng?,
    confirmedPoint: LatLng?,
    robotStatus: String,
    robotPosition: LatLng?,
    onOpenCampus2: () -> Unit,
    onConfirm: () -> Unit,
    onStart: () -> Unit,
    onPause: () -> Unit,
    onStop: () -> Unit,
    onClear: () -> Unit
) {

    var selectedTab by rememberSaveable {
        mutableIntStateOf(0)
    }

    var robotMode by rememberSaveable {
        mutableStateOf("SIMULATION")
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

        bottomBar = {

            NavigationBar(
                containerColor = Color.White
            ) {

                tabs.forEachIndexed { index, title ->

                    NavigationBarItem(
                        selected = selectedTab == index,

                        onClick = {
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

                    onOpenMap = {
                        selectedTab = 1
                    },

                    onOpenPreset = {
                        onOpenCampus2()
                        selectedTab = 1
                    }
                )

                1 -> MapScreen(
                    mapView = mapView,
                    selectedPoint = selectedPoint,
                    confirmedPoint = confirmedPoint,
                    robotStatus = when (
                        val navStatus =
                            if (FirebaseRobotManager.connectionStatus == "ĐÃ ĐĂNG NHẬP")
                                FirebaseRobotManager.navigationStatus
                            else
                                RosBridgeManager.navigationStatus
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
                    onConfirm = onConfirm,
                    onStart = onStart,
                    onPause = onPause,
                    onStop = onStop,
                    onClear = onClear
                )

                2 -> {

                    PageScreen("ROBOT") {

                        FirebaseConnectionCard()

                        RosConnectionCard()

                        InfoCard(
                            "Chế độ",
                            robotMode
                        )

                        InfoCard(
                            "Trạng thái",
                            robotStatus
                        )

                        InfoCard(
                            "GPS - vị trí robot",
                            robotPosition?.let {
                                formatPoint(it)
                            } ?: "Chưa nhận GPS"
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

                5 -> CameraPreviewScreen()

                4 -> {

                    PageScreen("CÀI ĐẶT") {

                        Button(
                            onClick = {
                                robotMode = "SIMULATION"
                            },
                            modifier = Modifier.fillMaxWidth()
                        ) {
                            Text("SIMULATION - Gazebo")
                        }

                        OutlinedButton(
                            onClick = {
                                robotMode = "REAL GPS"
                            },
                            modifier = Modifier.fillMaxWidth()
                        ) {
                            Text("REAL GPS")
                        }

                        InfoCard(
                            "Chế độ hiện tại",
                            robotMode
                        )

                        InfoCard(
                            "Bản đồ",
                            "MapLibre + OpenFreeMap"
                        )

                        InfoCard(
                            "ROS 2 Server",
                            "Kiểm tra trạng thái tại tab Robot"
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
                "SIMULATION - Gazebo",
                fontSize = 12.sp,
                color = Color.Gray
            )
        }

        ElevatedCard(
            onClick = onOpenMap,

            modifier = Modifier
                .fillMaxWidth()
                .height(65.dp),

            shape = RoundedCornerShape(32.dp)
        ) {

            Row(
                modifier = Modifier
                    .fillMaxSize()
                    .padding(horizontal = 20.dp),

                verticalAlignment =
                    Alignment.CenterVertically
            ) {

                Text(
                    "⌕",
                    fontSize = 27.sp
                )

                Spacer(
                    modifier = Modifier.width(12.dp)
                )

                Text(
                    "Where to? - Chọn trên bản đồ",
                    fontSize = 16.sp,
                    fontWeight = FontWeight.Medium
                )
            }
        }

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
    mapView: MapView,
    selectedPoint: LatLng?,
    confirmedPoint: LatLng?,
    robotStatus: String,
    robotPosition: LatLng?,
    onConfirm: () -> Unit,
    onStart: () -> Unit,
    onPause: () -> Unit,
    onStop: () -> Unit,
    onClear: () -> Unit
) {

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
                    fontSize = 14.sp
                )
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

                Text(
                    "CHỌN ĐIỂM ĐÍCH GPS",
                    fontWeight = FontWeight.Bold,
                    fontSize = 16.sp
                )

                if (robotPosition != null) {

                    Text(
                        "Robot: ${formatPointShort(robotPosition)}",
                        fontSize = 12.sp,
                        color = Color(0xFF1575E1)
                    )

                } else {

                    Text(
                        "Robot: Chưa nhận GPS",
                        fontSize = 12.sp,
                        color = Color.Gray
                    )
                }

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

                    Text(
                        formatPoint(selectedPoint),
                        fontSize = 14.sp
                    )

                    if (confirmedPoint == null) {

                        Button(
                            onClick = onConfirm,
                            modifier = Modifier.fillMaxWidth()
                        ) {
                            Text("XÁC NHẬN ĐIỂM ĐÍCH")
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

                Text(
                    robotStatus,
                    fontSize = 12.sp,
                    color = Color(0xFF008F75)
                )

                Text(
                    "Tuyến nét đứt: chỉ xem trước. " +
                            "Chưa gửi lệnh điều khiển tới ROS 2.",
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
