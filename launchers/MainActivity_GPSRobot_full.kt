
package com.example.gpsrobot

import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color as AndroidColor
import android.graphics.Paint
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import java.net.HttpURLConnection
import java.net.URL
import org.json.JSONObject
import com.mapbox.geojson.Feature
import com.mapbox.geojson.LineString
import com.mapbox.geojson.Point
import org.maplibre.android.style.sources.GeoJsonSource
import org.maplibre.android.style.layers.LineLayer
import org.maplibre.android.style.layers.PropertyFactory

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

import java.util.Locale

// ============================================================
// THEME
// ============================================================

val mintColor = Color(0xFF35D2AE)
val mintBackground = Color(0xFFE0FAF2)
val pageBackground = Color(0xFFF8F9FA)

// ============================================================
// SIMULATION REFERENCE LOCATION
// ============================================================

// Used for initial map camera position only.
// Actual robot position comes from ROS 2 GPS.

val simulationStartPoint = LatLng(
    18.758828,
    105.693563
)

// Saved map location, not the destination.

val vinhUniversityCampus2 = simulationStartPoint

// ============================================================
// MAIN ACTIVITY
// ============================================================

class MainActivity : ComponentActivity() {

    private lateinit var mapView: MapView

    private var currentMap: MapLibreMap? = null

    private var selectedPoint by mutableStateOf<LatLng?>(null)

    private var confirmedPoint by mutableStateOf<LatLng?>(null)

    private var robotStatus by mutableStateOf(
        "Sẵn sàng (Simulation)"
    )

    // Destination marker is independent from robot marker.

    private var destinationMarker: Marker? = null

    private var robotMarker: Marker? = null

    private var robotIcon: Icon? = null

    private var initialRobotCameraSet = false

    // Route is only a visual preview. It does not send motion commands.
    private val routeSourceId = "gpsrobot-planned-route-source"
    private val routeLayerId = "gpsrobot-planned-route-layer"
    private var plannedRoute: List<LatLng> = emptyList()
    private var routeRequestId = 0
    private val mainHandler = Handler(Looper.getMainLooper())

    private fun renderPlannedRoute() {
        val map = currentMap ?: return
        val style = map.style ?: return
        if (plannedRoute.size < 2) {
            style.getLayer(routeLayerId)?.let { style.removeLayer(routeLayerId) }
            style.getSource(routeSourceId)?.let { style.removeSource(routeSourceId) }
            return
        }

        val geometry = LineString.fromLngLats(
            plannedRoute.map { Point.fromLngLat(it.longitude, it.latitude) }
        )
        val feature = Feature.fromGeometry(geometry)
        val existing = style.getSourceAs<GeoJsonSource>(routeSourceId)
        if (existing != null) {
            existing.setGeoJson(feature)
        } else {
            style.addSource(GeoJsonSource(routeSourceId, feature))
        }
        if (style.getLayer(routeLayerId) == null) {
            val line = LineLayer(routeLayerId, routeSourceId).withProperties(
                PropertyFactory.lineColor("#1565C0"),
                PropertyFactory.lineWidth(4f),
                PropertyFactory.lineOpacity(0.95f),
                PropertyFactory.lineDasharray(arrayOf(2f, 2f))
            )
            style.addLayer(line)
        }
    }

    private fun invalidatePlannedRoute() {
        routeRequestId += 1
        plannedRoute = emptyList()
        renderPlannedRoute()
    }

    private fun requestPlannedRoute(destination: LatLng) {
        val start = RosBridgeManager.robotPosition
        if (start == null) {
            robotStatus = "Không có GPS robot, chưa thể tìm đường"
            return
        }
        invalidatePlannedRoute()
        val currentRequest = routeRequestId
        robotStatus = "Đang tìm tuyến đường OSRM..."

        // OSRM expects longitude,latitude. Never do a blocking network call on UI.
        val requestUrl = "https://router.project-osrm.org/route/v1/driving/" +
            "${start.longitude},${start.latitude};${destination.longitude},${destination.latitude}" +
            "?overview=full&geometries=geojson"
        Thread {
            var connection: HttpURLConnection? = null
            try {
                connection = (URL(requestUrl).openConnection() as HttpURLConnection).apply {
                    requestMethod = "GET"
                    connectTimeout = 12000
                    readTimeout = 12000
                    setRequestProperty("User-Agent", "GPSRobot-Simulation/1.0")
                }
                if (connection.responseCode != HttpURLConnection.HTTP_OK) {
                    error("HTTP ${connection.responseCode}")
                }
                val response = connection.inputStream.bufferedReader().use { it.readText() }
                val json = JSONObject(response)
                if (json.optString("code") != "Ok") {
                    error("OSRM: ${json.optString("code", "NoRoute")}")
                }
                val routes = json.getJSONArray("routes")
                if (routes.length() == 0) error("OSRM không trả về tuyến đường")
                val route = routes.getJSONObject(0)
                val coordinates = route.getJSONObject("geometry").getJSONArray("coordinates")
                val points = ArrayList<LatLng>(coordinates.length())
                for (i in 0 until coordinates.length()) {
                    val pair = coordinates.getJSONArray(i)
                    val lon = pair.getDouble(0)
                    val lat = pair.getDouble(1)
                    if (!lat.isFinite() || !lon.isFinite() || lat !in -90.0..90.0 || lon !in -180.0..180.0) {
                        error("Tọa độ tuyến đường không hợp lệ")
                    }
                    points.add(LatLng(lat, lon))
                }
                if (points.size < 2) error("Tuyến đường thiếu điểm")
                val distanceMeters = route.getDouble("distance")
                mainHandler.post {
                    if (isFinishing || isDestroyed || currentRequest != routeRequestId || selectedPoint != destination) return@post
                    plannedRoute = points
                    confirmedPoint = destination
                    renderPlannedRoute()
                    robotStatus = "Đã tìm tuyến ${String.format(Locale.US, "%.1f", distanceMeters)} m (${points.size} điểm). Chưa gửi ROS 2."
                }
            } catch (e: Exception) {
                mainHandler.post {
                    if (isFinishing || isDestroyed || currentRequest != routeRequestId) return@post
                    confirmedPoint = null
                    plannedRoute = emptyList()
                    renderPlannedRoute()
                    robotStatus = "Không tìm được tuyến: ${e.message ?: "lỗi kết nối"}"
                }
            } finally {
                connection?.disconnect()
            }
        }.start()
    }

    // ========================================================
    // ROBOT MARKER ICON
    // ========================================================

    private fun createRobotIcon(): Icon {

        val size = 72

        val bitmap = Bitmap.createBitmap(
            size,
            size,
            Bitmap.Config.ARGB_8888
        )

        val canvas = Canvas(bitmap)

        val paint = Paint(Paint.ANTI_ALIAS_FLAG)

        // White outline.

        paint.color = AndroidColor.WHITE
        paint.style = Paint.Style.FILL

        canvas.drawCircle(
            36f,
            36f,
            29f,
            paint
        )

        // Blue robot position.

        paint.color = AndroidColor.rgb(
            21,
            117,
            225
        )

        canvas.drawCircle(
            36f,
            36f,
            23f,
            paint
        )

        // White center.

        paint.color = AndroidColor.WHITE

        canvas.drawCircle(
            36f,
            36f,
            7f,
            paint
        )

        return IconFactory.getInstance(this)
            .fromBitmap(bitmap)
    }

    // ========================================================
    // UPDATE ROBOT POSITION
    // ========================================================

    private fun updateRobotMarker(position: LatLng) {

        val map = currentMap ?: return

        if (robotIcon == null) {
            robotIcon = createRobotIcon()
        }

        val marker = robotMarker

        if (marker == null) {

            robotMarker = map.addMarker(
                MarkerOptions()
                    .position(position)
                    .title("Robot - GPS Position")
                    .icon(robotIcon)
            )

        } else {

            marker.position = position
            map.updateMarker(marker)
        }

        // Center camera on the robot only the first time.
        // Do not continuously recenter while selecting a target.

        if (!initialRobotCameraSet) {

            map.cameraPosition = CameraPosition.Builder()
                .target(position)
                .zoom(17.0)
                .build()

            initialRobotCameraSet = true
        }
    }

    // ========================================================
    // UPDATE DESTINATION MARKER
    // ========================================================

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

    // ========================================================
    // REMOVE DESTINATION MARKER
    // ========================================================

    private fun clearDestinationMarker() {

        val map = currentMap

        if (map != null) {

            destinationMarker?.let {
                map.removeMarker(it)
            }
        }

        destinationMarker = null
    }

    // ========================================================
    // ON CREATE
    // ========================================================

    override fun onCreate(savedInstanceState: Bundle?) {

        super.onCreate(savedInstanceState)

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

                // The map starts near the simulation origin.
                // No fake robot GPS is generated here.

                map.cameraPosition = CameraPosition.Builder()
                    .target(simulationStartPoint)
                    .zoom(17.0)
                    .build()

                // Restore markers if the map style was reloaded.

                robotMarker = null
                destinationMarker = null
                renderPlannedRoute()

                RosBridgeManager.robotPosition?.let {
                    updateRobotMarker(it)
                }

                selectedPoint?.let {
                    updateDestinationMarker(it)
                }
            }

            // User click selects a destination only.

            map.addOnMapClickListener { point ->

                selectedPoint = point

                confirmedPoint = null
                invalidatePlannedRoute()

                robotStatus =
                    "Đã chọn điểm đích - chờ xác nhận"

                updateDestinationMarker(point)

                true
            }
        }

        // ====================================================
        // COMPOSE USER INTERFACE
        // ====================================================

        setContent {

            GPSRobotTheme {

                // Observe live GPS data from the shared manager.

                val robotPosition =
                    RosBridgeManager.robotPosition

                LaunchedEffect(robotPosition) {

                    robotPosition?.let { position ->

                        updateRobotMarker(position)
                    }
                }

                RobotApp(
                    mapView = mapView,

                    selectedPoint = selectedPoint,

                    confirmedPoint = confirmedPoint,

                    robotStatus = robotStatus,

                    robotPosition = robotPosition,

                    // =================================================
                    // OPEN SAVED LOCATION
                    // =================================================

                    onOpenCampus2 = {

                        // Only move the map camera.
                        // Do not select a destination.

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

                    // =================================================
                    // CONFIRM DESTINATION
                    // =================================================

                    onConfirm = {
                        selectedPoint?.let { destination ->
                            confirmedPoint = null
                            requestPlannedRoute(destination)
                        }
                    },

                    // =================================================
                    // START
                    // =================================================

                    onStart = {

                        robotStatus =
                            "START Demo - chưa gửi ROS 2"
                    },

                    // =================================================
                    // PAUSE
                    // =================================================

                    onPause = {

                        robotStatus =
                            "PAUSE Demo"
                    },

                    // =================================================
                    // STOP
                    // =================================================

                    onStop = {

                        robotStatus =
                            "STOP Demo"
                    },

                    // =================================================
                    // CLEAR DESTINATION ONLY
                    // =================================================

                    onClear = {

                        selectedPoint = null

                        confirmedPoint = null
                        invalidatePlannedRoute()

                        robotStatus =
                            "Sẵn sàng (Simulation)"

                        clearDestinationMarker()
                    }
                )
            }
        }
    }

    // ========================================================
    // MAP VIEW LIFECYCLE
    // ========================================================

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

        mapView.onDestroy()

        super.onDestroy()
    }
}

// ============================================================
// ROBOT APPLICATION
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
        "Cài đặt"
    )

    val symbols = listOf(
        "⌂",
        "◎",
        "▣",
        "◷",
        "⚙"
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

                // ============================================
                // HOME
                // ============================================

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

                // ============================================
                // MAP
                // ============================================

                1 -> MapScreen(
                    mapView = mapView,

                    selectedPoint = selectedPoint,

                    confirmedPoint = confirmedPoint,

                    robotStatus = robotStatus,

                    robotPosition = robotPosition,

                    onConfirm = onConfirm,

                    onStart = onStart,

                    onPause = onPause,

                    onStop = onStop,

                    onClear = onClear
                )

                // ============================================
                // ROBOT
                // ============================================

                2 -> {

                    PageScreen("ROBOT") {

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

                // ============================================
                // HISTORY
                // ============================================

                3 -> {

                    PageScreen("LỊCH SỬ") {

                        InfoCard(
                            "Hành trình",
                            "Chưa có hành trình được ghi lại."
                        )
                    }
                }

                // ============================================
                // SETTINGS
                // ============================================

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

        verticalArrangement = Arrangement.spacedBy(18.dp)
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

        // ================================================
        // SEARCH / OPEN MAP
        // ================================================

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

                verticalAlignment = Alignment.CenterVertically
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

        // ================================================
        // SAVED CAMPUS
        // ================================================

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

        // ================================================
        // OPEN MAP CARD
        // ================================================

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

        // ================================================
        // ROBOT STATUS
        // ================================================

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

        // ================================================
        // MAP SEARCH HEADER
        // ================================================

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

        // ================================================
        // MAP ATTRIBUTION
        // ================================================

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

        // ================================================
        // DESTINATION CARD
        // ================================================

        Card(
            modifier = Modifier
                .align(Alignment.BottomCenter)
                .fillMaxWidth()
                .padding(12.dp),

            shape = RoundedCornerShape(20.dp),

            colors = CardDefaults.cardColors(
                containerColor = Color.White
            ),

            elevation = CardDefaults.cardElevation(5.dp)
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

                // ============================================
                // ROBOT CURRENT POSITION
                // ============================================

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

                // ============================================
                // DESTINATION SELECTION
                // ============================================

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
                    "Điều hướng từ Android chưa được kích hoạt.",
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

        verticalArrangement = Arrangement.spacedBy(14.dp)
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
// FORMAT FULL GPS COORDINATES
// ============================================================

fun formatPoint(point: LatLng): String {

    return String.format(
        Locale.US,
        "Vĩ độ: %.6f\nKinh độ: %.6f",
        point.latitude,
        point.longitude
    )
}

// ============================================================
// FORMAT SHORT GPS COORDINATES
// ============================================================

fun formatPointShort(point: LatLng): String {

    return String.format(
        Locale.US,
        "%.6f, %.6f",
        point.latitude,
        point.longitude
    )
}
