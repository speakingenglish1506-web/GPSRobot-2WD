package com.example.gpsrobot

import android.location.Geocoder
import androidx.compose.foundation.layout.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import org.maplibre.android.geometry.LatLng
import java.util.Locale

private data class AddressHit(val name: String, val point: LatLng)

@Composable
fun AddressSearch(onPick: (LatLng, String) -> Unit) {
    val context = LocalContext.current.applicationContext
    val scope = rememberCoroutineScope()
    var query by remember { mutableStateOf("") }
    var hits by remember { mutableStateOf(emptyList<AddressHit>()) }
    var status by remember { mutableStateOf("") }
    var busy by remember { mutableStateOf(false) }
    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        OutlinedTextField(value = query, onValueChange = { query = it; hits = emptyList(); status = "" },
            enabled = !busy, modifier = Modifier.fillMaxWidth(), singleLine = true,
            label = { Text("Tên địa điểm hoặc địa chỉ") }, placeholder = { Text("Ví dụ: 32 Nguyễn Duy Trinh, Vinh") })
        Button(enabled = !busy && query.isNotBlank(), modifier = Modifier.fillMaxWidth(), onClick = {
            val q = query.trim()
            busy = true; hits = emptyList(); status = "Đang tìm kiếm..."
            scope.launch {
                try {
                    val result = withContext(Dispatchers.IO) {
                        val coords = q.split(',').map { it.trim().toDoubleOrNull() }
                        if (coords.size == 2) {
                            val a = coords[0]; val b = coords[1]
                            if (a != null && b != null && a in -90.0..90.0 && b in -180.0..180.0)
                                return@withContext listOf(AddressHit(q, LatLng(a,b)))
                        }
                        if (!Geocoder.isPresent()) error("Thiết bị không có dịch vụ tìm địa chỉ Android")
                        @Suppress("DEPRECATION")
                        val addresses = Geocoder(context, Locale.forLanguageTag("vi-VN")).getFromLocationName(q, 6).orEmpty()
                        addresses.filter { it.hasLatitude() && it.hasLongitude() && it.latitude in -90.0..90.0 && it.longitude in -180.0..180.0 }
                            .map { AddressHit(it.getAddressLine(0) ?: it.featureName ?: q, LatLng(it.latitude,it.longitude)) }
                            .distinctBy { it.point }
                    }
                    hits = result
                    status = if (result.isEmpty()) "Không tìm thấy. Thêm tên tỉnh/thành hoặc nhập vĩ độ, kinh độ." else "Chọn một kết quả để ghim trên bản đồ."
                } catch (e: kotlinx.coroutines.CancellationException) { throw e }
                catch (e: Exception) { status = "Không tìm được địa chỉ: ${e.localizedMessage ?: "Lỗi dịch vụ"}. Bạn vẫn có thể chọn trên bản đồ." }
                finally { busy = false }
            }
        }) { Text(if (busy) "ĐANG TÌM..." else "TÌM ĐỊA CHỈ") }
        if (status.isNotBlank()) Text(status, style = MaterialTheme.typography.bodySmall)
        hits.forEach { hit ->
            OutlinedButton(onClick = { onPick(hit.point, hit.name) }, modifier = Modifier.fillMaxWidth()) { Text(hit.name) }
        }
        Text("Tìm qua dịch vụ địa chỉ của Android (nếu thiết bị hỗ trợ).", style = MaterialTheme.typography.bodySmall)
    }
}

@Composable
fun HeadingStatusCard(previewMode: Boolean, phoneFallbackEnabled: Boolean, hasPhonePosition: Boolean) {
    val data = FirebaseRobotManager.preview
    fun fmt(x: Double?, digits: Int = 2) = if (x == null) "—" else String.format(Locale.US, "%.${digits}f", x)
    ElevatedCard(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Text("IMU HWT905-RS485", fontWeight = FontWeight.Bold)
            Text(if (data == null) "Chưa có dữ liệu mới từ cầu nối V3" else data.imuStatus)
            val h = data?.bearing
            Text(if (h == null) "—" else "${fmt(h)}° · ${listOf("Bắc","Đông Bắc","Đông","Đông Nam","Nam","Tây Nam","Tây","Tây Bắc")[( (h + 22.5) / 45).toInt() % 8]}", style = MaterialTheme.typography.headlineMedium)
            Text("Yaw ENU: ${fmt(data?.enu,4)} rad")
            Text("Gyro Z: ${fmt(data?.gyro,3)} °/s")
            Text(if (data?.hold == true) "Đang giữ hướng bằng phần mềm" else "Không xác nhận đứng yên")
            HorizontalDivider()
            Text("GPS: ${data?.gpsStatus ?: "Chưa nhận"}")
            Text(if (previewMode) {
                when {
                    data?.position != null -> "Mũi tên bản đồ đang lấy vị trí GPS robot và hướng IMU."
                    phoneFallbackEnabled && hasPhonePosition -> "GPS robot chưa có, có thể dùng vị trí hiện tại của điện thoại + hướng IMU."
                    phoneFallbackEnabled -> "Đã bật vị trí điện thoại nhưng ứng dụng chưa lấy được tọa độ hiện tại."
                    else -> "Bật xem thử để dùng dữ liệu V3 trên bản đồ."
                }
            } else "Bật xem thử để dùng dữ liệu V3 trên bản đồ.")
            Text("Không dùng hướng này để AUTO; Bắc địa lý chưa kiểm chứng.", style = MaterialTheme.typography.bodySmall)
        }
    }
}
