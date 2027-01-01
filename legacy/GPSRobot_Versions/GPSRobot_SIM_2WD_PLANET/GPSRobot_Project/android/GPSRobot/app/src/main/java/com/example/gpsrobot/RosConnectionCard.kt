
package com.example.gpsrobot

import android.content.Context
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp

@Composable
fun RosConnectionCard() {
    val context = LocalContext.current

    val prefs = remember(context) {
        context.getSharedPreferences(
            "gpsrobot_connection",
            Context.MODE_PRIVATE
        )
    }

    var serverIp by rememberSaveable {
        mutableStateOf(
            prefs.getString(
                "server_ip",
                "172.20.210.229"
            ) ?: "172.20.210.229"
        )
    }

    val ip = serverIp.trim()
    val parts = ip.split(".")
    val validIp = parts.size == 4 &&
            parts.all { part ->
                part.toIntOrNull()?.let { number ->
                    number in 0..255
                } == true
            }

    val status = RosBridgeManager.status
    val receivedMessage = RosBridgeManager.receivedMessage
    val robotPosition = RosBridgeManager.robotPosition

    Card(
        modifier = Modifier.fillMaxWidth(),
        shape = RoundedCornerShape(16.dp)
    ) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            Text(
                "KẾT NỐI ROS 2",
                fontWeight = FontWeight.Bold
            )

            OutlinedTextField(
                value = serverIp,
                onValueChange = { serverIp = it },
                label = { Text("Địa chỉ IP laptop Ubuntu") },
                singleLine = true,
                enabled = status != "CONNECTED" &&
                        status != "CONNECTING",
                isError = !validIp,
                modifier = Modifier.fillMaxWidth()
            )

            Text("Server: ws://$ip:9090")
            Text("Trạng thái: $status")
            Text("Lệnh gửi: ${RosBridgeManager.commandStatus}")
            Text("Điều hướng: ${RosBridgeManager.navigationStatus}")

            Row(
                horizontalArrangement = Arrangement.spacedBy(8.dp)
            ) {
                Button(
                    onClick = {
                        prefs.edit()
                            .putString("server_ip", ip)
                            .apply()

                        RosBridgeManager.connect(
                            "ws://$ip:9090"
                        )
                    },
                    enabled = validIp &&
                            status != "CONNECTED" &&
                            status != "CONNECTING"
                ) {
                    Text("CONNECT")
                }

                OutlinedButton(
                    onClick = {
                        RosBridgeManager.disconnect()
                    },
                    enabled = status == "CONNECTED"
                ) {
                    Text("DISCONNECT")
                }
            }

            Button(
                onClick = {
                    RosBridgeManager.sendTest()
                },
                enabled = status == "CONNECTED"
            ) {
                Text("SEND TEST")
            }

            HorizontalDivider()

            Text(
                "DỮ LIỆU NHẬN TỪ ROS 2",
                fontWeight = FontWeight.Bold
            )

            Text(receivedMessage)

            HorizontalDivider()

            Text(
                "VỊ TRÍ ROBOT - GPS",
                fontWeight = FontWeight.Bold
            )

            if (robotPosition != null) {
                Text(
                    "Latitude: ${robotPosition.latitude}"
                )
                Text(
                    "Longitude: ${robotPosition.longitude}"
                )
            } else {
                Text("Chưa nhận GPS")
            }
        }
    }
}
