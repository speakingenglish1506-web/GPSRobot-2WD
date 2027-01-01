package com.example.gpsrobot

import androidx.compose.foundation.layout.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.unit.dp

@Composable
fun FirebaseConnectionCard() {
    var email by remember { mutableStateOf("") }
    var password by remember { mutableStateOf("") }
    var message by remember { mutableStateOf("") }

    val connected =
        FirebaseRobotManager.connectionStatus == "ĐÃ ĐĂNG NHẬP"

    Card(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            Text(
                "KẾT NỐI FIREBASE - INTERNET",
                style = MaterialTheme.typography.titleMedium
            )

            Text("Trạng thái: ${FirebaseRobotManager.connectionStatus}")

            if (!connected) {
                OutlinedTextField(
                    value = email,
                    onValueChange = { email = it },
                    label = { Text("Email Firebase") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth()
                )

                OutlinedTextField(
                    value = password,
                    onValueChange = { password = it },
                    label = { Text("Mật khẩu Firebase") },
                    visualTransformation = PasswordVisualTransformation(),
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth()
                )

                Button(
                    onClick = {
                        FirebaseRobotManager.signIn(
                            email, password
                        ) { _, result ->
                            message = result
                            password = ""
                        }
                    },
                    enabled = email.isNotBlank() &&
                        password.isNotBlank() &&
                        FirebaseRobotManager.connectionStatus !=
                            "ĐANG ĐĂNG NHẬP"
                ) {
                    Text("ĐĂNG NHẬP FIREBASE")
                }
            } else {
                Text(
                    "Điều hướng: ${FirebaseRobotManager.navigationStatus}"
                )

                Text(
                    "GPS: " +
                        (FirebaseRobotManager.robotPosition?.let {
                            formatPointShort(it)
                        } ?: "Chưa nhận tọa độ")
                )

                Button(
                    onClick = {
                        FirebaseRobotManager.signOut()
                        message = "Đã đăng xuất"
                    }
                ) {
                    Text("ĐĂNG XUẤT")
                }
            }

            if (message.isNotBlank()) {
                Text(message)
            }
        }
    }
}
