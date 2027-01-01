package com.example.gpsrobot

import android.annotation.SuppressLint
import android.content.Context
import android.content.ContextWrapper
import android.webkit.PermissionRequest
import android.webkit.WebChromeClient
import android.webkit.WebResourceRequest
import android.webkit.WebView
import android.webkit.WebViewClient
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.LifecycleOwner
import java.io.File

private const val robotBase = "http://100.93.33.100:8765/"
private val tokenPattern = Regex("[A-Za-z0-9_-]{32}")

private fun cameraLifecycle(context: Context): Lifecycle? {
    var current = context
    while (true) {
        if (current is LifecycleOwner) return current.lifecycle
        if (current !is ContextWrapper) return null
        val next = current.baseContext
        if (next === current) return null
        current = next
    }
}

@SuppressLint("SetJavaScriptEnabled")
@Composable
fun CameraPreviewScreen(startRouteId: String? = null, onStartConsumed: () -> Unit = {}) { // MAP_START_V5
    val context = LocalContext.current
    val tokenFile = remember(context) { File(context.noBackupFilesDir, "gpsrobot_camera_token") }
    var input by remember(tokenFile) {
        mutableStateOf(runCatching { tokenFile.readText().trim() }.getOrDefault(""))
    }
    val launchRoute = remember { startRouteId?.takeIf { it.matches(Regex("[0-9a-f]{32}")) } }
    var activeUrl by remember { mutableStateOf<String?>(if (launchRoute != null && tokenPattern.matches(input)) robotBase + input else null) }
    LaunchedEffect(Unit) { if (launchRoute != null) onStartConsumed() }
    var message by remember { mutableStateOf(if (launchRoute != null && activeUrl == null) "Chưa có mã camera. Kết nối camera rồi quay lại bản đồ nhấn START mới." else "Chưa mở camera") }
    var mapStartUsed by remember { mutableStateOf(activeUrl == null) }
    var currentView by remember { mutableStateOf<WebView?>(null) }
    val lifecycle = remember(context) { cameraLifecycle(context) }
    DisposableEffect(lifecycle) {
        val observer = LifecycleEventObserver { _, event ->
            if (event == Lifecycle.Event.ON_PAUSE || event == Lifecycle.Event.ON_STOP) {
                currentView?.evaluateJavascript("if(typeof stop==='function')stop();", null)
                mapStartUsed = true
                activeUrl = null
                message = "Đã dừng camera khi rời ứng dụng"
            }
        }
        lifecycle?.addObserver(observer)
        onDispose { lifecycle?.removeObserver(observer) }
    }
    Column(
        modifier = Modifier.fillMaxSize().then(
            if (activeUrl == null) Modifier.verticalScroll(rememberScrollState()).padding(16.dp)
            else Modifier.padding(horizontal = 4.dp, vertical = 2.dp)
        ),
        verticalArrangement = Arrangement.spacedBy(if (activeUrl == null) 12.dp else 2.dp)
    ) {
        if (activeUrl == null) {
            Text("Camera / MANUAL", style = MaterialTheme.typography.titleMedium)
            Text("C920 · WebRTC · LIVE có liên động", style = MaterialTheme.typography.bodySmall)
            OutlinedTextField(
                value = input,
                onValueChange = { input = it },
                label = { Text("Mã kết nối hoặc đường dẫn WebRTC") },
                singleLine = true,
                visualTransformation = PasswordVisualTransformation(),
                modifier = Modifier.fillMaxWidth()
            )
            Button(onClick = {
                val token = input.trim().removePrefix(robotBase)
                if (!tokenPattern.matches(token)) {
                    message = "Mã không hợp lệ. Dùng link từ Terminal của robot."
                } else {
                    val saved = runCatching { tokenFile.writeText(token) }.isSuccess
                    input = token
                    message = if (saved) "Đang kết nối video…" else "Đang kết nối; chưa lưu được mã"
                    activeUrl = robotBase + token
                }
            }, modifier = Modifier.fillMaxWidth()) { Text("MỞ CAMERA") }
        }
        if (activeUrl == null) Text(message, style = MaterialTheme.typography.bodySmall)
        activeUrl?.let { url ->
            key(url) {
                AndroidView(
                    factory = { ctx ->
                        WebView(ctx).apply {
                            settings.javaScriptEnabled = true
                            settings.mediaPlaybackRequiresUserGesture = false
                            settings.allowFileAccess = false
                            settings.allowContentAccess = false
                            settings.setSupportMultipleWindows(false)
                            webChromeClient = object : WebChromeClient() {
                                override fun onPermissionRequest(request: PermissionRequest) {
                                    request.deny()
                                }
                            }
                            webViewClient = object : WebViewClient() {
                                private var started = false
                                override fun shouldOverrideUrlLoading(view: WebView, request: WebResourceRequest): Boolean =
                                    request.url.toString() != url
                                @Suppress("DEPRECATION")
                                override fun shouldOverrideUrlLoading(view: WebView, target: String): Boolean = target != url
                                override fun onPageFinished(view: WebView, finishedUrl: String) {
                                    if (!started && finishedUrl == url) {
                                        started = true
                                        message = "Đã mở giao diện WebRTC. Xem trạng thái và FPS bên dưới."
                                        val id = launchRoute
                                        if (id != null && !mapStartUsed && tokenPattern.matches(input)) {
                                            mapStartUsed = true
                                            view.evaluateJavascript("document.getElementById('start')?.click(); if(typeof requestMapAuto==='function')requestMapAuto('$id');", null)
                                        } else {
                                            view.evaluateJavascript("document.getElementById('start')?.click();", null)
                                        }
                                    }
                                }
                            }
                            currentView = this
                            loadUrl(url)
                        }
                    },
                    modifier = Modifier.fillMaxWidth().weight(1f),
                    onReset = null,
                    onRelease = { view ->
                        view.evaluateJavascript("if(typeof stop==='function')stop();", null)
                        view.stopLoading()
                        view.destroy()
                        if (currentView === view) currentView = null
                    },
                    update = {}
                )
            }
            OutlinedButton(onClick = {
                currentView?.evaluateJavascript("if(typeof stop==='function')stop();", null)
                mapStartUsed = true
                activeUrl = null
                message = "Đã đóng camera"
            }, modifier = Modifier.fillMaxWidth().heightIn(min = 48.dp)) { Text("ĐÓNG CAMERA", fontSize = 12.sp) }
        }
        if (activeUrl == null) Text("Rời tab sẽ dừng phiên điều khiển; giữ camera mở khi AUTO.", style = MaterialTheme.typography.bodySmall)
    }
}
