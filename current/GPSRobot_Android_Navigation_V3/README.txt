GPSROBOT ANDROID NAVIGATION V3 — PREVIEW ONLY

1. Stop old GPS and IMU readers (including ROS nodes holding serial ports).
2. python3 install_android_v3.py
   Installer checks original file SHA-256, backs up 2 files before updating, adds one Kotlin file.
3. In ~/AndroidStudioProjects/GPSRobot: ./gradlew assembleDebug
   Install APK via Android Studio Run (or adb install -r app/build/outputs/apk/debug/app-debug.apk).
4. Connect UM980 and HWT905. python3 run_preview_v3.py
   Uses unchanged V4 map + V2 IMU local diagnostic programs. Keep stationary for initialization.
5. Sign into Firebase on phone. Robot -> enable Xem thử GPS V4 + IMU V2.
   Map: arrow center uses V4 relative position, raw GPS fallback; heading from V2 (+X).
   Home: search via Android Geocoder or enter lat, lon; choose result; confirm route.
   Preview mode draws route, does not send START or WAYPOINTS. STOP remains existing behavior.

Firebase: uses existing ~/GPSRobot_Project/firebase/firebase_credentials.py and firebase_command_monitor.Firebase.
Writes exclusively robot/sensor_preview_v3 with server timestamp, once per second. No changes to existing rules or credentials.
If permission denied, stop and inspect current Firebase rules (do not enable public access).
On loss of data arrow turns into position dot or disappears; stale preview hidden after 5s (requires phone clock synchronized).
GPS V4 is relative integration anchored to raw position, NOT RTK or proof of absolute accuracy. IMU heading not independently verified.
Android Geocoder availability and address accuracy depend on device/service, no guarantee of every address.
No changes to EKF, ROS2, motor firmware, camera file or command sender. This uploaded Android version has no MANUAL SPEED S2 UI.
Kotlin syntax and Python payload tested; full Android build, Firebase permissions, real devices not tested here.
