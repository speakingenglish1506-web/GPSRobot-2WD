Run alongside existing GPS/IMU, FULL V1, disabled ESP32 bridge, EKF local.
No camera opening, firmware changes, App changes or real motor output.
WebRTC uses AI annotated frames (not raw camera); frame rate depends on AI processing.
Existing WebRTC token and configured phone Tailscale IP are preserved. Keep URL private.
Mode selector default STOP; optional ros2 param set /gpsrobot_s2_preview_addon mode MANUAL or AUTO is local diagnostic selection only. Not App AUTO/MANUAL integration; never forwards to motor.
Old S2 manager dry output is remapped to /gpsrobot/diagnostics/manual_candidate.
Ctrl+C stops addon processes only. Requires original .venv_webrtc and .venv-road.
