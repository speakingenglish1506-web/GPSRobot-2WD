GPSRobot Road Center V1 — PREVIEW ONLY

1. Keep the already working run_preview_v3.py running. Do not launch the old start_full_preview.sh (it opens GPS and IMU again).
2. Extract this ZIP in Downloads. In another Terminal:
   cd "$(xdg-user-dir DOWNLOAD)/GPSRobot_RoadCenter_V1"
   bash start_road_center.sh
3. Point the existing C920 at an empty closed test area with both road edges visible. The original AI window may also open. The new Road Center window shows green road edges, yellow centerline, white image center, and LEFT/RIGHT/CENTER target relative to image center. If a synchronized preview frame is not available, it displays the road mask instead. No actual steering command is generated.
4. In a separate Terminal:
   source /opt/ros/jazzy/setup.bash
   export ROS_DOMAIN_ID=77
   ros2 topic echo /gpsrobot/diagnostics/road_center --once
5. Ctrl+C in the Road Center Terminal stops this add-on and any camera AI process started by it, not the GPS/IMU launcher. If the AI process existed beforehand, it is kept.

Optional headless: bash start_road_center.sh --headless (only suppresses the new window, not the existing AI window).
Topics: input /gpsrobot/ai/road_mask (mono8), /gpsrobot/ai/preview (bgr8/rgb8); output /gpsrobot/diagnostics/road_center (String JSON), /gpsrobot/diagnostics/road_center_image (Image bgr8). No cmd_vel.

error_px positive: desired road center left of image center; negative: right. This assumes a forward-mounted non-mirrored camera and is NOT a metric cross-track error. Thresholds are provisional. If the mask is stale (2 s), empty, fragmented, or has too few visible two-sided boundaries, valid=false. No lane identification, distance, obstacle avoidance, calibration, or autonomous driving is implemented in this version. A road mask may be wrong even if valid=true. Only synthetic algorithm tests and Python/bash syntax were checked off-robot; ROS live and real camera testing are pending.
