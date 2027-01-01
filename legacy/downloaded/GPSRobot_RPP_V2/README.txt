GPSRobot RPP V2 — SIMULATION ONLY
Separate from GPSRobot_Adaptive and the installed WGS84 baseline. No changes to Android, URDF, EKF, or existing controllers.
Requirements: existing working WGS84 stack, ROS 2 Jazzy, Gazebo, Python 3 + PyYAML (normally installed with ROS), current vehicle workspace.
First test (after Ctrl+C in previous launch):
  cd "$(xdg-user-dir DOWNLOAD)/GPSRobot_RPP_V2"
  bash start_rpp_v2.sh --speed 0.30 --rviz
Second terminal:
  source /opt/ros/jazzy/setup.bash
  source ~/ackermann_ws/install/setup.bash
  export GZ_IP=127.0.0.1
  cd "$(xdg-user-dir DOWNLOAD)/GPSRobot_RPP_V2"
  python3 benchmark.py --controller rpp_v2 --case mixed
Result ZIP in Downloads. Stop/relaunch fresh before every benchmark (requires pose near origin). Do not send routes from Android during a benchmark.
Configured max linear speed = 1.5 m/s, explicit lower test cap per launch. Test at 0.30, 0.50, 0.75, 1.00, 1.50 only when previous data is acceptable. Use --case long_straight (12 m) to verify ability to reach ceiling. Mixed is same 16.82 m as earlier. Other cases: straight, sharp, rounded, curve, s, oblique, uturn.
Change navigation_params.yaml in this folder before restarting; launcher snapshots it into a separate runtime_params.json. No need to change Python for speed/accel/lookahead. Wheel speed cap/accel/decel are trial simulation limits, not hardware ratings. STOP or sensor fault overrides ramp. High speed tests remain simulation-only; no obstacle avoidance, no measured braking distance on real hardware. Curvature derived from received polyline, cannot recover missing map geometry. Goal arrival requires position tolerance with low measured EKF velocities and settled command. Independent Gazebo pose recorded by benchmark; not used for control. Actual speed may differ from commands. Wheel/lat limits enforced on commands and yaw slew may be overridden for those bounds.
Offline: python3 offline_test.py; python3 benchmark.py --self-test. Offline ideal unicycle with mocked ROS, not Gazebo. Test results included in offline_results.txt.
