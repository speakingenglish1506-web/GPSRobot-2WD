GPSRobot – adaptive waypoint + custom regulated PP (SIMULATION ONLY)
Prerequisite: the working ~/gpsrobot_system_wgs84 install; same Gazebo model.
No extra packages; never run two controllers at once. No obstacle avoidance.

Baseline: stop the main launch with Ctrl+C, start gpsrobot_start_wgs84.sh --rviz.
Disconnect phone / do not send another route during benchmark.
In second terminal:
 source /opt/ros/jazzy/setup.bash
 source ~/ackermann_ws/install/setup.bash
 export GZ_IP=127.0.0.1
 python3 benchmark.py --controller pp --case mixed
Send the GPSRobot_pp_mixed_*.zip from Downloads. A fresh spawn (0,0,0) is required.
If ground truth cannot be read, benchmark refuses to send motion commands.
STOP is sent automatically after run or Ctrl+C. At completion UI may show STOPPED after ARRIVED.

Candidate: stop baseline main launch and start: bash start_rpp.sh --rviz
Then run benchmark.py --controller rpp --case mixed from sourced second terminal.
Other cases: straight sharp rounded curve s oblique uturn.
Each comparison starts from a fresh simulation with identical selected case.

Self-tests: python3 self_test.py; python3 kinematic_test.py (ideal unicycle, mocked ROS).
This is a custom Regulated/Adaptive PP, not Nav2's official plugin. It has no costmap
or collision checks; use only in the empty simulated world. All tunings provisional.
The waypoint processor inserts vertices on the original polyline, preserves corners;
5/10/15/25 cm are upper target spacings, not exact equal distances. Actual spacing
can be smaller when a source vertex or zone boundary is nearby. Sharp classification
is from supplied polyline (heading change >=45 degrees); it cannot infer true roads.

CSV: time-matched Gazebo model pose, EKF, wheel odom, command, geometric nearest-polyline
cross-track error. JSON summary includes matched counts, duration, and final observed pose.
This does not prove hardware accuracy; nearest-polyline error may understate wrong-branch
tracking if routes cross. No physical robot parameters modified.
