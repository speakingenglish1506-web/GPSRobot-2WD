from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

LOC = Path.home() / "GPSRobot_Project/localization"

def generate_launch_description():
    return LaunchDescription([

        ExecuteProcess(
            cmd=[
                "/usr/bin/python3", "-u",
                str(LOC / "gpsrobot_imu_gyro_for_ekf.py")
            ],
            output="screen"
        ),

        ExecuteProcess(
            cmd=[
                "/usr/bin/python3", "-u",
                str(LOC / "gpsrobot_gps_pose_preview.py")
            ],
            output="screen"
        ),

        Node(
            package="robot_localization",
            executable="ekf_node",
            name="gpsrobot_ekf_local",
            parameters=[
                str(LOC / "ekf_local.yaml")
            ],
            remappings=[
                (
                    "/odometry/filtered",
                    "/gpsrobot/localization/odometry"
                )
            ],
            output="screen"
        ),

        Node(
            package="robot_localization",
            executable="ekf_node",
            name="gpsrobot_ekf_global_preview",
            parameters=[
                str(LOC / "ekf_global_preview.yaml"),
                {"publish_tf": False}
            ],
            remappings=[
                (
                    "/odometry/filtered",
                    "/gpsrobot/localization/global_preview"
                )
            ],
            output="screen"
        )
    ])
