import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg = get_package_share_directory("vehicle_description")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    xacro_file = os.path.join(
        pkg, "urdf", "vehicle_diff.urdf.xacro"
    )

    world_file = os.path.join(
        pkg, "worlds", "ackermann_world.sdf"
    )

    controllers_file = os.path.join(
        pkg, "config", "controllers_diff.yaml"
    )

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file]),
        value_type=str
    )

    return LaunchDescription([

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    gz_pkg, "launch", "gz_sim.launch.py"
                )
            ),
            launch_arguments={
                "gz_args": "-r " + world_file
            }.items()
        ),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": True
            }]
        ),

        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
            ],
            output="screen"
        ),

        Node(
            package="ros_gz_sim",
            executable="create",
            name="spawn_gpsrobot_diff",
            output="screen",
            arguments=[
                "-world", "default",
                "-name", "gpsrobot_diff",
                "-topic", "/robot_description",
                "-x", "0",
                "-y", "0",
                "-z", "0.05",
                "-Y", "0"
            ]
        ),

        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager",
                "/controller_manager"
            ],
            output="screen"
        ),

        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "diff_drive_controller",
                "--controller-manager",
                "/controller_manager",
                "--param-file",
                controllers_file
            ],
            output="screen"
        )
    ])
