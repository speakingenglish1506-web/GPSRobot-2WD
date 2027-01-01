import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node

from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    vehicle_package = get_package_share_directory(
        'vehicle_description'
    )

    ros_gz_sim_package = get_package_share_directory(
        'ros_gz_sim'
    )

    xacro_file = os.path.join(
        vehicle_package,
        'urdf',
        'vehicle.urdf.xacro'
    )

    controllers_file = os.path.join(
        vehicle_package,
        'config',
        'controllers.yaml'
    )

    world_file = os.path.join(
        vehicle_package,
        'worlds',
        'ackermann_world.sdf'
    )

    robot_description = ParameterValue(
        Command([
            'xacro ',
            xacro_file
        ]),
        value_type=str
    )

    # ==========================================================
    # ROBOT STATE PUBLISHER
    # ==========================================================

    robot_state_publisher = Node(

        package='robot_state_publisher',

        executable='robot_state_publisher',

        name='robot_state_publisher',

        output='screen',

        parameters=[
            {
                'robot_description': robot_description,
                'use_sim_time': True
            }
        ]
    )

    # ==========================================================
    # GAZEBO
    # ==========================================================

    gazebo = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(
                ros_gz_sim_package,
                'launch',
                'gz_sim.launch.py'
            )

        ),

        launch_arguments={
            'gz_args': '-r ' + world_file
        }.items()

    )

    # ==========================================================
    # CLOCK
    # ==========================================================

    clock_bridge = Node(

        package='ros_gz_bridge',

        executable='parameter_bridge',

        name='clock_bridge',

        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],

        output='screen'
    )

    # ==========================================================
    # IMU
    # ==========================================================

    imu_bridge = Node(

        package='ros_gz_bridge',

        executable='parameter_bridge',

        name='imu_bridge',

        arguments=[
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU'
        ],

        output='screen'
    )

    # ==========================================================
    # TF-LUNA
    # ==========================================================

    tf_luna_bridge = Node(

        package='ros_gz_bridge',

        executable='parameter_bridge',

        name='tf_luna_bridge',

        arguments=[
            '/tf_luna/scan@sensor_msgs/msg/Range[gz.msgs.LaserScan'
        ],

        remappings=[
            (
                '/tf_luna/scan',
                '/tf_luna/range'
            )
        ],

        output='screen'
    )

    # ==========================================================
    # GPS
    # ==========================================================

    gps_bridge = Node(

        package='ros_gz_bridge',

        executable='parameter_bridge',

        name='gps_bridge',

        arguments=[
            '/gps/fix_gz@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat'
        ],

        remappings=[
            (
                '/gps/fix_gz',
                '/gps/fix'
            )
        ],

        output='screen'
    )

    # ==========================================================
    # CAMERA
    #
    # Gazebo:
    # /camera/image_raw
    # /camera/camera_info
    #
    # ROS 2:
    # sensor_msgs/Image
    # sensor_msgs/CameraInfo
    # ==========================================================

    camera_bridge = Node(

        package='ros_gz_bridge',

        executable='parameter_bridge',

        name='camera_bridge',

        arguments=[

            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',

            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'

        ],

        output='screen',

        parameters=[
            {
                'use_sim_time': True
            }
        ]

    )

    # ==========================================================
    # SPAWN
    # ==========================================================

    spawn_vehicle = Node(

        package='ros_gz_sim',

        executable='create',

        name='spawn_ackermann_vehicle',

        output='screen',

        arguments=[

            '-world',
            'default',

            '-name',
            'ackermann_vehicle',

            '-topic',
            '/robot_description',

            '-x',
            '0.0',

            '-y',
            '0.0',

            '-z',
            '0.05',
            '-Y',
            '1.4363'

        ]
    )

    # ==========================================================
    # JOINT STATE
    # ==========================================================

    joint_state_broadcaster = Node(

        package='controller_manager',

        executable='spawner',

        output='screen',

        arguments=[

            'joint_state_broadcaster',

            '--controller-manager',
            '/controller_manager'

        ]
    )

    # ==========================================================
    # ACKERMANN
    # ==========================================================

    ackermann_controller = Node(

        package='controller_manager',

        executable='spawner',

        output='screen',

        arguments=[

            'ackermann_steering_controller',

            '--controller-manager',
            '/controller_manager',

            '--param-file',
            controllers_file,

            '--controller-ros-args',
            '-r /ackermann_steering_controller/tf_odometry:=/tf'

        ]
    )

    # ==========================================================
    # FRONT WHEEL 4WD
    # ==========================================================

    front_wheel_controller = Node(

        package='controller_manager',

        executable='spawner',

        output='screen',

        arguments=[

            'front_wheel_velocity_controller',

            '--controller-manager',
            '/controller_manager',

            '--param-file',
            controllers_file

        ]
    )

    # ==========================================================
    # 4WD HELPER
    # ==========================================================

    four_wd_helper = Node(

        package='vehicle_description',

        executable='four_wd_helper.py',

        name='four_wd_helper',

        output='screen',

        parameters=[
            {
                'use_sim_time': True
            }
        ]
    )

    return LaunchDescription([

        robot_state_publisher,

        gazebo,

        clock_bridge,

        imu_bridge,

        tf_luna_bridge,

        gps_bridge,

        camera_bridge,

        spawn_vehicle,

        joint_state_broadcaster,

        ackermann_controller,

        front_wheel_controller,

        four_wd_helper

    ])