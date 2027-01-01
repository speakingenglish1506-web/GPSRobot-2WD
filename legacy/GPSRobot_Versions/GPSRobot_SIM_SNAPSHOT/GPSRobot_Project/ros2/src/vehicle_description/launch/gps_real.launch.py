from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    gps_node = Node(
        package='nmea_navsat_driver',
        executable='nmea_serial_driver',
        name='gps_real',
        output='screen',

        parameters=[{
            'port': '/dev/ttyUSB0',
            'baud': 115200,
            'frame_id': 'gps_link'
        }],

        remappings=[
            ('fix', '/gps/fix_real')
        ]
    )

    return LaunchDescription([
        gps_node
    ])