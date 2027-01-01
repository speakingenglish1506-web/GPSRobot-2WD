from pathlib import Path
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    root=Path(__file__).resolve().parent
    pkg=Path(get_package_share_directory('vehicle_description'))
    bridge=Path(get_package_share_directory('rosbridge_server'))
    rviz_config=Path.home()/'gpsrobot_ekf.rviz'
    def script(name,output='log',args=()):
        return ExecuteProcess(cmd=[sys.executable,str(root/name),*args],output=output)
    rviz_cmd=['rviz2']
    if rviz_config.is_file(): rviz_cmd+=['-d',str(rviz_config)]
    rviz_cmd+=['--ros-args','-p','use_sim_time:=true']
    return LaunchDescription([
        DeclareLaunchArgument('rviz',default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(pkg/'launch/gazebo_diff_sensors_ekf.launch.py'))),
        script('ekf_tf.py'),
        script('regulated_pp_v2.py','screen'),
        script('android_position.py','screen'),
        script('actual_path.py',args=('--ros-args','-p','use_sim_time:=true')),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(str(bridge/'launch/rosbridge_websocket_launch.xml'))),
        ExecuteProcess(cmd=rviz_cmd,condition=IfCondition(LaunchConfiguration('rviz')),output='log'),
    ])
